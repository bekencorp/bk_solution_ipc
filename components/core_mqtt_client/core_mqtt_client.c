// Copyright 2025-2026 Beken
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <string.h>
#include <stdio.h>

#include "core_mqtt.h"
#include "core_mqtt_transport.h"
#include "core_mqtt_client.h"

#include <os/os.h>
#include <os/mem.h>
#include <os/str.h>
#include <components/log.h>
#include <components/system.h>
#include <components/event.h>
#include <components/netif.h>
#include <modules/wifi_types.h>
#include <lwip/sockets.h>
#include "common/bk_err.h"
#include "sdkconfig.h"

#define TAG "core_mqtt_client"

#define CORE_MQTT_DEFAULT_PORT        1883
#define CORE_MQTT_DEFAULT_TLS_PORT    8883
#define CORE_MQTT_CLIENT_ID_SIZE      64
#define CORE_MQTT_HOST_SIZE           128
#define CORE_MQTT_KEEP_ALIVE_SECONDS  60U
/* Per-attempt MQTT CONNECT/CONNACK timeout. */
#define CORE_MQTT_CONNECT_TIMEOUT_MS  15000U
/* Total wait budget of core_mqtt_client_connect_ex(): it must cover the first
 * attempt, the reconnect delay and a retry attempt. Kept separate from the
 * CONNACK timeout so a silent CONNACK cannot consume the whole budget. */
#define CORE_MQTT_CONNECT_WAIT_TIMEOUT_MS 30000U
#define CORE_MQTT_ACK_PROPS_BUF_SIZE  128U
#define CORE_MQTT_PROCESS_LOOP_DELAY_MS     20U
#define CORE_MQTT_DESTROY_WAIT_MS     3000U
#define CORE_MQTT_RECONNECT_DELAY_MS  2000U
#define CORE_MQTT_NETWORK_POLL_MS     100U
#define CORE_MQTT_SUBACK_TIMEOUT_MS   3000U
#define CORE_MQTT_PUBLISH_QUEUE_DEPTH 8U

typedef struct core_mqtt_publish_message {
	struct core_mqtt_publish_message *next;
	size_t topic_len;
	size_t payload_len;
	uint8_t data[];
} core_mqtt_publish_message_t;

static MQTTContext_t s_mqtt_ctx;
static NetworkContext_t s_net_ctx = { .socket = -1, .blocking_recv = false, .recv_timeout_ms = 200 };
static TransportInterface_t s_transport;
static MQTTFixedBuffer_t s_fixed_buffer;
static uint8_t s_network_buffer[CONFIG_COREMQTT_NETWORK_BUFFER_SIZE];
static MQTTPubAckInfo_t s_outgoing_publishes[CONFIG_COREMQTT_MAX_INFLIGHT];
static MQTTPubAckInfo_t s_incoming_publishes[CONFIG_COREMQTT_MAX_INFLIGHT];
static uint8_t s_ack_props_buf[CORE_MQTT_ACK_PROPS_BUF_SIZE];

static char s_client_id[CORE_MQTT_CLIENT_ID_SIZE];
static char s_host[CORE_MQTT_HOST_SIZE];
static uint16_t s_port = CORE_MQTT_DEFAULT_PORT;
static bool s_use_tls = false;
static char *s_sub_topic = NULL;
static char *s_pub_topic = NULL;
static char *s_username = NULL;
static char *s_password = NULL;

static beken_mutex_t s_mqtt_mutex = NULL;
static beken_thread_t s_mqtt_thread = NULL;
static volatile int s_mqtt_started = 0;
static volatile int s_mqtt_connected = 0;
static volatile int s_mqtt_running = 0;
static volatile int s_wifi_has_ip = 0;
static volatile int s_wifi_cb_registered = 0;
static volatile uint16_t s_suback_packet_id = 0;
static volatile int s_suback_received = 0;
static core_mqtt_client_message_callback_t s_message_callback = NULL;
static void *s_message_user_data = NULL;
static core_mqtt_client_link_callback_t s_link_callback = NULL;
static core_mqtt_client_result_t s_last_result;
static volatile int s_wait_credentials = 0;
static char *s_pending_username = NULL;
static char *s_pending_password = NULL;
static int s_cred_pending = 0;
static core_mqtt_publish_message_t *s_publish_head = NULL;
static core_mqtt_publish_message_t *s_publish_tail = NULL;
static size_t s_publish_count = 0;

/*
 * Wake the MQTT worker without tearing down the shared TLS context here.
 * The worker owns TLS cleanup in core_mqtt_client_cleanup_session().
 */
static void core_mqtt_client_interrupt_socket(void)
{
	int sock = s_net_ctx.socket;

	s_net_ctx.socket = -1;
	if (sock >= 0) {
		shutdown(sock, SHUT_RDWR);
		close(sock);
	}
}

static void core_mqtt_client_sync_wifi_ip_state(void)
{
	netif_ip4_config_t ip4 = { 0 };

	if (bk_netif_get_ip4_config(NETIF_IF_STA, &ip4) == BK_OK &&
	    ip4.ip[0] != '\0' && os_strcmp(ip4.ip, "0.0.0.0") != 0) {
		s_wifi_has_ip = 1;
	} else {
		s_wifi_has_ip = 0;
	}
}

static bk_err_t core_mqtt_client_wifi_event_cb(void *arg, event_module_t event_module,
					int event_id, void *event_data)
{
	(void)arg;

	if (event_module == EVENT_MOD_WIFI &&
	    event_id == EVENT_WIFI_STA_DISCONNECTED) {
		s_wifi_has_ip = 0;
	} else if (event_module == EVENT_MOD_NETIF &&
		   event_id == EVENT_NETIF_GOT_IP4) {
		netif_event_got_ip4_t *got_ip = (netif_event_got_ip4_t *)event_data;

		if (got_ip && got_ip->netif_if == NETIF_IF_STA)
			s_wifi_has_ip = 1;
	}

	return BK_OK;
}

static void core_mqtt_client_wifi_cb_register(void)
{
	if (s_wifi_cb_registered)
		return;

	core_mqtt_client_sync_wifi_ip_state();
	BK_LOG_ON_ERR(bk_event_register_cb(EVENT_MOD_WIFI, EVENT_WIFI_STA_DISCONNECTED,
					     core_mqtt_client_wifi_event_cb, NULL));
	BK_LOG_ON_ERR(bk_event_register_cb(EVENT_MOD_NETIF, EVENT_NETIF_GOT_IP4,
					     core_mqtt_client_wifi_event_cb, NULL));
	s_wifi_cb_registered = 1;
}

static void core_mqtt_client_wifi_cb_unregister(void)
{
	if (!s_wifi_cb_registered)
		return;

	(void)bk_event_unregister_cb(EVENT_MOD_WIFI, EVENT_WIFI_STA_DISCONNECTED,
				     core_mqtt_client_wifi_event_cb);
	(void)bk_event_unregister_cb(EVENT_MOD_NETIF, EVENT_NETIF_GOT_IP4,
				     core_mqtt_client_wifi_event_cb);
	s_wifi_cb_registered = 0;
	s_wifi_has_ip = 0;
}

static void core_mqtt_client_wait_for_network(void)
{
	while (s_mqtt_running && !s_wifi_has_ip)
		rtos_delay_milliseconds(CORE_MQTT_NETWORK_POLL_MS);
}

static char *core_mqtt_client_get_client_id(void)
{
	uint8_t mac[BK_MAC_ADDR_LEN] = {0};

	if (s_client_id[0] == '\0') {
		bk_get_mac(mac, MAC_TYPE_BASE);
		os_snprintf(s_client_id, sizeof(s_client_id), "bk7259_%02x%02x%02x%02x%02x%02x",
			    mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
	}

	return s_client_id;
}

static void core_mqtt_client_notify_link(bool connected,
					 const core_mqtt_client_result_t *result)
{
	core_mqtt_client_link_callback_t callback = s_link_callback;

	if (callback)
		callback(connected, result);
}

static const char *core_mqtt_client_stage_str(core_mqtt_client_stage_t stage)
{
	switch (stage) {
	case CORE_MQTT_CLIENT_STAGE_TRANSPORT:
		return "transport";
	case CORE_MQTT_CLIENT_STAGE_MQTT_CONNECT:
		return "mqtt-connect";
	case CORE_MQTT_CLIENT_STAGE_CONNACK:
		return "connack";
	case CORE_MQTT_CLIENT_STAGE_CONNECTED:
		return "connected";
	case CORE_MQTT_CLIENT_STAGE_DISCONNECTED:
		return "disconnected";
	default:
		return "none";
	}
}

static void core_mqtt_client_record_result(core_mqtt_client_stage_t stage,
					   int mqtt_status,
					   uint8_t connack_reason)
{
	s_last_result.stage = stage;
	s_last_result.mqtt_status = mqtt_status;
	s_last_result.connack_reason = connack_reason;
}

void core_mqtt_client_get_last_result(core_mqtt_client_result_t *result)
{
	if (result)
		*result = s_last_result;
}

bool core_mqtt_client_is_started(void)
{
	/* s_mqtt_started covers the teardown window. */
	return s_mqtt_running || s_mqtt_started;
}

bool core_mqtt_client_is_connected(void)
{
	return s_mqtt_connected != 0;
}

int core_mqtt_client_set_credentials(const char *username, const char *password)
{
	char *new_username = NULL;
	char *new_password = NULL;
	size_t len;

	if (!username || !password || !s_mqtt_started || !s_mqtt_running || !s_mqtt_mutex)
		return -1;

	len = os_strlen(username) + 1;
	new_username = os_malloc(len);
	if (!new_username)
		return -1;
	os_memcpy(new_username, username, len);

	len = os_strlen(password) + 1;
	new_password = os_malloc(len);
	if (!new_password) {
		os_free(new_username);
		return -1;
	}
	os_memcpy(new_password, password, len);

	rtos_lock_mutex(&s_mqtt_mutex);
	if (s_pending_username) {
		os_memset(s_pending_username, 0, os_strlen(s_pending_username));
		os_free(s_pending_username);
	}
	if (s_pending_password) {
		os_memset(s_pending_password, 0, os_strlen(s_pending_password));
		os_free(s_pending_password);
	}
	s_pending_username = new_username;
	s_pending_password = new_password;
	s_cred_pending = 1;
	s_wait_credentials = 0;
	rtos_unlock_mutex(&s_mqtt_mutex);
	return 0;
}

void core_mqtt_client_clear_publish_queue(void)
{
	core_mqtt_publish_message_t *message;

	if (s_mqtt_mutex)
		rtos_lock_mutex(&s_mqtt_mutex);

	message = s_publish_head;
	s_publish_head = NULL;
	s_publish_tail = NULL;
	s_publish_count = 0;

	if (s_mqtt_mutex)
		rtos_unlock_mutex(&s_mqtt_mutex);

	while (message) {
		core_mqtt_publish_message_t *next = message->next;

		os_free(message);
		message = next;
	}
}

static void core_mqtt_client_release_config(void)
{
	core_mqtt_client_clear_publish_queue();

	if (s_sub_topic) {
		os_free(s_sub_topic);
		s_sub_topic = NULL;
	}
	if (s_pub_topic) {
		os_free(s_pub_topic);
		s_pub_topic = NULL;
	}

	if (s_mqtt_mutex)
		rtos_lock_mutex(&s_mqtt_mutex);
	if (s_username) {
		os_memset(s_username, 0, os_strlen(s_username));
		os_free(s_username);
		s_username = NULL;
	}
	if (s_password) {
		os_memset(s_password, 0, os_strlen(s_password));
		os_free(s_password);
		s_password = NULL;
	}
	if (s_pending_username) {
		os_memset(s_pending_username, 0, os_strlen(s_pending_username));
		os_free(s_pending_username);
		s_pending_username = NULL;
	}
	if (s_pending_password) {
		os_memset(s_pending_password, 0, os_strlen(s_pending_password));
		os_free(s_pending_password);
		s_pending_password = NULL;
	}
	s_cred_pending = 0;
	s_wait_credentials = 0;
	if (s_mqtt_mutex)
		rtos_unlock_mutex(&s_mqtt_mutex);

	s_client_id[0] = '\0';
}

static int core_mqtt_client_save_string(char **dst, const char *src)
{
	char *buf = NULL;
	size_t len;

	if (!src || src[0] == '\0' || (src[0] == '-' && src[1] == '\0'))
		return 0;

	len = os_strlen(src);
	buf = os_malloc(len + 1);
	if (!buf)
		return -1;

	os_memcpy(buf, src, len);
	buf[len] = '\0';
	*dst = buf;
	return 0;
}

static int core_mqtt_client_save_client_id(const char *client_id)
{
	if (!client_id || client_id[0] == '\0' ||
	    (client_id[0] == '-' && client_id[1] == '\0')) {
		s_client_id[0] = '\0';
		return 0;
	}

	if (os_strlen(client_id) >= sizeof(s_client_id)) {
		BK_LOGE(TAG, "client_id too long, len=%u max=%u\r\n",
			(unsigned)os_strlen(client_id),
			(unsigned)(sizeof(s_client_id) - 1));
		return -1;
	}

	os_strlcpy(s_client_id, client_id, sizeof(s_client_id));
	return 0;
}

static int core_mqtt_client_save_password(char **dst, const char *src)
{
	const char *pwd = src;

	if (pwd && os_strcmp(pwd, CORE_MQTT_CLIENT_JWT_PASSWORD_PLACEHOLDER) == 0) {
		pwd = CORE_MQTT_CLIENT_JWT_PASSWORD;
		BK_LOGI(TAG, "password placeholder %s -> JWT\r\n",
			CORE_MQTT_CLIENT_JWT_PASSWORD_PLACEHOLDER);
	}

	return core_mqtt_client_save_string(dst, pwd);
}

static int core_mqtt_client_strip_uri_scheme(const char **host_in, bool *use_tls)
{
	const char *p = *host_in;

	if (!p || !use_tls)
		return -1;

	*use_tls = false;
	if (os_strncmp(p, "mqtts://", 8) == 0) {
		*use_tls = true;
		p += 8;
	} else if (os_strncmp(p, "ssl://", 6) == 0) {
		*use_tls = true;
		p += 6;
	} else if (os_strncmp(p, "tcp://", 6) == 0) {
		p += 6;
	}

	*host_in = p;
	return 0;
}

static int core_mqtt_client_parse_host_port(const char *host_in)
{
	char *colon = NULL;
	char host_buf[CORE_MQTT_HOST_SIZE];
	const char *p = host_in;
	bool want_tls = false;

	if (!host_in || host_in[0] == '\0')
		return -1;

	s_use_tls = false;
	if (core_mqtt_client_strip_uri_scheme(&p, &want_tls) != 0)
		return -1;

#if CONFIG_COREMQTT_TLS
	s_use_tls = want_tls;
#elif want_tls
	BK_LOGW(TAG, "MQTTS URI ignored: rebuild with CONFIG_COREMQTT_TLS=y\r\n");
#endif

	os_strlcpy(host_buf, p, sizeof(host_buf));
	colon = os_strchr(host_buf, ':');
	if (colon) {
		*colon = '\0';
		s_port = (uint16_t)os_strtoul(colon + 1, NULL, 10);
		if (s_port == 0)
			s_port = s_use_tls ? CORE_MQTT_DEFAULT_TLS_PORT : CORE_MQTT_DEFAULT_PORT;
	} else {
#if CONFIG_COREMQTT_TLS
		s_port = s_use_tls ? CORE_MQTT_DEFAULT_TLS_PORT : CORE_MQTT_DEFAULT_PORT;
#else
		s_port = CORE_MQTT_DEFAULT_PORT;
#endif
	}

#if CONFIG_COREMQTT_TLS
	if (!s_use_tls && s_port == CORE_MQTT_DEFAULT_TLS_PORT)
		s_use_tls = true;
#endif

	os_strlcpy(s_host, host_buf, sizeof(s_host));
	return 0;
}

static uint32_t core_mqtt_client_get_time_ms(void)
{
	return (uint32_t)rtos_get_time();
}

static void core_mqtt_client_dispatch_message(const MQTTPublishInfo_t *pub)
{
	core_mqtt_client_message_callback_t callback = s_message_callback;
	void *user_data = s_message_user_data;

	if (!callback || !pub || !pub->pTopicName)
		return;

	callback(pub->pTopicName,
		 pub->topicNameLength,
		 pub->pPayload,
		 pub->payloadLength,
		 user_data);
}

static int core_mqtt_client_parse_suback_result(const MQTTPacketInfo_t *packet_info)
{
	uint8_t *codes = NULL;
	size_t code_count = 0;
	MQTTStatus_t status;
	int accepted = 1;

	status = MQTT_GetSubAckStatusCodes(packet_info, &codes, &code_count);
	if (status != MQTTSuccess || !codes || code_count == 0) {
		BK_LOGW(TAG, "parse SUBACK status failed status=%s count=%u\r\n",
			MQTT_Status_strerror(status), (unsigned int)code_count);
		return -1;
	}

	for (size_t i = 0; i < code_count; i++) {
		BK_LOGI(TAG, "SUBACK code[%u]=0x%02x\r\n",
			(unsigned int)i, (unsigned int)codes[i]);
		if (codes[i] > MQTTSubAckSuccessQos2)
			accepted = 0;
	}

	return accepted ? 1 : -1;
}

static bool core_mqtt_client_event_callback(MQTTContext_t *pContext,
				     MQTTPacketInfo_t *pPacketInfo,
				     MQTTDeserializedInfo_t *pDeserializedInfo,
				     MQTTSuccessFailReasonCode_t *pReasonCode,
				     MQTTPropBuilder_t *pSendPropsBuffer,
				     MQTTPropBuilder_t *pGetPropsBuffer)
{
	uint8_t packet_type;

	(void)pContext;
	(void)pReasonCode;
	(void)pSendPropsBuffer;
	(void)pGetPropsBuffer;

	if (!pPacketInfo)
		return true;

	packet_type = pPacketInfo->type & 0xF0U;
	BK_LOGI(TAG, "RX packet type=0x%02x remaining=%lu\r\n",
		(unsigned int)pPacketInfo->type,
		(unsigned long)pPacketInfo->remainingLength);

	switch (packet_type) {
	case MQTT_PACKET_TYPE_CONNACK:
		BK_LOGI(TAG, "CONNACK received\r\n");
		break;

	case MQTT_PACKET_TYPE_SUBACK:
		BK_LOGI(TAG, "SUBACK received packetId=%u\r\n",
			pDeserializedInfo ? pDeserializedInfo->packetIdentifier : 0U);
		if (pDeserializedInfo &&
		    pDeserializedInfo->packetIdentifier == s_suback_packet_id) {
			s_suback_received =
				core_mqtt_client_parse_suback_result(pPacketInfo);
		}
		break;

	case MQTT_PACKET_TYPE_PUBLISH:
		if (pDeserializedInfo && pDeserializedInfo->pPublishInfo) {
			MQTTPublishInfo_t *pub = pDeserializedInfo->pPublishInfo;

			BK_LOGI(TAG, "topic=%.*s payload=%.*s\r\n",
				(int)pub->topicNameLength, pub->pTopicName ? pub->pTopicName : "",
				(int)pub->payloadLength,
				pub->pPayload ? (const char *)pub->pPayload : "");
			core_mqtt_client_dispatch_message(pub);
		} else {
			BK_LOGW(TAG, "PUBLISH received without publish info\r\n");
		}
		break;

	case MQTT_PACKET_TYPE_PUBACK:
		BK_LOGI(TAG, "PUBACK received packetId=%u\r\n",
			pDeserializedInfo ? pDeserializedInfo->packetIdentifier : 0U);
		break;

	case MQTT_PACKET_TYPE_DISCONNECT: {
		uint8_t reason = 0U;

		if (pDeserializedInfo && pDeserializedInfo->pReasonCode &&
		    pDeserializedInfo->pReasonCode->reasonCodeLength > 0U) {
			reason = pDeserializedInfo->pReasonCode->reasonCode[0];
		}
		s_last_result.stage = CORE_MQTT_CLIENT_STAGE_DISCONNECTED;
		s_last_result.mqtt_status = 0;
		s_last_result.connack_reason = 0;
		s_last_result.disconnect_reason = reason;
		BK_LOGW(TAG, "server DISCONNECT reason=0x%02x\r\n", reason);
		break;
	}

	default:
		break;
	}

	return true;
}

static int core_mqtt_client_do_subscribe(void)
{
	MQTTSubscribeInfo_t subscription = { 0 };
	uint16_t packet_id;
	MQTTStatus_t status;

	if (!s_sub_topic)
		return -1;

	subscription.qos = MQTTQoS1;
	subscription.pTopicFilter = s_sub_topic;
	subscription.topicFilterLength = os_strlen(s_sub_topic);

	packet_id = MQTT_GetPacketId(&s_mqtt_ctx);
	s_suback_packet_id = packet_id;
	s_suback_received = 0;
	status = MQTT_Subscribe(&s_mqtt_ctx, &subscription, 1, packet_id, NULL);
	if (status != MQTTSuccess) {
		BK_LOGE(TAG, "subscribe failed status=%s\r\n", MQTT_Status_strerror(status));
		s_suback_packet_id = 0;
		return -1;
	}

	BK_LOGI(TAG, "subscribe sent topic=%s id=%u\r\n", s_sub_topic, packet_id);
	return 0;
}

static bool core_mqtt_client_process_loop_once(uint32_t *tx_bytes, uint32_t *rx_bytes)
{
	MQTTStatus_t status;
	bool was_waiting_ping = s_mqtt_ctx.waitingForPingResp;

	status = MQTT_ProcessLoop(&s_mqtt_ctx);

	if (!was_waiting_ping && s_mqtt_ctx.waitingForPingResp)
		BK_LOGD(TAG, "PINGREQ sent\r\n");
	else if (was_waiting_ping && !s_mqtt_ctx.waitingForPingResp)
		BK_LOGD(TAG, "PINGRESP received\r\n");

	if (status == MQTTSuccess || status == MQTTNeedMoreBytes ||
	    status == MQTTNoDataAvailable)
		return true;

	core_mqtt_transport_get_stats(tx_bytes, rx_bytes);
	if (status == MQTTKeepAliveTimeout) {
		BK_LOGW(TAG, "keep-alive timeout tx=%lu rx=%lu\r\n",
			(unsigned long)*tx_bytes, (unsigned long)*rx_bytes);
	} else {
		BK_LOGW(TAG, "process loop status=%s tx=%lu rx=%lu\r\n",
			MQTT_Status_strerror(status),
			(unsigned long)*tx_bytes, (unsigned long)*rx_bytes);
	}

	return false;
}

static void core_mqtt_client_send_queued_publish(void)
{
	core_mqtt_publish_message_t *message;
	MQTTPublishInfo_t publish_info = { 0 };
	MQTTStatus_t status;
	uint16_t packet_id;
	const char *topic;
	const void *payload;

	rtos_lock_mutex(&s_mqtt_mutex);
	message = s_publish_head;
	rtos_unlock_mutex(&s_mqtt_mutex);

	if (!message)
		return;

	topic = (const char *)message->data;
	payload = message->data + message->topic_len + 1;

	publish_info.qos = MQTTQoS1;
	publish_info.retain = false;
	publish_info.pTopicName = topic;
	publish_info.topicNameLength = message->topic_len;
	publish_info.pPayload = payload;
	publish_info.payloadLength = message->payload_len;

	BK_LOGI(TAG, "publish topic=%s payload_len=%u\r\n",
		topic, (unsigned int)message->payload_len);

	packet_id = MQTT_GetPacketId(&s_mqtt_ctx);
	status = MQTT_Publish(&s_mqtt_ctx, &publish_info, packet_id, NULL);
	if (status != MQTTSuccess) {
		BK_LOGW(TAG, "publish deferred status=%s\r\n",
			MQTT_Status_strerror(status));
		return;
	}

	rtos_lock_mutex(&s_mqtt_mutex);
	if (s_publish_head == message) {
		s_publish_head = message->next;
		if (!s_publish_head)
			s_publish_tail = NULL;
		s_publish_count--;
	}
	rtos_unlock_mutex(&s_mqtt_mutex);

	os_free(message);
}

static void core_mqtt_client_cleanup_session(void)
{
	bool was_connected = s_mqtt_connected != 0;

	if (was_connected) {
		(void)MQTT_Disconnect(&s_mqtt_ctx, NULL, NULL);
		s_mqtt_connected = 0;
	}

	core_mqtt_transport_disconnect(&s_net_ctx);
	core_mqtt_client_clear_publish_queue();
	if (was_connected)
		core_mqtt_client_notify_link(false, &s_last_result);
}

static int core_mqtt_client_establish_session(void)
{
	MQTTConnectInfo_t connect_info = { 0 };
	MQTTStatus_t status;
	bool session_present = false;
	const char *client_id = core_mqtt_client_get_client_id();
	uint32_t tx_bytes = 0;
	uint32_t rx_bytes = 0;
	uint32_t connect_start_ms;

	core_mqtt_client_record_result(CORE_MQTT_CLIENT_STAGE_NONE, 0, 0);

	if (s_mqtt_mutex) {
		rtos_lock_mutex(&s_mqtt_mutex);
		if (s_cred_pending) {
			if (s_username) {
				os_memset(s_username, 0, os_strlen(s_username));
				os_free(s_username);
			}
			if (s_password) {
				os_memset(s_password, 0, os_strlen(s_password));
				os_free(s_password);
			}
			s_username = s_pending_username;
			s_password = s_pending_password;
			s_pending_username = NULL;
			s_pending_password = NULL;
			s_cred_pending = 0;
		}
		rtos_unlock_mutex(&s_mqtt_mutex);
	}

	if (core_mqtt_transport_connect(&s_net_ctx, s_host, s_port, s_use_tls) != 0) {
		core_mqtt_client_record_result(CORE_MQTT_CLIENT_STAGE_TRANSPORT, 0, 0);
		BK_LOGW(TAG, "connect failed stage=transport\r\n");
		return -1;
	}

	if (!s_mqtt_running)
		return -1;

	memset(&s_mqtt_ctx, 0, sizeof(s_mqtt_ctx));
	memset(&s_transport, 0, sizeof(s_transport));

	s_transport.pNetworkContext = &s_net_ctx;
	s_transport.send = core_mqtt_transport_send;
	s_transport.recv = core_mqtt_transport_recv;
	/* Leave writev unset: the port implementation copies the whole packet into
	 * a 512 B buffer and fails silently for larger payloads, so let coreMQTT
	 * send each vector through send() instead. */

	s_fixed_buffer.pBuffer = s_network_buffer;
	s_fixed_buffer.size = sizeof(s_network_buffer);

	status = MQTT_Init(&s_mqtt_ctx, &s_transport, core_mqtt_client_get_time_ms,
			   core_mqtt_client_event_callback, &s_fixed_buffer);
	if (status != MQTTSuccess) {
		BK_LOGE(TAG, "MQTT_Init failed status=%s\r\n", MQTT_Status_strerror(status));
		goto fail;
	}

	status = MQTT_InitStatefulQoS(&s_mqtt_ctx,
				      s_outgoing_publishes,
				      CONFIG_COREMQTT_MAX_INFLIGHT,
				      s_incoming_publishes,
				      CONFIG_COREMQTT_MAX_INFLIGHT,
				      s_ack_props_buf,
				      sizeof(s_ack_props_buf));
	if (status != MQTTSuccess) {
		BK_LOGE(TAG, "MQTT_InitStatefulQoS failed status=%s\r\n",
			MQTT_Status_strerror(status));
		goto fail;
	}

	connect_info.cleanSession = true;
	connect_info.keepAliveSeconds = CORE_MQTT_KEEP_ALIVE_SECONDS;
	connect_info.pClientIdentifier = client_id;
	connect_info.clientIdentifierLength = os_strlen(client_id);
	if (s_username) {
		connect_info.pUserName = s_username;
		connect_info.userNameLength = os_strlen(s_username);
	}
	if (s_password) {
		connect_info.pPassword = s_password;
		connect_info.passwordLength = os_strlen(s_password);
	}

	BK_LOGI(TAG, "connect host=%s port=%u tls=%d client=%s mqtt=5\r\n",
		s_host, s_port, (int)s_use_tls, client_id);

	core_mqtt_transport_set_connack_mode(&s_net_ctx);

	connect_start_ms = core_mqtt_client_get_time_ms();
	status = MQTT_Connect(&s_mqtt_ctx, &connect_info, NULL,
			      CORE_MQTT_CONNECT_TIMEOUT_MS, &session_present, NULL, NULL);
	if (status != MQTTSuccess) {
		uint8_t pending[16];
		int32_t pending_len;

		core_mqtt_transport_get_stats(&tx_bytes, &rx_bytes);
		BK_LOGW(TAG, "MQTT_Connect fail tx=%lu rx=%lu status=%s elapsed=%ums\r\n",
			(unsigned long)tx_bytes, (unsigned long)rx_bytes,
			MQTT_Status_strerror(status),
			(unsigned)(core_mqtt_client_get_time_ms() - connect_start_ms));

		pending_len = core_mqtt_transport_drain(&s_net_ctx, pending, sizeof(pending));
		if (pending_len > 0) {
			BK_LOGW(TAG, "pending rx after connect fail len=%ld first=0x%02x\r\n",
				(long)pending_len, pending[0]);
		}

		{
			uint8_t connack_reason =
				s_mqtt_ctx.connectionProperties.connackReasonCode;
			core_mqtt_client_stage_t stage =
				(status == MQTTServerRefused) ?
					CORE_MQTT_CLIENT_STAGE_CONNACK :
					CORE_MQTT_CLIENT_STAGE_MQTT_CONNECT;

			core_mqtt_client_record_result(stage, (int)status,
						       connack_reason);
			if (stage == CORE_MQTT_CLIENT_STAGE_CONNACK) {
				BK_LOGW(TAG, "connect refused by server reason=0x%02x\r\n",
					connack_reason);
			} else {
				BK_LOGW(TAG, "connect failed stage=%s status=%s\r\n",
					core_mqtt_client_stage_str(stage),
					MQTT_Status_strerror(status));
			}
		}

		goto fail;
	}

	core_mqtt_transport_set_nonblock_mode(&s_net_ctx, true);

	s_mqtt_connected = 1;
	core_mqtt_client_record_result(CORE_MQTT_CLIENT_STAGE_CONNECTED,
				       (int)MQTTSuccess, 0);
	s_last_result.disconnect_reason = 0U;
	BK_LOGI(TAG, "online (MQTT v5)\r\n");

	if (s_sub_topic && s_mqtt_mutex) {
		rtos_lock_mutex(&s_mqtt_mutex);
		(void)core_mqtt_client_do_subscribe();
		rtos_unlock_mutex(&s_mqtt_mutex);
	}

	core_mqtt_client_notify_link(true, &s_last_result);

	return 0;

fail:
	core_mqtt_client_cleanup_session();
	return -1;
}

static void core_mqtt_client_thread(void *arg)
{
	uint32_t tx_bytes = 0;
	uint32_t rx_bytes = 0;

	(void)arg;

	while (s_mqtt_running) {
		core_mqtt_client_wait_for_network();
		if (!s_mqtt_running)
			break;

		if (core_mqtt_client_establish_session() != 0) {
			if (!s_mqtt_running)
				break;

			if (s_last_result.stage == CORE_MQTT_CLIENT_STAGE_CONNACK &&
			    (s_last_result.connack_reason ==
				     MQTT_REASON_CONNACK_BAD_USER_NAME_OR_PASSWORD ||
			     s_last_result.connack_reason ==
				     MQTT_REASON_CONNACK_NOT_AUTHORIZED)) {
				if (!s_wait_credentials) {
					s_wait_credentials = 1;
					core_mqtt_client_notify_link(false, &s_last_result);
				}
				while (s_mqtt_running && s_wait_credentials)
					rtos_delay_milliseconds(100);
				continue;
			}

			if (s_wifi_has_ip) {
				BK_LOGW(TAG, "connect failed, retry in %us\r\n",
					(unsigned)(CORE_MQTT_RECONNECT_DELAY_MS / 1000U));
				rtos_delay_milliseconds(CORE_MQTT_RECONNECT_DELAY_MS);
			}
			continue;
		}

		while (s_mqtt_running && s_mqtt_connected) {
			if (!core_mqtt_client_process_loop_once(&tx_bytes, &rx_bytes)) {
				s_last_result.stage = CORE_MQTT_CLIENT_STAGE_DISCONNECTED;
				BK_LOGW(TAG, "disconnected\r\n");
				break;
			}

			core_mqtt_client_send_queued_publish();
			rtos_delay_milliseconds(CORE_MQTT_PROCESS_LOOP_DELAY_MS);
		}

		if (!s_mqtt_running)
			break;

		BK_LOGW(TAG, "offline\r\n");
		core_mqtt_client_cleanup_session();

		if (s_wifi_has_ip) {
			BK_LOGI(TAG, "reconnect in %us\r\n",
				(unsigned)(CORE_MQTT_RECONNECT_DELAY_MS / 1000U));
			rtos_delay_milliseconds(CORE_MQTT_RECONNECT_DELAY_MS);
		}
	}

	core_mqtt_client_cleanup_session();
	core_mqtt_client_release_config();
	core_mqtt_client_wifi_cb_unregister();
	if (s_mqtt_mutex) {
		rtos_deinit_mutex(&s_mqtt_mutex);
		s_mqtt_mutex = NULL;
	}
	s_mqtt_connected = 0;
	s_mqtt_running = 0;
	s_mqtt_started = 0;
	s_mqtt_thread = NULL;
	rtos_delete_thread(NULL);
}

static int core_mqtt_client_start(const core_mqtt_client_config_t *config)
{
	bk_err_t ret;

	if (s_mqtt_running) {
		BK_LOGW(TAG, "mqtt already running, call mqttdestroy first\r\n");
		return -1;
	}

	if (!config || !config->host)
		return -1;

	if (core_mqtt_client_parse_host_port(config->host) != 0)
		return -1;
	if (core_mqtt_client_save_client_id(config->client_id) != 0)
		return -1;
	if (core_mqtt_client_save_string(&s_username, config->username) != 0) {
		core_mqtt_client_release_config();
		return -1;
	}
	if (core_mqtt_client_save_password(&s_password, config->password) != 0) {
		core_mqtt_client_release_config();
		return -1;
	}
	s_mqtt_mutex = NULL;
	if (rtos_init_mutex(&s_mqtt_mutex) != kNoErr) {
		core_mqtt_client_release_config();
		return -1;
	}

	core_mqtt_client_wifi_cb_register();

	s_cred_pending = 0;
	s_wait_credentials = 0;
	s_mqtt_running = 1;
	ret = rtos_create_thread(&s_mqtt_thread, BEKEN_DEFAULT_WORKER_PRIORITY,
				 "core_mqtt_client", core_mqtt_client_thread,
				 CONFIG_COREMQTT_THREAD_STACK_SIZE, NULL);
	if (ret != kNoErr) {
		s_mqtt_running = 0;
		core_mqtt_client_wifi_cb_unregister();
		core_mqtt_client_release_config();
		rtos_deinit_mutex(&s_mqtt_mutex);
		s_mqtt_mutex = NULL;
		return -1;
	}

	s_mqtt_started = 1;
	return 0;
}

void core_mqtt_client_config_init(core_mqtt_client_config_t *config)
{
	if (!config)
		return;

	memset(config, 0, sizeof(*config));
}

int core_mqtt_client_connect_ex(const core_mqtt_client_config_t *config)
{
	uint32_t waited = 0;
	int ret;

	if (!config || !config->host)
		return -1;

	/* Drop the result of the previous attempt. */
	core_mqtt_client_record_result(CORE_MQTT_CLIENT_STAGE_NONE, 0, 0);

	ret = core_mqtt_client_start(config);
	if (ret != 0) {
		BK_LOGI(TAG, "core_mqtt_client_connect_ex ret=%d\r\n", ret);
		return ret;
	}

	while (!s_mqtt_connected && s_mqtt_running && !s_wait_credentials &&
	       waited < CORE_MQTT_CONNECT_WAIT_TIMEOUT_MS) {
		rtos_delay_milliseconds(50);
		waited += 50;
	}

	if (!s_mqtt_connected) {
		if (s_last_result.stage == CORE_MQTT_CLIENT_STAGE_CONNACK) {
			BK_LOGW(TAG, "connect failed, connack refused reason=0x%02x\r\n",
				s_last_result.connack_reason);
		} else if (s_last_result.stage == CORE_MQTT_CLIENT_STAGE_MQTT_CONNECT) {
			BK_LOGW(TAG, "connect failed, stage=%s status=%s\r\n",
				core_mqtt_client_stage_str(s_last_result.stage),
				MQTT_Status_strerror((MQTTStatus_t)s_last_result.mqtt_status));
		} else {
			BK_LOGW(TAG, "connect failed, stage=%s\r\n",
				core_mqtt_client_stage_str(s_last_result.stage));
		}
		core_mqtt_client_destroy();
		ret = -1;
	} else {
		ret = 0;
	}

	BK_LOGI(TAG, "core_mqtt_client_connect_ex ret=%d\r\n", ret);
	return ret;
}

int core_mqtt_client_connect(const char *host, const char *username, const char *password)
{
	core_mqtt_client_config_t config;

	core_mqtt_client_config_init(&config);
	config.host = host;
	config.username = username;
	config.password = password;

	return core_mqtt_client_connect_ex(&config);
}

int core_mqtt_client_set_message_callback(core_mqtt_client_message_callback_t callback,
				   void *user_data)
{
	s_message_callback = callback;
	s_message_user_data = user_data;
	return 0;
}

int core_mqtt_client_set_link_callback(core_mqtt_client_link_callback_t callback)
{
	s_link_callback = callback;
	return 0;
}

int core_mqtt_client_wait_publish_drained(uint32_t timeout_ms)
{
	uint32_t waited = 0;

	while (waited < timeout_ms) {
		bool empty;

		if (!s_mqtt_mutex)
			return 0;
		rtos_lock_mutex(&s_mqtt_mutex);
		empty = s_publish_count == 0;
		rtos_unlock_mutex(&s_mqtt_mutex);
		if (empty)
			return 0;
		rtos_delay_milliseconds(20);
		waited += 20;
	}
	return -1;
}

int core_mqtt_client_subscribe(const char *topic)
{
	int ret = -1;

	if (!topic || topic[0] == '\0') {
		BK_LOGW(TAG, "subscribe topic is empty\r\n");
		return -1;
	}

	if (!s_mqtt_started || !s_mqtt_connected) {
		BK_LOGW(TAG, "mqtt not connected\r\n");
		return -1;
	}

	if (s_sub_topic) {
		os_free(s_sub_topic);
		s_sub_topic = NULL;
	}
	if (s_pub_topic) {
		os_free(s_pub_topic);
		s_pub_topic = NULL;
	}

	if (core_mqtt_client_save_string(&s_sub_topic, topic) != 0)
		return -1;
	if (core_mqtt_client_save_string(&s_pub_topic, topic) != 0) {
		os_free(s_sub_topic);
		s_sub_topic = NULL;
		return -1;
	}

	rtos_lock_mutex(&s_mqtt_mutex);
	ret = core_mqtt_client_do_subscribe();
	rtos_unlock_mutex(&s_mqtt_mutex);

	BK_LOGI(TAG, "core_mqtt_client_subscribe ret=%d\r\n", ret);
	return ret;
}

int core_mqtt_client_wait_suback(uint32_t timeout_ms)
{
	uint32_t waited = 0;

	if (timeout_ms == 0)
		timeout_ms = CORE_MQTT_SUBACK_TIMEOUT_MS;

	if (!s_mqtt_started || !s_mqtt_connected || s_suback_packet_id == 0) {
		BK_LOGW(TAG, "cannot wait SUBACK, mqtt or subscribe not ready\r\n");
		return -1;
	}

	while (s_suback_received == 0 && s_mqtt_running &&
	       s_mqtt_connected && waited < timeout_ms) {
		rtos_delay_milliseconds(20);
		waited += 20;
	}

	if (s_suback_received != 1) {
		if (s_suback_received == 0) {
			BK_LOGW(TAG, "wait SUBACK timeout packetId=%u\r\n",
				s_suback_packet_id);
		} else {
			BK_LOGW(TAG, "wait SUBACK refused packetId=%u\r\n",
				s_suback_packet_id);
		}
		return -1;
	}

	BK_LOGI(TAG, "wait SUBACK done packetId=%u\r\n", s_suback_packet_id);
	return 0;
}

int core_mqtt_client_publish(const char *topic, const void *payload, size_t payload_len)
{
	core_mqtt_publish_message_t *message;
	const char *pub_topic;
	size_t topic_len;
	size_t alloc_size;

	if (!s_mqtt_started || !s_mqtt_connected) {
		BK_LOGW(TAG, "mqtt not connected\r\n");
		return -1;
	}

	if (!payload || payload_len == 0)
		return -1;

	pub_topic = (topic && topic[0]) ? topic : s_pub_topic;
	if (!pub_topic) {
		BK_LOGW(TAG, "publish topic is null\r\n");
		return -1;
	}

	topic_len = os_strlen(pub_topic);
	if (topic_len > SIZE_MAX - sizeof(*message) - 1)
		return -1;

	alloc_size = sizeof(*message) + topic_len + 1;
	if (payload_len > SIZE_MAX - alloc_size)
		return -1;
	alloc_size += payload_len;
	message = os_malloc(alloc_size);
	if (!message)
		return -1;

	message->next = NULL;
	message->topic_len = topic_len;
	message->payload_len = payload_len;
	os_memcpy(message->data, pub_topic, topic_len);
	message->data[topic_len] = '\0';
	os_memcpy(message->data + topic_len + 1, payload, payload_len);

	rtos_lock_mutex(&s_mqtt_mutex);
	if (s_publish_count >= CORE_MQTT_PUBLISH_QUEUE_DEPTH) {
		rtos_unlock_mutex(&s_mqtt_mutex);
		os_free(message);
		BK_LOGW(TAG, "publish queue full\r\n");
		return -1;
	}
	if (s_publish_tail)
		s_publish_tail->next = message;
	else
		s_publish_head = message;
	s_publish_tail = message;
	s_publish_count++;
	rtos_unlock_mutex(&s_mqtt_mutex);

	return 0;
}

int core_mqtt_client_destroy(void)
{
	uint32_t waited = 0;

	if (!s_mqtt_running && !s_mqtt_started)
		return 0;

	BK_LOGI(TAG, "destroy mqtt session\r\n");
	s_mqtt_running = 0;
	core_mqtt_client_interrupt_socket();

	while (s_mqtt_started && waited < CORE_MQTT_DESTROY_WAIT_MS) {
		rtos_delay_milliseconds(20);
		waited += 20;
	}

	if (s_mqtt_started) {
		BK_LOGW(TAG, "destroy timeout\r\n");
		return -1;
	}

	BK_LOGI(TAG, "core_mqtt_client_destroy done\r\n");
	return 0;
}
