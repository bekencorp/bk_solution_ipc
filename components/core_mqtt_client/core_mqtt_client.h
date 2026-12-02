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

#ifndef CORE_MQTT_CLIENT_H
#define CORE_MQTT_CLIENT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* CLI placeholder: mqttconnect ... JWP  -> use JWT below */
#define CORE_MQTT_CLIENT_JWT_PASSWORD_PLACEHOLDER  "JWP"
#define CORE_MQTT_CLIENT_JWT_PASSWORD \
	"eyJhbGciOiJIUzI1NiIsInR5cCI6IkpXVCJ9.eyJzdWIiOiJ0ZXN0IiwiZXhwIjoxNzg3Mjk3OTc0fQ.EHJ57TKJJJse7wMkasajbykJ-_ePblHeAVlQw48qa9g"

typedef struct {
	const char *host;
	const char *client_id;
	const char *username;
	const char *password;
} core_mqtt_client_config_t;

typedef void (*core_mqtt_client_message_callback_t)(const char *topic,
					     size_t topic_len,
					     const void *payload,
					     size_t payload_len,
					     void *user_data);

/* Where the last connect attempt failed. */
typedef enum {
	CORE_MQTT_CLIENT_STAGE_NONE = 0,
	CORE_MQTT_CLIENT_STAGE_TRANSPORT,     /* DNS / socket / TCP / TLS */
	CORE_MQTT_CLIENT_STAGE_MQTT_CONNECT,  /* MQTT CONNECT packet / send */
	CORE_MQTT_CLIENT_STAGE_CONNACK,       /* server returned a refused CONNACK */
	CORE_MQTT_CLIENT_STAGE_CONNECTED,
	CORE_MQTT_CLIENT_STAGE_DISCONNECTED,
} core_mqtt_client_stage_t;

typedef struct {
	core_mqtt_client_stage_t stage;
	int mqtt_status;          /* MQTTStatus_t (0 = MQTTSuccess) */
	uint8_t connack_reason;   /* 0x86/0x87/... when stage == CONNACK */
	uint8_t disconnect_reason;/* server DISCONNECT reason code, if any */
} core_mqtt_client_result_t;

/* Called from the MQTT thread. Do not block or call core_mqtt_client_destroy(). */
typedef void (*core_mqtt_client_link_callback_t)(bool connected,
						 const core_mqtt_client_result_t *result);

void core_mqtt_client_get_last_result(core_mqtt_client_result_t *result);
/* True once started, until destroy completes. */
bool core_mqtt_client_is_started(void);
/* True while the MQTT session is established. */
bool core_mqtt_client_is_connected(void);
int core_mqtt_client_set_credentials(const char *username, const char *password);

void core_mqtt_client_config_init(core_mqtt_client_config_t *config);
int core_mqtt_client_connect_ex(const core_mqtt_client_config_t *config);
int core_mqtt_client_connect(const char *host, const char *username, const char *password);
int core_mqtt_client_set_message_callback(core_mqtt_client_message_callback_t callback,
				   void *user_data);
int core_mqtt_client_set_link_callback(core_mqtt_client_link_callback_t callback);
int core_mqtt_client_subscribe(const char *topic);
int core_mqtt_client_wait_suback(uint32_t timeout_ms);
int core_mqtt_client_publish(const char *topic, const void *payload, size_t payload_len);
void core_mqtt_client_clear_publish_queue(void);
int core_mqtt_client_wait_publish_drained(uint32_t timeout_ms);
int core_mqtt_client_destroy(void);

#endif /* CORE_MQTT_CLIENT_H */
