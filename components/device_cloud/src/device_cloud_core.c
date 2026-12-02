#include "device_cloud_internal.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <components/bk_frame_buffer.h>
#include <components/bk_platform.h>
#include <components/app_time_intf.h>
#include <components/log.h>
#include <components/netif.h>
#include <components/webclient.h>
#include "cJSON.h"
#include <driver/aon_rtc.h>
#include <os/mem.h>
#include <os/str.h>

#include "bk_ef.h"
#include "core_mqtt_client.h"
#if defined(CONFIG_INTEGRATION_DOORBELL) && (CONFIG_INTEGRATION_DOORBELL)
#include "doorbell_comm.h"
#endif

#include "doorbell_boarding.h"

#define TAG "dev_cloud"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

/* --------------------------------------------------------------------------
 * Headers, macros, and globals
 * -------------------------------------------------------------------------- */

extern int webclient_connect(struct webclient_session *session, const char *URI);
extern int webclient_send_header(struct webclient_session *session, int method);
extern int webclient_handle_response(struct webclient_session *session);

device_cloud_ctx_t s_device_cloud;
device_cloud_mqtt_ctx_t g_cloud_mqtt;
device_cloud_identity_ctx_t *g_cloud_identity = NULL;
bool g_cloud_profile_cleared = false;
static device_cloud_provision_ctx_t *s_provision = NULL;
static device_cloud_temp_mqtt_ctx_t *s_temp_mqtt = NULL;
static device_cloud_command_cb_t s_command_cb = NULL;
static device_cloud_link_cb_t s_link_cb = NULL;
static volatile int s_connect_online_active = 0;
static volatile bool s_mqtt_auth_refresh_running = false;

static bk_err_t device_cloud_start_p2p_service(void);
static bk_err_t device_cloud_start_provision(void);
static void device_cloud_free_provision_context(void);
static bk_err_t device_cloud_handle_runtime_command(const void *payload, size_t payload_len);
static void device_cloud_link_changed(bool connected,
                                      const core_mqtt_client_result_t *result);

#define DEVICE_CLOUD_BLE_ACCEPT_RSP_SIZE        128
#define DEVICE_CLOUD_BLE_DISCONNECT_DELAY_MS    100
#define DEVICE_CLOUD_BLE_PROVISION_METHOD       "ipc.provision.start"
#define DEVICE_CLOUD_MQTT_AUTH_STACK            4096

static void device_cloud_ble_json_rx_cb(const uint8_t *data, uint16_t length, void *user_data);

/* --------------------------------------------------------------------------
 * Basic and context utilities
 * -------------------------------------------------------------------------- */

void device_cloud_emit_event(device_cloud_event_t event, bk_err_t result)
{
    device_cloud_event_data_t data = {
        .result = result,
        .data = NULL,
        .data_len = 0,
    };

    if (s_device_cloud.event_cb) {
        s_device_cloud.event_cb(event, &data, s_device_cloud.event_user_data);
    }
}

static void device_cloud_emit_online(void)
{
    device_cloud_emit_event(DEVICE_CLOUD_EVENT_ONLINE, BK_OK);
}

void device_cloud_free_binding_payload(void)
{
    if (!s_provision) {
        return;
    }

    if (s_provision->binding_payload) {
        os_memset(s_provision->binding_payload, 0, s_provision->binding_payload_len);
        bk_frame_buffer_free(s_provision->binding_payload);
        s_provision->binding_payload = NULL;
    }
    s_provision->binding_payload_len = 0;
}

static bk_err_t device_cloud_alloc_identity_context(void)
{
    if (g_cloud_identity) {
        return BK_OK;
    }

    g_cloud_identity = (device_cloud_identity_ctx_t *)bk_frame_buffer_malloc(MEM_SLAB_HEAP_UNCODED, sizeof(*g_cloud_identity));
    if (!g_cloud_identity) {
        return BK_ERR_NO_MEM;
    }

    os_memset(g_cloud_identity, 0, sizeof(*g_cloud_identity));
    return BK_OK;
}

static void device_cloud_free_identity_context(void)
{
    if (!g_cloud_identity) {
        return;
    }

    os_memset(g_cloud_identity, 0, sizeof(*g_cloud_identity));
    bk_frame_buffer_free(g_cloud_identity);
    g_cloud_identity = NULL;
}

static void device_cloud_free_temp_mqtt_context(void)
{
    if (!s_temp_mqtt) {
        return;
    }

    os_memset(s_temp_mqtt, 0, sizeof(*s_temp_mqtt));
    bk_frame_buffer_free(s_temp_mqtt);
    s_temp_mqtt = NULL;
}

static bk_err_t device_cloud_alloc_temp_mqtt_context(void)
{
    device_cloud_free_temp_mqtt_context();

    s_temp_mqtt = (device_cloud_temp_mqtt_ctx_t *)bk_frame_buffer_malloc(MEM_SLAB_HEAP_UNCODED, sizeof(*s_temp_mqtt));
    if (!s_temp_mqtt) {
        return BK_ERR_NO_MEM;
    }

    os_memset(s_temp_mqtt, 0, sizeof(*s_temp_mqtt));
    return BK_OK;
}

static void device_cloud_free_provision_context(void)
{
    device_cloud_provision_ctx_t *provision = s_provision;

    device_cloud_free_temp_mqtt_context();

    if (!provision) {
        return;
    }

    device_cloud_free_binding_payload();
    os_memset(provision, 0, sizeof(*provision));
    bk_frame_buffer_free(provision);
    s_provision = NULL;
}

static bk_err_t device_cloud_alloc_provision_context(void)
{
    if (s_provision) {
        return BK_ERR_STATE;
    }

    s_provision = (device_cloud_provision_ctx_t *)bk_frame_buffer_malloc(MEM_SLAB_HEAP_UNCODED, sizeof(*s_provision));
    if (!s_provision) {
        return BK_ERR_NO_MEM;
    }

    os_memset(s_provision, 0, sizeof(*s_provision));
    return BK_OK;
}

bk_err_t device_cloud_save_string(char *dst, size_t dst_len, const char *src)
{
    size_t src_len;

    src_len = os_strlen(src);
    if (src_len >= dst_len) {
        return BK_ERR_PARAM;
    }

    os_memcpy(dst, src, src_len + 1);
    return BK_OK;
}

static bk_err_t device_cloud_apply_profile(const device_cloud_profile_config_t *config)
{
    if (!config) {
        return BK_ERR_PARAM;
    }
    if (!config->registered) {
        return BK_ERR_STATE;
    }

    g_cloud_identity->device_id = config->device_id;

    if (device_cloud_wifi_set_config(&config->wifi) != BK_OK) {
        return BK_FAIL;
    }
    if (device_cloud_save_string(g_cloud_identity->device_uid,
                                 sizeof(g_cloud_identity->device_uid),
                                 config->device_uid) != BK_OK ||
        device_cloud_save_string(g_cloud_identity->device_auth_token,
                                 sizeof(g_cloud_identity->device_auth_token),
                                 config->device_auth_token) != BK_OK ||
        device_cloud_save_string(g_cloud_identity->iot_server_url,
                                 sizeof(g_cloud_identity->iot_server_url),
                                 config->iot_server_url) != BK_OK ||
        device_cloud_save_string(g_cloud_identity->msg_server_url,
                                 sizeof(g_cloud_identity->msg_server_url),
                                 config->msg_server_url) != BK_OK ||
        device_cloud_save_string(g_cloud_identity->p2p_did,
                                 sizeof(g_cloud_identity->p2p_did),
                                 config->p2p_did) != BK_OK ||
        device_cloud_save_string(g_cloud_identity->p2p_api_license,
                                 sizeof(g_cloud_identity->p2p_api_license),
                                 config->p2p_api_license) != BK_OK ||
        device_cloud_save_string(g_cloud_identity->p2p_key,
                                 sizeof(g_cloud_identity->p2p_key),
                                 config->p2p_key) != BK_OK ||
        device_cloud_save_string(g_cloud_identity->p2p_init_string,
                                 sizeof(g_cloud_identity->p2p_init_string),
                                 config->p2p_init_string) != BK_OK ||
        device_cloud_save_string(g_cloud_mqtt.mqtt_broker_url,
                                 sizeof(g_cloud_mqtt.mqtt_broker_url),
                                 config->mqtt_broker_url) != BK_OK ||
        device_cloud_save_string(g_cloud_mqtt.mqtt_client_id,
                                 sizeof(g_cloud_mqtt.mqtt_client_id),
                                 config->mqtt_client_id) != BK_OK ||
        device_cloud_save_string(g_cloud_mqtt.mqtt_username,
                                 sizeof(g_cloud_mqtt.mqtt_username),
                                 config->mqtt_username) != BK_OK ||
        device_cloud_save_string(g_cloud_mqtt.mqtt_password,
                                 sizeof(g_cloud_mqtt.mqtt_password),
                                 config->mqtt_password) != BK_OK) {
        return BK_FAIL;
    }
    g_cloud_mqtt.mqtt_expires_in = 0;
    return BK_OK;
}

static cJSON *device_cloud_get_data_object(cJSON *root)
{
    cJSON *data;

    if (!root || !cJSON_IsObject(root)) {
        return NULL;
    }

    data = cJSON_GetObjectItem(root, "data");
    if (!data || !cJSON_IsObject(data)) {
        return NULL;
    }

    return data;
}

static const char *device_cloud_get_json_string(cJSON *object, const char *name)
{
    cJSON *item;

    if (!object || !name) {
        return NULL;
    }

    item = cJSON_GetObjectItem(object, name);
    if (!item || !cJSON_IsString(item) || !item->valuestring) {
        return NULL;
    }

    return item->valuestring;
}

static cJSON *device_cloud_get_json_object(cJSON *object, const char *name)
{
    cJSON *item;

    if (!object || !name) {
        return NULL;
    }

    item = cJSON_GetObjectItem(object, name);
    if (!item || !cJSON_IsObject(item)) {
        return NULL;
    }

    return item;
}

static int device_cloud_get_json_int(cJSON *object, const char *name, int default_value)
{
    cJSON *item;

    if (!object || !name) {
        return default_value;
    }

    item = cJSON_GetObjectItem(object, name);
    if (!item || !cJSON_IsNumber(item)) {
        return default_value;
    }

    return item->valueint;
}

/* --------------------------------------------------------------------------
 * HTTP and fixed cloud APIs
 * -------------------------------------------------------------------------- */

static bk_err_t device_cloud_build_url(char *url, size_t url_len, const char *base, const char *path)
{
    const char *p = path;
    int ret;

    if (!url || !base) {
        return BK_ERR_PARAM;
    }

    if (!p || p[0] == '\0') {
        p = "/";
    }

    if (os_strncmp(p, "http://", 7) == 0 ||
        os_strncmp(p, "https://", 8) == 0) {
        ret = os_snprintf(url, url_len, "%s", p);
    } else if (p[0] == '/') {
        ret = os_snprintf(url, url_len, "%s%s", base, p);
    } else {
        ret = os_snprintf(url, url_len, "%s/%s", base, p);
    }

    if (ret < 0 || (size_t)ret >= url_len) {
        return BK_ERR_PARAM;
    }

    return BK_OK;
}

static bk_err_t device_cloud_http_post(const char *url, const char *body, const char *token, char **response_out, size_t *response_len_out)
{
    struct webclient_session *session = NULL;
    void *response = NULL;
    size_t response_len = 0;
    size_t body_len = body ? os_strlen(body) : 0;
    int status;
    bk_err_t ret = BK_FAIL;

    session = webclient_session_create(DEVICE_CLOUD_HTTP_HEADER_SIZE);
    if (!session) {
        LOGE("create webclient session failed\r\n");
        return BK_ERR_NO_MEM;
    }

    if (token && token[0] && webclient_header_fields_add(session, "Authorization: Bearer %s\r\n", token) < 0) {
        LOGE("add Authorization header failed\r\n");
        goto out;
    }

    if (webclient_header_fields_add(session, "Accept: */*\r\n") < 0 ||
        webclient_header_fields_add(session, "Content-Length: %u\r\n", (unsigned int)body_len) < 0 ||
        webclient_header_fields_add(session, "Content-Type: application/json\r\n") < 0) {
        LOGE("add HTTP headers failed\r\n");
        goto out;
    }

    status = webclient_post(session, url, body ? body : "", body_len);
    if (status < 0) {
        LOGE("POST %s failed, ret=%d\r\n", url, status);
        goto out;
    }
    LOGI("POST %s status=%d\r\n", url, status);

    if (webclient_response(session, &response, &response_len) < 0) {
        LOGE("read HTTP response failed\r\n");
        goto out;
    }
    LOGI("HTTP response length=%u\r\n", (unsigned int)response_len);

    if (status < 200 || status >= 400) {
        goto out;
    }

    if (response_out && response_len_out) {
        *response_out = (char *)response;
        *response_len_out = response_len;
        response = NULL;
    }
    ret = BK_OK;

out:
    if (response) {
        web_free(response);
    }
    webclient_close(session);
    return ret;
}

static bk_err_t device_cloud_http_put(const char *url, const void *data, uint32_t data_len)
{
    struct webclient_session *session = NULL;
    int ret;
    int status;

    if (!url || !data || data_len == 0) {
        return BK_ERR_PARAM;
    }

    session = webclient_session_create(DEVICE_CLOUD_HTTP_HEADER_SIZE);
    if (!session) {
        LOGE("create webclient session failed\r\n");
        return BK_ERR_NO_MEM;
    }

    ret = webclient_connect(session, url);
    if (ret != WEBCLIENT_OK) {
        LOGE("PUT connect %s failed, ret=%d\r\n", url, ret);
        goto out;
    }

    if (webclient_header_fields_add(session, "PUT %s HTTP/1.1\r\n", session->req_url ? session->req_url : "/") < 0 ||
        webclient_header_fields_add(session, "Host: %s\r\n", session->host ? session->host : "") < 0 ||
        webclient_header_fields_add(session, "Content-Length: %u\r\n", (unsigned int)data_len) < 0 ||
        webclient_header_fields_add(session, "Content-Type: image/jpeg\r\n") < 0 ||
        webclient_header_fields_add(session, "User-Agent: RT-Thread HTTP Agent\r\n") < 0 ||
        webclient_header_fields_add(session, "Accept: */*\r\n\r\n") < 0) {
        LOGE("build PUT header failed\r\n");
        ret = BK_ERR_NO_MEM;
        goto out;
    }

    ret = webclient_send_header(session, WEBCLIENT_USER_METHOD);
    if (ret != WEBCLIENT_OK) {
        LOGE("send PUT header failed, ret=%d\r\n", ret);
        goto out;
    }

    ret = webclient_write(session, data, data_len);
    if (ret < 0) {
        LOGE("send PUT body failed, ret=%d\r\n", ret);
        goto out;
    }

    status = webclient_handle_response(session);
    LOGI("PUT upload image status=%d size=%u\r\n", status, (unsigned int)data_len);
    ret = (status >= 200 && status < 300) ? BK_OK : BK_FAIL;

out:
    webclient_close(session);
    return ret;
}

static bk_err_t device_cloud_parse_mqtt_credentials(const char *response)
{
    cJSON *root;
    cJSON *data;
    const char *broker_url;
    const char *client_id;
    const char *username;
    const char *token;
    bk_err_t ret = BK_FAIL;

    root = cJSON_Parse(response);
    if (!root) {
        LOGE("parse mqtt credentials response failed\r\n");
        return BK_FAIL;
    }

    data = device_cloud_get_data_object(root);
    broker_url = device_cloud_get_json_string(data, "broker_url");
    client_id = device_cloud_get_json_string(data, "client_id");
    username = device_cloud_get_json_string(data, "username");
    token = device_cloud_get_json_string(data, "token");
    if (!broker_url || !client_id || !username || !token) {
        LOGE("mqtt credentials response missing field\r\n");
        goto out;
    }

    if (device_cloud_save_string(g_cloud_mqtt.mqtt_broker_url, sizeof(g_cloud_mqtt.mqtt_broker_url), broker_url) != BK_OK ||
        device_cloud_save_string(g_cloud_mqtt.mqtt_client_id, sizeof(g_cloud_mqtt.mqtt_client_id), client_id) != BK_OK ||
        device_cloud_save_string(g_cloud_mqtt.mqtt_username, sizeof(g_cloud_mqtt.mqtt_username), username) != BK_OK ||
        device_cloud_save_string(g_cloud_mqtt.mqtt_password, sizeof(g_cloud_mqtt.mqtt_password), token) != BK_OK) {
        goto out;
    }

    g_cloud_mqtt.mqtt_expires_in = device_cloud_get_json_int(data, "expires_in", 0);
    LOGI("MQTT credential ready broker=%s client_id=%s username=%s token_len=%u expires_in=%d\r\n",
         g_cloud_mqtt.mqtt_broker_url,
         g_cloud_mqtt.mqtt_client_id,
         g_cloud_mqtt.mqtt_username,
         (unsigned int)os_strlen(g_cloud_mqtt.mqtt_password),
         g_cloud_mqtt.mqtt_expires_in);
    ret = BK_OK;

out:
    cJSON_Delete(root);
    return ret;
}

static bk_err_t device_cloud_fetch_mqtt_credentials(void)
{
    char url[DEVICE_CLOUD_HTTP_URL_SIZE];
    char *response = NULL;
    size_t response_len = 0;
    bk_err_t ret;

    ret = device_cloud_build_url(url, sizeof(url),
                                 g_cloud_identity->iot_server_url,
                                 DEVICE_CLOUD_IOT_MQTT_CREDENTIALS_PATH);
    if (ret != BK_OK) {
        LOGE("build mqtt credentials url failed: %d\r\n", ret);
        return ret;
    }

    ret = device_cloud_http_post(url, "{}", g_cloud_identity->device_auth_token, &response, &response_len);
    if (ret == BK_OK && response) {
        ret = device_cloud_parse_mqtt_credentials(response);
    }

    if (response) {
        web_free(response);
    }

    return ret;
}

static bk_err_t device_cloud_parse_msg_token(const char *response)
{
    cJSON *root;
    cJSON *data;
    const char *token;
    const char *msg_url;
    const char *device_uid;
    bk_err_t ret = BK_FAIL;

    root = cJSON_Parse(response);
    if (!root) {
        LOGE("parse msg token response failed\r\n");
        return BK_FAIL;
    }

    data = device_cloud_get_data_object(root);
    token = device_cloud_get_json_string(data, "token");
    msg_url = device_cloud_get_json_string(data, "msg_server_url");
    device_uid = device_cloud_get_json_string(data, "device_uid");
    if (!token || !msg_url) {
        LOGE("msg token response missing token or msg_server_url\r\n");
        goto out;
    }

    if (device_cloud_save_string(g_cloud_identity->msg_token, sizeof(g_cloud_identity->msg_token), token) != BK_OK ||
        device_cloud_save_string(g_cloud_identity->msg_server_url, sizeof(g_cloud_identity->msg_server_url), msg_url) != BK_OK) {
        goto out;
    }

    LOGI("MSG token ready msg_server_url=%s token_len=%u device_uid=%s\r\n", g_cloud_identity->msg_server_url, (unsigned int)os_strlen(g_cloud_identity->msg_token), device_uid ? device_uid : "(empty)");
    ret = BK_OK;

out:
    cJSON_Delete(root);
    return ret;
}

static bk_err_t device_cloud_fetch_msg_token(void)
{
    char url[DEVICE_CLOUD_HTTP_URL_SIZE];
    char *response = NULL;
    size_t response_len = 0;
    bk_err_t ret;

    ret = device_cloud_build_url(url, sizeof(url),
                                 g_cloud_identity->iot_server_url,
                                 DEVICE_CLOUD_IOT_MSG_TOKEN_PATH);
    if (ret != BK_OK) {
        LOGE("build msg token url failed: %d\r\n", ret);
        return ret;
    }

    ret = device_cloud_http_post(url, "{}", g_cloud_identity->device_auth_token, &response, &response_len);
    if (ret == BK_OK && response) {
        ret = device_cloud_parse_msg_token(response);
    }

    if (response) {
        web_free(response);
    }

    return ret;
}

static bk_err_t device_cloud_parse_provision_exchange(const char *response)
{
    cJSON *root;
    cJSON *data;
    const char *broker_url;
    const char *client_id;
    const char *username;
    const char *token;
    bk_err_t ret = BK_FAIL;

    if (!response || !s_provision) {
        return BK_ERR_PARAM;
    }

    LOGI("provision exchange response received\r\n");

    root = cJSON_Parse(response);
    if (!root) {
        LOGE("parse provision exchange response failed\r\n");
        return BK_FAIL;
    }

    if (device_cloud_get_json_int(root, "code", 0) != 200) {
        LOGE("provision exchange response code is not 200\r\n");
        goto out;
    }

    data = device_cloud_get_data_object(root);
    broker_url = device_cloud_get_json_string(data, "broker_url");
    client_id = device_cloud_get_json_string(data, "client_id");
    username = device_cloud_get_json_string(data, "username");
    token = device_cloud_get_json_string(data, "token");
    if (!broker_url || !broker_url[0] ||
        !client_id || !client_id[0] ||
        !username || !username[0] ||
        !token || !token[0]) {
        LOGE("provision exchange response missing required field(s)\r\n");
        goto out;
    }

    ret = device_cloud_alloc_temp_mqtt_context();
    if (ret != BK_OK) {
        goto out;
    }
    ret = BK_FAIL;

    if (device_cloud_save_string(s_temp_mqtt->broker_url,
                                 sizeof(s_temp_mqtt->broker_url),
                                 broker_url) != BK_OK ||
        device_cloud_save_string(s_temp_mqtt->client_id,
                                 sizeof(s_temp_mqtt->client_id),
                                 client_id) != BK_OK ||
        device_cloud_save_string(s_temp_mqtt->username,
                                 sizeof(s_temp_mqtt->username),
                                 username) != BK_OK ||
        device_cloud_save_string(s_temp_mqtt->password,
                                 sizeof(s_temp_mqtt->password),
                                 token) != BK_OK) {
        goto out;
    }

    LOGI("provision exchange parsed v=%d code=%s temp_broker=%s client_id=%s username=%s token_len=%u\r\n",
         s_provision->provision_version,
         s_provision->provision_code,
         s_temp_mqtt->broker_url[0] ? s_temp_mqtt->broker_url : "(empty)",
         s_temp_mqtt->client_id[0] ? s_temp_mqtt->client_id : "(empty)",
         s_temp_mqtt->username[0] ? s_temp_mqtt->username : "(empty)",
         (unsigned int)os_strlen(s_temp_mqtt->password));

    ret = BK_OK;

out:
    if (ret != BK_OK) {
        device_cloud_free_temp_mqtt_context();
    }
    cJSON_Delete(root);
    return ret;
}

static char *device_cloud_build_provision_exchange_body(void)
{
    cJSON *root;
    char *body;

    if (!s_provision) {
        return NULL;
    }

    root = cJSON_CreateObject();
    if (!root) {
        return NULL;
    }

    if (cJSON_AddStringToObject(root, "code", s_provision->provision_code) == NULL) {
        cJSON_Delete(root);
        return NULL;
    }

    body = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return body;
}

static bk_err_t device_cloud_fetch_provision_exchange(void)
{
    char *body = NULL;
    char *response = NULL;
    size_t response_len = 0;
    bk_err_t ret;

    if (!s_provision ||
        !s_provision->provision_code[0] ||
        !s_provision->provision_url[0]) {
        LOGE("provision code or url is empty\r\n");
        return BK_ERR_PARAM;
    }

    body = device_cloud_build_provision_exchange_body();
    if (!body) {
        LOGE("build provision exchange body failed\r\n");
        return BK_ERR_NO_MEM;
    }

    LOGI("start provision exchange url=%s\r\n", s_provision->provision_url);
    ret = device_cloud_http_post(s_provision->provision_url, body, NULL, &response, &response_len);
    if (ret == BK_OK && response) {
        LOGI("provision exchange HTTP response length=%u\r\n", (unsigned int)response_len);
        ret = device_cloud_parse_provision_exchange(response);
    } else if (ret == BK_OK) {
        LOGE("provision exchange response is empty\r\n");
        ret = BK_FAIL;
    }

    if (response) {
        web_free(response);
    }
    cJSON_free(body);
    return ret;
}

/* --------------------------------------------------------------------------
 * MQTT topics, publishing, and dispatch
 * -------------------------------------------------------------------------- */

static bk_err_t device_cloud_build_topic(char *topic, size_t topic_len, const char *suffix)
{
    int len;

    if (!topic || topic_len == 0 || !suffix || !suffix[0]) {
        return BK_ERR_PARAM;
    }
    if (!g_cloud_identity || !g_cloud_identity->device_uid[0]) {
        return BK_ERR_STATE;
    }

    len = os_snprintf(topic, topic_len, "ipc/%s/%s/%s",
                      DEVICE_CLOUD_PRODUCT_ID,
                      g_cloud_identity->device_uid,
                      suffix);
    if (len < 0 || (size_t)len >= topic_len) {
        LOGE("build topic failed suffix=%s\r\n", suffix);
        return BK_ERR_PARAM;
    }

    return BK_OK;
}

static bk_err_t device_cloud_build_provision_topic(char *topic, size_t topic_len, const char *suffix)
{
    int len;

    if (!topic || topic_len == 0 || !suffix ||
        !s_provision ||
        !s_provision->provision_code[0]) {
        return BK_ERR_PARAM;
    }

    len = os_snprintf(topic, topic_len, "ipc/%s/provision/%s/%s", DEVICE_CLOUD_PRODUCT_ID, s_provision->provision_code, suffix);
    if (len < 0 || (size_t)len >= topic_len) {
        LOGE("build provision topic failed suffix=%s\r\n", suffix);
        return BK_ERR_PARAM;
    }

    return BK_OK;
}

static bool device_cloud_topic_equals(const char *topic, size_t topic_len, const char *expected_topic)
{
    return topic && expected_topic &&
           topic_len == os_strlen(expected_topic) &&
           os_memcmp(topic, expected_topic, topic_len) == 0;
}

static bk_err_t device_cloud_build_ready_payload(char *payload, size_t payload_len)
{
    uint64_t timestamp = bk_aon_rtc_get_ms();
    int len;

    if (!payload || payload_len == 0 || !s_provision ||
        !s_provision->provision_code[0]) {
        return BK_ERR_PARAM;
    }

    len = os_snprintf(payload,
                      payload_len,
                      "{\"method\":\"%s\",\"params\":{\"msgId\":\"prov-ready-%s\",\"session_id\":\"%s\",\"timestamp\":%llu,\"device_info\":{\"uuid\":\"%s\",\"model_id\":\"%s\",\"firmware_version\":\"%s\"},\"from_board\":\"%s\"}}",
                      DEVICE_CLOUD_PROVISION_READY_METHOD,
                      s_provision->provision_code,
                      s_provision->provision_code,
                      (unsigned long long)timestamp,
                      DEVICE_CLOUD_PROVISION_DEVICE_UUID,
                      DEVICE_CLOUD_PROVISION_MODEL_ID,
                      DEVICE_CLOUD_PROVISION_FW_VERSION,
                      DEVICE_CLOUD_PROVISION_FROM_BOARD);
    if (len < 0 || (size_t)len >= payload_len) {
        LOGE("build readyToBind payload failed\r\n");
        return BK_ERR_PARAM;
    }

    return BK_OK;
}

static bk_err_t device_cloud_build_bound_payload(char *payload, size_t payload_len)
{
    uint64_t timestamp = bk_aon_rtc_get_ms();
    int len;

    if (!payload || payload_len == 0 || !s_provision ||
        !s_provision->provision_code[0] ||
        !g_cloud_identity->device_uid[0]) {
        return BK_ERR_PARAM;
    }

    len = os_snprintf(payload,
                      payload_len,
                      "{\"method\":\"%s\",\"params\":{\"msgId\":\"prov-bound-%s\",\"session_id\":\"%s\",\"timestamp\":%llu,\"device_uid\":\"%s\",\"persisted\":true}}",
                      DEVICE_CLOUD_PROVISION_BOUND_METHOD,
                      s_provision->provision_code,
                      s_provision->provision_code,
                      (unsigned long long)timestamp,
                      g_cloud_identity->device_uid);
    if (len < 0 || (size_t)len >= payload_len) {
        LOGE("build bound payload failed\r\n");
        return BK_ERR_PARAM;
    }

    return BK_OK;
}

static bk_err_t device_cloud_publish_bound(void)
{
    char topic[DEVICE_CLOUD_MQTT_TOPIC_SIZE];
    char payload[DEVICE_CLOUD_PROVISION_PAYLOAD_SIZE];
    int ret;

    if (device_cloud_build_provision_topic(topic, sizeof(topic), "bound") != BK_OK ||
        device_cloud_build_bound_payload(payload, sizeof(payload)) != BK_OK) {
        return BK_FAIL;
    }

    ret = core_mqtt_client_publish(topic, payload, os_strlen(payload));
    if (ret != 0) {
        LOGE("publish bound failed: %d\r\n", ret);
        return BK_FAIL;
    }

    LOGI("bound published topic=%s payload=%s\r\n", topic, payload);
    return BK_OK;
}

static bk_err_t device_cloud_publish_preview_ready(const char *preview_session_id, const char *transport, bk_err_t result)
{
    char topic[DEVICE_CLOUD_MQTT_TOPIC_SIZE];
    char *payload;
    char lan_ip_seg[NETIF_IP4_STR_LEN + 16] = { 0 };
    char timestamp[15] = "0";
    bool is_p2p;
    int len;
    bk_err_t ret;

    if (!preview_session_id || !preview_session_id[0] ||
        !transport || !transport[0]) {
        return BK_ERR_PARAM;
    }
    /* Same timestamp convention as the motion event: local time YYYYMMDDHHMMSS.
     * Keep "0" as a fallback so a missing wall clock never drops the event. */
    (void)app_time_timestr_get(timestamp, sizeof(timestamp));
    is_p2p = os_strcmp(transport, "p2p") == 0;

    /* Read the local IP in real time for LAN preview so the App can filter SDP
     * source addresses; omit the field when unavailable so the App falls back
     * to its legacy behavior */
    if (!is_p2p && result == BK_OK) {
        netif_ip4_config_t ip4 = { 0 };
        extern uint32_t uap_ip_is_start(void);
        netif_if_t ifx = uap_ip_is_start() ? NETIF_IF_AP : NETIF_IF_STA;

        if (bk_netif_get_ip4_config(ifx, &ip4) == BK_OK &&
            ip4.ip[0] != '\0' && os_strcmp(ip4.ip, "0.0.0.0") != 0) {
            os_snprintf(lan_ip_seg, sizeof(lan_ip_seg), ",\"lan_ip\":\"%s\"", ip4.ip);
        }
    }

    ret = device_cloud_build_topic(topic, sizeof(topic), "event");
    if (ret != BK_OK) {
        return ret;
    }

    payload = (char *)bk_frame_buffer_malloc(MEM_SLAB_HEAP_UNCODED,
                                             DEVICE_CLOUD_MEDIA_READY_PAYLOAD_SIZE);
    if (payload == NULL) {
        LOGE("alloc preview ready payload failed\r\n");
        return BK_ERR_NO_MEM;
    }

    if (is_p2p && result == BK_OK) {
        len = os_snprintf(
            payload,
            DEVICE_CLOUD_MEDIA_READY_PAYLOAD_SIZE,
            "{\"method\":\"%s\",\"params\":{\"msgId\":\"media-ready\",\"preview_session_id\":\"%s\",\"transport\":\"p2p\",\"did\":\"%s\",\"state\":\"ready\",\"timestamp\":%s}}",
            DEVICE_CLOUD_MEDIA_PREVIEW_READY_METHOD,
            preview_session_id,
            g_cloud_identity->p2p_did,
            timestamp);
    } else if (is_p2p) {
        len = os_snprintf(
            payload,
            DEVICE_CLOUD_MEDIA_READY_PAYLOAD_SIZE,
            "{\"method\":\"%s\",\"params\":{\"msgId\":\"media-ready\",\"preview_session_id\":\"%s\",\"transport\":\"p2p\",\"did\":\"%s\",\"state\":\"error\",\"error_code\":%d,\"timestamp\":%s}}",
            DEVICE_CLOUD_MEDIA_PREVIEW_READY_METHOD,
            preview_session_id,
            g_cloud_identity->p2p_did,
            result,
            timestamp);
    } else if (result == BK_OK) {
        len = os_snprintf(
            payload,
            DEVICE_CLOUD_MEDIA_READY_PAYLOAD_SIZE,
            "{\"method\":\"%s\",\"params\":{\"msgId\":\"media-ready\",\"preview_session_id\":\"%s\",\"transport\":\"%s\",\"state\":\"ready\"%s,\"broadcast_port\":%u,\"timestamp\":%s}}",
            DEVICE_CLOUD_MEDIA_PREVIEW_READY_METHOD,
            preview_session_id,
            transport,
            lan_ip_seg,
            (unsigned int)DEVICE_CLOUD_LAN_BROADCAST_PORT,
            timestamp);
    } else {
        len = os_snprintf(
            payload,
            DEVICE_CLOUD_MEDIA_READY_PAYLOAD_SIZE,
            "{\"method\":\"%s\",\"params\":{\"msgId\":\"media-ready\",\"preview_session_id\":\"%s\",\"transport\":\"%s\",\"state\":\"error\",\"error_code\":%d,\"timestamp\":%s}}",
            DEVICE_CLOUD_MEDIA_PREVIEW_READY_METHOD,
            preview_session_id,
            transport,
            result,
            timestamp);
    }
    if (len < 0 || (size_t)len >= DEVICE_CLOUD_MEDIA_READY_PAYLOAD_SIZE) {
        LOGE("build preview ready payload failed\r\n");
        bk_frame_buffer_free(payload);
        return BK_ERR_PARAM;
    }

    LOGI("publish preview ready session=%s transport=%s result=%d\r\n",
         preview_session_id, transport, result);
    ret = core_mqtt_client_publish(topic, payload, (size_t)len);
    if (ret != 0) {
        LOGE("publish preview ready failed: %d\r\n", ret);
        bk_frame_buffer_free(payload);
        return BK_FAIL;
    }
    bk_frame_buffer_free(payload);
    return BK_OK;
}

static void device_cloud_handle_provision_binding_result(const char *topic, size_t topic_len, const void *payload, size_t payload_len)
{
    char *payload_copy;

    if (!payload || payload_len == 0 || !s_provision ||
        s_provision->binding_result_received) {
        return;
    }

    payload_copy = (char *)bk_frame_buffer_malloc(MEM_SLAB_HEAP_UNCODED, payload_len + 1);
    if (!payload_copy) {
        LOGE("copy bindingResult payload failed, len=%u\r\n",
             (unsigned int)payload_len);
        device_cloud_emit_event(DEVICE_CLOUD_EVENT_ERROR, BK_ERR_NO_MEM);
        return;
    }
    os_memcpy(payload_copy, payload, payload_len);
    payload_copy[payload_len] = '\0';

    device_cloud_free_binding_payload();
    s_provision->binding_payload = payload_copy;
    s_provision->binding_payload_len = (uint32_t)payload_len + 1;
    s_provision->binding_result_received = true;

    LOGI("bindingResult copied topic=%.*s payload_len=%u\r\n", (int)topic_len, topic, (unsigned int)payload_len);
    device_cloud_emit_event(DEVICE_CLOUD_EVENT_BINDING_RESULT, BK_OK);
}

static bk_err_t device_cloud_publish_motion_event(const char *object_key)
{
    char topic[DEVICE_CLOUD_MQTT_TOPIC_SIZE];
    char payload[DEVICE_CLOUD_MQTT_PAYLOAD_SIZE];
    char msg_id[DEVICE_CLOUD_DEVICE_UID_SIZE + 18];
    char timestamp[15];
    uint64_t random_value;
    int len;
    int ret;

    if (!g_cloud_mqtt.mqtt_connected) {
        LOGE("MQTT is not connected\r\n");
        return BK_ERR_STATE;
    }
    if (!object_key || object_key[0] == '\0') {
        return BK_ERR_PARAM;
    }

    if (device_cloud_build_topic(topic, sizeof(topic), "event") != BK_OK) {
        return BK_ERR_PARAM;
    }

    if (app_time_timestr_get(timestamp, sizeof(timestamp)) != 0) {
        LOGE("get NTP timestamp failed\r\n");
        return BK_FAIL;
    }

    if (bk_fill_rand(&random_value, sizeof(random_value)) != 0) {
        LOGE("generate motion msgId failed\r\n");
        return BK_FAIL;
    }

    len = os_snprintf(msg_id,
                      sizeof(msg_id),
                      "%s-%016llx",
                      g_cloud_identity->device_uid,
                      (unsigned long long)random_value);
    if (len < 0 || (size_t)len >= sizeof(msg_id)) {
        LOGE("build motion msgId failed\r\n");
        return BK_ERR_PARAM;
    }

    len = os_snprintf(payload,
                      sizeof(payload),
                      "{\"method\":\"%s\",\"params\":{\"msgId\":\"%s\",\"timestamp\":%s,\"object_key\":\"%s\"}}",
                      DEVICE_CLOUD_MOTION_METHOD,
                      msg_id,
                      timestamp,
                      object_key);
    if (len < 0 || (size_t)len >= sizeof(payload)) {
        LOGE("build motion payload failed\r\n");
        return BK_ERR_PARAM;
    }

    ret = core_mqtt_client_publish(topic, payload, (size_t)len);
    if (ret != 0) {
        LOGE("publish motion event failed: %d\r\n", ret);
        return BK_FAIL;
    }

    LOGI("publish motion event topic=%s payload=%s\r\n", topic, payload);
    return BK_OK;
}

bk_err_t device_cloud_publish_sound_event(bool start)
{
    char topic[DEVICE_CLOUD_MQTT_TOPIC_SIZE];
    char payload[DEVICE_CLOUD_MQTT_PAYLOAD_SIZE];
    char msg_id[DEVICE_CLOUD_DEVICE_UID_SIZE + 18];
    char timestamp[15];
    uint64_t random_value;
    int len;
    int ret;

    if (!g_cloud_mqtt.mqtt_connected) {
        return BK_ERR_STATE;
    }
    if (device_cloud_build_topic(topic, sizeof(topic), "event") != BK_OK) {
        return BK_ERR_PARAM;
    }
    if (app_time_timestr_get(timestamp, sizeof(timestamp)) != 0) {
        return BK_FAIL;
    }
    if (bk_fill_rand(&random_value, sizeof(random_value)) != 0) {
        return BK_FAIL;
    }

    len = os_snprintf(msg_id, sizeof(msg_id), "%s-%016llx",
                      g_cloud_identity->device_uid,
                      (unsigned long long)random_value);
    if (len < 0 || (size_t)len >= sizeof(msg_id)) {
        return BK_ERR_PARAM;
    }

    len = os_snprintf(payload, sizeof(payload),
                      "{\"method\":\"%s\",\"params\":{\"msgId\":\"%s\",\"timestamp\":%s,\"state\":\"%s\"}}",
                      DEVICE_CLOUD_SOUND_METHOD,
                      msg_id,
                      timestamp,
                      start ? "start" : "stop");
    if (len < 0 || (size_t)len >= sizeof(payload)) {
        return BK_ERR_PARAM;
    }

    ret = core_mqtt_client_publish(topic, payload, (size_t)len);
    if (ret != 0) {
        LOGE("publish sound event failed: %d\r\n", ret);
        return BK_FAIL;
    }

    LOGI("publish sound event payload=%s\r\n", payload);
    return BK_OK;
}

static void device_cloud_mqtt_message_cb(const char *topic, size_t topic_len, const void *payload, size_t payload_len, void *user_data)
{
    char expected_topic[DEVICE_CLOUD_MQTT_TOPIC_SIZE];

    (void)user_data;

    if (!topic) {
        return;
    }

    if (device_cloud_build_topic(expected_topic, sizeof(expected_topic), "command") == BK_OK &&
        device_cloud_topic_equals(topic, topic_len, expected_topic)) {
        LOGI("command received topic=%.*s payload_len=%u\r\n", (int)topic_len, topic, (unsigned int)payload_len);
        if (s_command_cb) {
            s_command_cb(payload, payload_len);
        } else {
            (void)device_cloud_handle_runtime_command(payload, payload_len);
        }
        return;
    }

    if (s_provision &&
        device_cloud_build_provision_topic(expected_topic,
                                           sizeof(expected_topic),
                                           "bindingResult") == BK_OK &&
        device_cloud_topic_equals(topic, topic_len, expected_topic)) {
        device_cloud_handle_provision_binding_result(topic, topic_len, payload, payload_len);
    }
}

static bk_err_t device_cloud_connect_temp_mqtt(void)
{
    core_mqtt_client_config_t config;
    char topic[DEVICE_CLOUD_MQTT_TOPIC_SIZE];
    char payload[DEVICE_CLOUD_PROVISION_PAYLOAD_SIZE];
    int ret;

    if (!s_provision || !s_temp_mqtt ||
        !s_temp_mqtt->broker_url[0] ||
        !s_temp_mqtt->client_id[0] ||
        !s_temp_mqtt->username[0] ||
        !s_temp_mqtt->password[0]) {
        LOGE("temporary MQTT credential is incomplete\r\n");
        return BK_ERR_STATE;
    }

    core_mqtt_client_set_message_callback(device_cloud_mqtt_message_cb, NULL);

    core_mqtt_client_config_init(&config);
    config.host = s_temp_mqtt->broker_url;
    config.client_id = s_temp_mqtt->client_id;
    config.username = s_temp_mqtt->username;
    config.password = s_temp_mqtt->password;

    LOGI("start temporary MQTT connect broker=%s client_id=%s username=%s\r\n", config.host, config.client_id, config.username);
    ret = core_mqtt_client_connect_ex(&config);
    if (ret != 0) {
        LOGE("temporary MQTT connect failed: %d\r\n", ret);
        core_mqtt_client_set_message_callback(NULL, NULL);
        device_cloud_free_temp_mqtt_context();
        return BK_FAIL;
    }
    device_cloud_emit_event(DEVICE_CLOUD_EVENT_TEMP_MQTT_CONNECTED, BK_OK);

    if (device_cloud_build_provision_topic(topic, sizeof(topic), "bindingResult") != BK_OK) {
        goto error;
    }
    ret = core_mqtt_client_subscribe(topic);
    if (ret != 0) {
        LOGE("subscribe bindingResult failed: %d\r\n", ret);
        goto error;
    }
    ret = core_mqtt_client_wait_suback(3000);
    if (ret != 0) {
        LOGE("wait bindingResult SUBACK failed: %d\r\n", ret);
        goto error;
    }

    if (device_cloud_build_provision_topic(topic, sizeof(topic), "readyToBind") != BK_OK ||
        device_cloud_build_ready_payload(payload, sizeof(payload)) != BK_OK) {
        goto error;
    }
    ret = core_mqtt_client_publish(topic, payload, os_strlen(payload));
    if (ret != 0) {
        LOGE("publish readyToBind failed: %d\r\n", ret);
        goto error;
    }

    LOGI("readyToBind published topic=%s payload=%s\r\n", topic, payload);
    return BK_OK;

error:
    core_mqtt_client_set_message_callback(NULL, NULL);
    (void)core_mqtt_client_destroy();
    device_cloud_free_temp_mqtt_context();
    return BK_FAIL;
}

static bk_err_t device_cloud_subscribe_command(void)
{
    char topic[DEVICE_CLOUD_MQTT_TOPIC_SIZE];
    int ret;

    if (device_cloud_build_topic(topic, sizeof(topic), "command") != BK_OK) {
        LOGE("build command topic failed, skip subscribe\r\n");
        return BK_ERR_PARAM;
    }

    ret = core_mqtt_client_subscribe(topic);
    if (ret != 0) {
        LOGE("subscribe command failed: %d topic=%s\r\n", ret, topic);
        return BK_FAIL;
    }
    ret = core_mqtt_client_wait_suback(3000);
    if (ret != 0) {
        LOGE("wait command SUBACK failed: %d topic=%s\r\n", ret, topic);
        return BK_FAIL;
    }

    LOGI("subscribed command topic=%s\r\n", topic);
    return BK_OK;
}

static bk_err_t device_cloud_connect_mqtt(void)
{
    core_mqtt_client_config_t config;
    int ret;

    core_mqtt_client_set_message_callback(device_cloud_mqtt_message_cb, NULL);

    core_mqtt_client_config_init(&config);
    config.host = g_cloud_mqtt.mqtt_broker_url;
    config.client_id = g_cloud_mqtt.mqtt_client_id;
    config.username = g_cloud_mqtt.mqtt_username;
    config.password = g_cloud_mqtt.mqtt_password;

    LOGI("start MQTT connect broker=%s client_id=%s username=%s\r\n",
         config.host, config.client_id, config.username);
    ret = core_mqtt_client_connect_ex(&config);
    if (ret != 0) {
        LOGE("MQTT connect failed: %d\r\n", ret);
        g_cloud_mqtt.mqtt_connected = false;
        /* Keep the callback: the client task may keep reconnecting. */
        return BK_FAIL;
    }

    g_cloud_mqtt.mqtt_connected = true;
    LOGI("MQTT connected broker=%s client_id=%s\r\n", g_cloud_mqtt.mqtt_broker_url, g_cloud_mqtt.mqtt_client_id);

    if (device_cloud_subscribe_command() != BK_OK) {
        LOGW("MQTT connected but command subscribe failed\r\n");
    }

    device_cloud_emit_event(DEVICE_CLOUD_EVENT_MQTT_CONNECTED, BK_OK);
    return BK_OK;
}

/* --------------------------------------------------------------------------
 * Provision flow
 * -------------------------------------------------------------------------- */

static void device_cloud_ble_send_accept(const char *rpc_id)
{
    char response[DEVICE_CLOUD_BLE_ACCEPT_RSP_SIZE];
    int len;
    int ret;

    if (!rpc_id || rpc_id[0] == '\0') {
        rpc_id = "";
    }

    len = os_snprintf(response, sizeof(response), "{\"jsonrpc\":\"2.0\",\"id\":\"%s\",\"result\":{\"accepted\":true}}", rpc_id);
    if (len > 0 && (size_t)len < sizeof(response)) {
        ret = ble_boarding_notify((uint8_t *)response, (uint16_t)len);
        LOGI("BLE provisioning accepted sent ret=%d id=%s\r\n", ret, rpc_id);
        rtos_delay_milliseconds(DEVICE_CLOUD_BLE_DISCONNECT_DELAY_MS);
    } else {
        LOGW("BLE provisioning accepted response too long id=%s\r\n", rpc_id);
    }
}

static void device_cloud_disable_ble(void)
{
    doorbell_msg_t msg = {
        .event = DBEVT_BLE_DISABLE,
        .param = 0,
    };
    bk_err_t ret = doorbell_send_msg(&msg);

    if (ret != BK_OK) {
        LOGW("send BLE disable failed %d\r\n", ret);
    }
}

static bk_err_t device_cloud_connect_wifi(device_cloud_wifi_ready_cb_t ready_cb)
{
    device_cloud_disable_ble();
    return device_cloud_wifi_connect_with_ready_cb(ready_cb);
}

static bk_err_t device_cloud_ble_apply_provision_fields(cJSON *params)
{
    cJSON *version;
    const char *code;
    const char *url;
    const char *ssid;
    const char *password;
    bk_err_t ret;

    if (!params || !cJSON_IsObject(params)) {
        return BK_ERR_PARAM;
    }

    ssid = device_cloud_get_json_string(params, "s");
    password = device_cloud_get_json_string(params, "p");
    code = device_cloud_get_json_string(params, "id");
    url = device_cloud_get_json_string(params, "url");
    if (!ssid || !password || !code || !url || !url[0]) {
        LOGW("BLE provisioning payload missing s/p/id/url\r\n");
        return BK_ERR_PARAM;
    }

    ret = device_cloud_alloc_provision_context();
    if (ret != BK_OK) {
        return ret;
    }

    version = cJSON_GetObjectItem(params, "v");
    s_provision->provision_version = 0;
    if (version && cJSON_IsNumber(version)) {
        s_provision->provision_version = version->valueint;
    }

    if (device_cloud_save_string(s_device_cloud.wifi.wifi_ssid,
                                 sizeof(s_device_cloud.wifi.wifi_ssid),
                                 ssid) != BK_OK ||
        device_cloud_save_string(s_device_cloud.wifi.wifi_password,
                                 sizeof(s_device_cloud.wifi.wifi_password),
                                 password) != BK_OK ||
        device_cloud_save_string(s_provision->provision_code,
                                 sizeof(s_provision->provision_code),
                                 code) != BK_OK ||
        device_cloud_save_string(s_provision->provision_url,
                                 sizeof(s_provision->provision_url),
                                 url) != BK_OK) {
        return BK_FAIL;
    }

    LOGI("BLE provisioning config accepted v=%d code=%s url=%s\r\n",
         s_provision->provision_version,
         s_provision->provision_code,
         s_provision->provision_url);
    device_cloud_emit_event(DEVICE_CLOUD_EVENT_PROVISION_CONFIG_READY, BK_OK);
    return BK_OK;
}

static void device_cloud_ble_json_rx_cb(const uint8_t *data, uint16_t length, void *user_data)
{
    const char *jsonrpc;
    const char *method;
    const char *rpc_id;
    cJSON *params;
    cJSON *root = NULL;
    bk_err_t ret = BK_FAIL;

    (void)user_data;

    if (!s_device_cloud.initialized) {
        return;
    }
    if (!data || length == 0) {
        return;
    }
    if (!s_device_cloud.initialized) {
        return;
    }

    LOGI("BLE JSON-RPC received len=%u\r\n", (unsigned int)length);

    root = cJSON_ParseWithLength((const char *)data, length);
    if (!root || !cJSON_IsObject(root)) {
        LOGW("ignore non-object BLE provisioning payload\r\n");
        ret = BK_ERR_PARAM;
        goto out;
    }

    jsonrpc = device_cloud_get_json_string(root, "jsonrpc");
    method = device_cloud_get_json_string(root, "method");
    rpc_id = device_cloud_get_json_string(root, "id");
    params = cJSON_GetObjectItem(root, "params");

    if (!jsonrpc || os_strcmp(jsonrpc, "2.0") != 0 ||
        !method || os_strcmp(method, DEVICE_CLOUD_BLE_PROVISION_METHOD) != 0) {
        LOGW("unsupported BLE JSON-RPC method=%s\r\n", method ? method : "(null)");
        ret = BK_ERR_PARAM;
        goto out;
    }

    ret = device_cloud_ble_apply_provision_fields(params);
    if (ret != BK_OK) {
        goto out;
    }

    device_cloud_ble_send_accept(rpc_id);

    ret = device_cloud_connect_wifi(device_cloud_start_provision);

out:
    if (root) {
        cJSON_Delete(root);
    }
    if (ret != BK_OK) {
        LOGW("BLE JSON-RPC handling failed: %d\r\n", ret);
    }
}

static bk_err_t device_cloud_save_binding_result(cJSON *params)
{
    cJSON *p2p;
    const char *device_uid;
    const char *device_auth_token;
    const char *iot_server_url;
    const char *msg_server_url;
    const char *p2p_did;
    const char *p2p_api_license;
    const char *p2p_key;
    const char *p2p_init_string;

    if (!params) {
        return BK_ERR_PARAM;
    }

    device_uid = device_cloud_get_json_string(params, "device_uid");
    device_auth_token = device_cloud_get_json_string(params, "device_auth_token");
    iot_server_url = device_cloud_get_json_string(params, "iot_server_url");
    msg_server_url = device_cloud_get_json_string(params, "msg_server_url");
    p2p = device_cloud_get_json_object(params, "p2p");
    p2p_did = device_cloud_get_json_string(p2p, "did");
    p2p_api_license = device_cloud_get_json_string(p2p, "api_license");
    p2p_key = device_cloud_get_json_string(p2p, "key");
    p2p_init_string = device_cloud_get_json_string(p2p, "init_string");
    if (!device_uid || !device_uid[0] ||
        !device_auth_token || !device_auth_token[0] ||
        !iot_server_url || !iot_server_url[0] ||
        !msg_server_url || !msg_server_url[0] ||
        !p2p_did || !p2p_did[0] ||
        !p2p_api_license || !p2p_api_license[0] ||
        !p2p_key || !p2p_key[0] ||
        !p2p_init_string || !p2p_init_string[0]) {
        LOGE("bindingResult missing required field(s)\r\n");
        return BK_FAIL;
    }

    g_cloud_identity->device_id = device_cloud_get_json_int(params, "device_id", 0);
    if (device_cloud_save_string(g_cloud_identity->device_uid, sizeof(g_cloud_identity->device_uid), device_uid) != BK_OK ||
        device_cloud_save_string(g_cloud_identity->device_auth_token, sizeof(g_cloud_identity->device_auth_token), device_auth_token) != BK_OK ||
        device_cloud_save_string(g_cloud_identity->iot_server_url, sizeof(g_cloud_identity->iot_server_url), iot_server_url) != BK_OK ||
        device_cloud_save_string(g_cloud_identity->msg_server_url, sizeof(g_cloud_identity->msg_server_url), msg_server_url) != BK_OK ||
        device_cloud_save_string(g_cloud_identity->p2p_did, sizeof(g_cloud_identity->p2p_did), p2p_did) != BK_OK ||
        device_cloud_save_string(g_cloud_identity->p2p_api_license, sizeof(g_cloud_identity->p2p_api_license), p2p_api_license) != BK_OK ||
        device_cloud_save_string(g_cloud_identity->p2p_key, sizeof(g_cloud_identity->p2p_key), p2p_key) != BK_OK ||
        device_cloud_save_string(g_cloud_identity->p2p_init_string, sizeof(g_cloud_identity->p2p_init_string), p2p_init_string) != BK_OK) {
        return BK_FAIL;
    }

    /* Persist the CS2 credentials in their own encrypted entry so the listener
     * can be rebuilt after a reboot or a Wi-Fi switch. A failure here does not
     * fail the binding: dc_profile keeps a plaintext copy as a fallback. */
    if (device_cloud_cs2_save_identity() != BK_OK) {
        LOGW("CS2 credentials not saved, listener will be RAM-only\r\n");
    }

    /* Video pipeline is delivered once at registration and persisted permanently */
    {
        int video_3dnr = device_cloud_get_json_int(params, "3dnr", 0);

        if (video_3dnr != 0 && video_3dnr != 1) {
            LOGW("bindingResult invalid 3dnr=%d, fallback to 0\r\n", video_3dnr);
            video_3dnr = 0;
        }
        if (device_cloud_save_video_3dnr(video_3dnr) != BK_OK) {
            LOGE("save 3dnr=%d failed\r\n", video_3dnr);
        } else {
            LOGI("bindingResult video pipeline 3dnr=%d\r\n", video_3dnr);
        }
    }

    LOGI("bindingResult ready device_id=%d uid=%s iot=%s msg=%s p2p_did=%s\r\n",
         g_cloud_identity->device_id,
         g_cloud_identity->device_uid,
         g_cloud_identity->iot_server_url[0] ?
             g_cloud_identity->iot_server_url : "(empty)",
         g_cloud_identity->msg_server_url[0] ?
             g_cloud_identity->msg_server_url : "(empty)",
         g_cloud_identity->p2p_did);
    return BK_OK;
}

static bk_err_t device_cloud_complete_provisioning(void)
{
    bk_err_t ret;

    if (!s_provision) {
        return BK_ERR_STATE;
    }

    ret = device_cloud_fetch_mqtt_credentials();
    if (ret != BK_OK) {
        goto error;
    }

    core_mqtt_client_set_message_callback(NULL, NULL);
    if (core_mqtt_client_destroy() != 0) {
        LOGW("destroy temporary MQTT failed\r\n");
    }
    device_cloud_free_temp_mqtt_context();

    ret = device_cloud_connect_mqtt();
    if (ret != BK_OK) {
        LOGE("runtime MQTT connect after binding failed: %d\r\n", ret);
        goto error;
    }

    ret = device_cloud_publish_bound();
    if (ret != BK_OK) {
        LOGE("publish bound after runtime MQTT failed: %d\r\n", ret);
        goto error;
    }

    ret = device_cloud_save_profile_to_flash();
    if (ret != BK_OK) {
        LOGW("save profile after binding failed: %d\r\n", ret);
    }

    device_cloud_free_provision_context();
    device_cloud_emit_online();
    return BK_OK;

error:
    return ret;
}

/* --------------------------------------------------------------------------
 * Preview
 * -------------------------------------------------------------------------- */

static void device_cloud_clear_p2p_preview(void)
{
    os_memset(s_device_cloud.preview.p2p_preview_session_id, 0, sizeof(s_device_cloud.preview.p2p_preview_session_id));
}

static void device_cloud_clear_lan_preview(void)
{
    os_memset(s_device_cloud.preview.lan_preview_session_id, 0, sizeof(s_device_cloud.preview.lan_preview_session_id));
    os_memset(s_device_cloud.preview.lan_preview_transport, 0, sizeof(s_device_cloud.preview.lan_preview_transport));
}

#if defined(CONFIG_INTEGRATION_DOORBELL) && (CONFIG_INTEGRATION_DOORBELL)
static void device_cloud_doorbell_event_cb(dbevt_t event, bk_err_t result, void *user_data)
{
    bool matched = false;

    (void)user_data;

    if (!s_device_cloud.initialized) {
        return;
    }
    if (event == DBEVT_P2P_CS2_SERVICE_START_RESPONSE) {
        (void)device_cloud_publish_preview_ready(
            s_device_cloud.preview.p2p_preview_session_id,
            "p2p",
            result);
        device_cloud_clear_p2p_preview();
        return;
    }

    if (event == DBEVT_LAN_TCP_SERVICE_START_RESPONSE &&
        os_strcmp(s_device_cloud.preview.lan_preview_transport, "lan_tcp") == 0) {
        matched = true;
    } else if (event == DBEVT_LAN_UDP_SERVICE_START_RESPONSE &&
               os_strcmp(s_device_cloud.preview.lan_preview_transport, "lan_udp") == 0) {
        matched = true;
    }

    if (!matched) {
        return;
    }

    device_cloud_publish_preview_ready(s_device_cloud.preview.lan_preview_session_id, s_device_cloud.preview.lan_preview_transport, result);

    device_cloud_clear_lan_preview();
}

#endif

static bk_err_t device_cloud_start_p2p_service(void)
{
#if defined(CONFIG_INTEGRATION_DOORBELL) && (CONFIG_INTEGRATION_DOORBELL)
    if (!g_cloud_identity ||
        !g_cloud_identity->p2p_did[0] ||
        !g_cloud_identity->p2p_api_license[0] ||
        !g_cloud_identity->p2p_key[0] ||
        !g_cloud_identity->p2p_init_string[0]) {
        LOGE("p2p credentials missing, cannot start CS2\r\n");
        return BK_ERR_STATE;
    }

    return doorbell_start_p2p_cs2_service(g_cloud_identity->p2p_did,
                                          g_cloud_identity->p2p_api_license,
                                          g_cloud_identity->p2p_key,
                                          g_cloud_identity->p2p_init_string);
#else
    LOGW("CONFIG_INTEGRATION_DOORBELL is disabled, skip CS2 start\r\n");
    return BK_ERR_NOT_SUPPORT;
#endif
}

static bk_err_t device_cloud_start_preview(const char *preview_session_id, const char *transport)
{
#if defined(CONFIG_INTEGRATION_DOORBELL) && (CONFIG_INTEGRATION_DOORBELL)
    doorbell_msg_t msg = { 0 };
    bk_err_t ret;

    if (!preview_session_id || preview_session_id[0] == '\0' ||
        !transport || transport[0] == '\0') {
        return BK_ERR_PARAM;
    }

    if (os_strcmp(transport, "p2p") == 0) {
        if (device_cloud_save_string(
                s_device_cloud.preview.p2p_preview_session_id,
                sizeof(s_device_cloud.preview.p2p_preview_session_id),
                preview_session_id) != BK_OK) {
            return BK_ERR_PARAM;
        }
        /* The doorbell core records the CS2 transport once the listener is
         * actually up, so a boot cannot auto-start from a choice the device
         * never managed to serve. */
        ret = device_cloud_start_p2p_service();
        if (ret != BK_OK) {
            device_cloud_clear_p2p_preview();
        }
        return ret;
    }

    if (os_strcmp(transport, "lan_tcp") == 0) {
        msg.event = DBEVT_LAN_TCP_SERVICE_START_REQUEST;
    } else if (os_strcmp(transport, "lan_udp") == 0) {
        msg.event = DBEVT_LAN_UDP_SERVICE_START_REQUEST;
    } else {
        LOGE("unsupported preview transport=%s\r\n", transport);
        return BK_ERR_PARAM;
    }

    if (device_cloud_save_string(
            s_device_cloud.preview.lan_preview_session_id,
            sizeof(s_device_cloud.preview.lan_preview_session_id),
            preview_session_id) != BK_OK ||
        device_cloud_save_string(
            s_device_cloud.preview.lan_preview_transport,
            sizeof(s_device_cloud.preview.lan_preview_transport),
            transport) != BK_OK) {
        return BK_ERR_PARAM;
    }

    ret = doorbell_send_msg(&msg);
    if (ret != BK_OK) {
        device_cloud_clear_lan_preview();
        LOGE("send doorbell lan preview event failed: %d\r\n", ret);
        return ret;
    }

    LOGI("lan preview start requested session=%s transport=%s\r\n",
         preview_session_id, transport);
    return BK_OK;
#else
    (void)preview_session_id;
    (void)transport;
    LOGW("CONFIG_INTEGRATION_DOORBELL is disabled, skip lan preview\r\n");
    return BK_ERR_NOT_SUPPORT;
#endif
}

static bk_err_t device_cloud_handle_prepare_preview(cJSON *params)
{
    const char *device_uid;
    const char *preview_session_id;
    const char *transport;
    int expires_in;
    bk_err_t ret;

    if (!params) {
        return BK_ERR_PARAM;
    }

    device_uid = device_cloud_get_json_string(params, "device_uid");
    preview_session_id = device_cloud_get_json_string(params, "preview_session_id");
    transport = device_cloud_get_json_string(params, "transport");
    expires_in = device_cloud_get_json_int(params, "expires_in", 0);

    if (device_uid && g_cloud_identity->device_uid[0] &&
        os_strcmp(device_uid, g_cloud_identity->device_uid) != 0) {
        LOGE("preparePreview device_uid mismatch rx=%s local=%s\r\n", device_uid, g_cloud_identity->device_uid);
        return BK_ERR_PARAM;
    }
    if (!transport || !preview_session_id) {
        LOGE("preparePreview missing preview_session_id/transport\r\n");
        return BK_ERR_PARAM;
    }

    LOGI("preparePreview session=%s transport=%s expires_in=%d\r\n",
         preview_session_id ? preview_session_id : "(empty)",
         transport,
         expires_in);
    ret = device_cloud_start_preview(preview_session_id, transport);
    if (ret != BK_OK) {
        device_cloud_publish_preview_ready(preview_session_id, transport, ret);
    }
    return ret;
}

static bk_err_t device_cloud_handle_runtime_command(const void *payload, size_t payload_len)
{
    cJSON *root;
    cJSON *params;
    const char *method;
    bk_err_t ret = BK_FAIL;

    if (!payload || payload_len == 0) {
        return BK_ERR_PARAM;
    }

    LOGI("command payload_len=%u payload=%.*s\r\n",
         (unsigned int)payload_len,
         (int)payload_len,
         (const char *)payload);

    root = cJSON_ParseWithLength((const char *)payload, payload_len);
    if (!root) {
        LOGE("parse command payload failed\r\n");
        return BK_FAIL;
    }

    method = device_cloud_get_json_string(root, "method");
    params = device_cloud_get_json_object(root, "params");
    if (!method) {
        LOGE("command payload missing method\r\n");
        ret = BK_ERR_PARAM;
        goto out_root;
    }

    if (os_strcmp(method, DEVICE_CLOUD_MEDIA_PREPARE_PREVIEW_METHOD) == 0) {
        ret = device_cloud_handle_prepare_preview(params);
    } else {
        LOGW("unsupported command method=%s\r\n", method);
        ret = BK_ERR_NOT_SUPPORT;
    }

out_root:
    cJSON_Delete(root);
    return ret;
}

/* --------------------------------------------------------------------------
 * Media upload
 * -------------------------------------------------------------------------- */

static bk_err_t device_cloud_handle_upload_url_response(const char *response, const void *jpeg_data, uint32_t jpeg_size)
{
    cJSON *root;
    cJSON *data;
    const char *object_key = NULL;
    const char *upload_url = NULL;
    bk_err_t ret = BK_FAIL;

    root = cJSON_Parse(response);
    if (!root) {
        LOGE("parse upload-url response failed\r\n");
        return BK_FAIL;
    }

    object_key = device_cloud_get_json_string(root, "object_key");
    upload_url = device_cloud_get_json_string(root, "upload_url");
    if (!object_key || !upload_url) {
        data = device_cloud_get_data_object(root);
        object_key = device_cloud_get_json_string(data, "object_key");
        upload_url = device_cloud_get_json_string(data, "upload_url");
    }

    if (!object_key || !upload_url) {
        LOGE("upload-url response missing object_key or upload_url\r\n");
        goto out;
    }

    LOGI("upload-url ready object_key=%s upload_url=%s jpeg_size=%u\r\n", object_key, upload_url, (unsigned int)jpeg_size);

    ret = device_cloud_http_put(upload_url, jpeg_data, jpeg_size);
    if (ret != BK_OK) {
        LOGE("upload jpeg failed: %d\r\n", ret);
        goto out;
    }

    ret = device_cloud_publish_motion_event(object_key);

out:
    cJSON_Delete(root);
    return ret;
}

/* --------------------------------------------------------------------------
 * Lifecycle and public APIs
 * -------------------------------------------------------------------------- */

bk_err_t device_cloud_init(void)
{
    bk_err_t ret;

    if (s_device_cloud.initialized) {
        return BK_OK;
    }

#if CONFIG_EASY_FLASH
    /* TEMP DEBUG: dump the whole ENV table at boot before anything rewrites it,
     * so stale/legacy keys (old dc_* singles, Wi-Fi backup, ...) are visible. */
    (void)easyflash_init();
    ef_print_env();
#endif

    os_memset(&s_device_cloud, 0, sizeof(s_device_cloud));
    os_memset(&g_cloud_mqtt, 0, sizeof(g_cloud_mqtt));

    ret = device_cloud_store_init();
    if (ret != BK_OK) {
        LOGE("create store mutex failed: %d\r\n", ret);
        return ret;
    }
    ret = device_cloud_cs2_init();
    if (ret != BK_OK) {
        LOGE("create CS2 mutex failed: %d\r\n", ret);
        device_cloud_store_deinit();
        return ret;
    }

    ret = device_cloud_alloc_identity_context();
    if (ret != BK_OK) {
        LOGE("create identity context failed: %d\r\n", ret);
        device_cloud_cs2_deinit();
        device_cloud_store_deinit();
        return ret;
    }

    ret = device_cloud_register_wifi_events();
    if (ret != BK_OK) {
        LOGE("register WiFi events failed: %d\r\n", ret);
        device_cloud_free_identity_context();
        device_cloud_cs2_deinit();
        device_cloud_store_deinit();
        return ret;
    }
#if defined(CONFIG_INTEGRATION_DOORBELL) && (CONFIG_INTEGRATION_DOORBELL)
    (void)doorbell_register_event_cb(device_cloud_doorbell_event_cb, NULL);
#endif
    (void)doorbell_register_json_rx_cb(device_cloud_ble_json_rx_cb, NULL);
    (void)core_mqtt_client_set_link_callback(device_cloud_link_changed);
    s_device_cloud.initialized = true;
    LOGI("init\r\n");
    return BK_OK;
}

bk_err_t device_cloud_deinit(void)
{
    device_cloud_event_cb_t cb = s_device_cloud.event_cb;
    void *user_data = s_device_cloud.event_user_data;

    if (!s_device_cloud.initialized) {
        device_cloud_free_provision_context();
        device_cloud_free_identity_context();
        device_cloud_cs2_deinit();
        device_cloud_store_deinit();
        return BK_OK;
    }

    /* Stop the event paths from scheduling new work before we drain the
     * in-flight CS2 worker. */
    s_device_cloud.initialized = false;

#if defined(CONFIG_INTEGRATION_DOORBELL) && (CONFIG_INTEGRATION_DOORBELL)
    (void)doorbell_register_event_cb(NULL, NULL);
#endif
    (void)doorbell_register_json_rx_cb(NULL, NULL);
    /* Stop new GOT_IP events first, then drain the worker that may already be
     * running; otherwise a late event could spawn a worker after the wait and
     * touch the locks we are about to destroy. */
    device_cloud_unregister_wifi_events();
    device_cloud_wait_cs2_idle();
    core_mqtt_client_set_message_callback(NULL, NULL);
    (void)core_mqtt_client_destroy();
    g_cloud_mqtt.mqtt_connected = false;
    device_cloud_free_provision_context();
    device_cloud_free_identity_context();
    os_memset(&g_cloud_mqtt, 0, sizeof(g_cloud_mqtt));
    os_memset(&s_device_cloud, 0, sizeof(s_device_cloud));
    s_device_cloud.event_cb = cb;
    s_device_cloud.event_user_data = user_data;
    device_cloud_cs2_deinit();
    device_cloud_store_deinit();
    return BK_OK;
}

bool device_cloud_is_online(void)
{
    return s_device_cloud.initialized && g_cloud_mqtt.mqtt_connected;
}

bool device_cloud_is_provisioning(void)
{
    return s_provision != NULL;
}

static void device_cloud_mqtt_auth_refresh_task(void *arg)
{
    int attempt;

    (void)arg;

    for (attempt = 0; attempt < 3; attempt++) {
        if (!s_device_cloud.initialized || !g_cloud_identity)
            break;
        if (device_cloud_fetch_mqtt_credentials() == BK_OK) {
            LOGI("MQTT credential refreshed after auth failure\r\n");
            if (core_mqtt_client_set_credentials(g_cloud_mqtt.mqtt_username,
                                                 g_cloud_mqtt.mqtt_password) != 0) {
                LOGW("apply refreshed MQTT credential failed\r\n");
            } else if (device_cloud_save_mqtt_credentials_to_flash() != BK_OK) {
                LOGW("save refreshed MQTT credential failed\r\n");
            }
            break;
        }
        LOGW("refresh MQTT credential failed, attempt=%d\r\n", attempt + 1);
        if (attempt < 2)
            rtos_delay_milliseconds(30000);
    }

    __atomic_store_n(&s_mqtt_auth_refresh_running, false, __ATOMIC_RELEASE);
    rtos_delete_thread(NULL);
}

static void device_cloud_schedule_mqtt_auth_refresh(void)
{
    beken_thread_t thread = NULL;
    bk_err_t ret;

    if (__atomic_test_and_set(&s_mqtt_auth_refresh_running, __ATOMIC_ACQUIRE))
        return;

    ret = rtos_create_thread(&thread, BEKEN_DEFAULT_WORKER_PRIORITY,
                             "dc_mqtt_auth",
                             (beken_thread_function_t)device_cloud_mqtt_auth_refresh_task,
                             DEVICE_CLOUD_MQTT_AUTH_STACK, NULL);
    if (ret != BK_OK) {
        LOGE("create MQTT auth refresh task failed: %d\r\n", ret);
        __atomic_store_n(&s_mqtt_auth_refresh_running, false, __ATOMIC_RELEASE);
    }
}

static void device_cloud_link_changed(bool connected,
                                      const core_mqtt_client_result_t *result)
{
    /* Provisioning borrows the same MQTT client for the temporary broker. That
     * session must not flip the main-connection state, otherwise bindingResult
     * is routed to the command topic branch and dropped (device_uid is still
     * empty) and the command core gets a bogus online notification. */
    if (s_temp_mqtt != NULL) {
        return;
    }
    if (connected) {
        /* Re-register on every online transition. */
        core_mqtt_client_set_message_callback(device_cloud_mqtt_message_cb, NULL);
    }
    g_cloud_mqtt.mqtt_connected = connected;

    if (!connected && result &&
        result->stage == CORE_MQTT_CLIENT_STAGE_CONNACK &&
        (result->connack_reason == 0x86 || result->connack_reason == 0x87) &&
        !s_connect_online_active) {
        LOGW("MQTT auth failed reason=0x%02x, refresh credential\r\n",
             result->connack_reason);
        device_cloud_schedule_mqtt_auth_refresh();
    }

    if (s_link_cb) {
        s_link_cb(connected);
    }
}

bk_err_t device_cloud_register_command_cb(device_cloud_command_cb_t cb)
{
    s_command_cb = cb;
    return BK_OK;
}

bk_err_t device_cloud_register_link_cb(device_cloud_link_cb_t cb)
{
    s_link_cb = cb;
    return BK_OK;
}

bk_err_t device_cloud_publish_message(const char *suffix, const void *payload,
                                      size_t payload_len)
{
    char topic[DEVICE_CLOUD_MQTT_TOPIC_SIZE];

    if (!suffix || !payload || payload_len == 0 ||
        !g_cloud_mqtt.mqtt_connected) {
        return BK_ERR_STATE;
    }
    if (device_cloud_build_topic(topic, sizeof(topic), suffix) != BK_OK) {
        return BK_ERR_PARAM;
    }
    return core_mqtt_client_publish(topic, payload, payload_len) == 0 ?
           BK_OK : BK_FAIL;
}

bk_err_t device_cloud_prepare_lan_preview(const char *session_id,
                                          const char *transport)
{
    cJSON *params;
    bk_err_t ret;

    if (!session_id || !transport) {
        return BK_ERR_PARAM;
    }
    params = cJSON_CreateObject();
    if (!params) {
        return BK_FAIL;
    }
    cJSON_AddStringToObject(params, "preview_session_id", session_id);
    cJSON_AddStringToObject(params, "transport", transport);
    ret = device_cloud_handle_prepare_preview(params);
    cJSON_Delete(params);
    return ret;
}

bk_err_t device_cloud_wait_publish_drained(uint32_t timeout_ms)
{
    return core_mqtt_client_wait_publish_drained(timeout_ms) == 0 ?
           BK_OK : BK_ERR_TIMEOUT;
}

bk_err_t device_cloud_register_event_cb(device_cloud_event_cb_t cb,
                                        void *user_data)
{
    s_device_cloud.event_cb = cb;
    s_device_cloud.event_user_data = user_data;
    return BK_OK;
}

bk_err_t device_cloud_start_provisioning_flow(
    const device_cloud_provision_config_t *config)
{
    bk_err_t ret;

    if (!s_device_cloud.initialized) {
        return BK_ERR_STATE;
    }

    ret = device_cloud_set_provision_config(config);
    if (ret != BK_OK) {
        device_cloud_emit_event(DEVICE_CLOUD_EVENT_ERROR, ret);
        return ret;
    }

    return device_cloud_connect_wifi(device_cloud_start_provision);
}

bk_err_t device_cloud_start_from_saved_profile(void)
{
    device_cloud_profile_config_t *profile;
    bk_err_t ret;

    if (!s_device_cloud.initialized) {
        return BK_ERR_STATE;
    }

    profile = (device_cloud_profile_config_t *)bk_frame_buffer_malloc(MEM_SLAB_HEAP_UNCODED, sizeof(*profile));
    if (profile == NULL) {
        return BK_ERR_NO_MEM;
    }

    ret = device_cloud_load_profile_from_flash(profile);
    if (ret != BK_OK) {
        goto out;
    }

    ret = device_cloud_apply_profile(profile);
    if (ret != BK_OK) {
        goto out;
    }

    ret = device_cloud_connect_wifi(device_cloud_connect_online);

out:
    os_memset(profile, 0, sizeof(*profile));
    bk_frame_buffer_free(profile);
    return ret;
}

bk_err_t device_cloud_set_provision_config(const device_cloud_provision_config_t *config)
{
    bk_err_t ret;

    if (!config || !config->provision_url[0]) {
        return BK_ERR_PARAM;
    }

    ret = device_cloud_alloc_provision_context();
    if (ret != BK_OK) {
        return ret;
    }

    s_provision->provision_version = config->provision_version;
    if (device_cloud_save_string(s_provision->provision_code,
                                 sizeof(s_provision->provision_code),
                                 config->provision_code) != BK_OK ||
        device_cloud_save_string(s_provision->provision_url,
                                 sizeof(s_provision->provision_url),
                                 config->provision_url) != BK_OK) {
        return BK_FAIL;
    }
    if (device_cloud_wifi_set_config(&config->wifi) != BK_OK) {
        return BK_FAIL;
    }

    LOGI("provision cloud config saved v=%d code=%s ssid=%s url=%s\r\n",
         s_provision->provision_version,
         s_provision->provision_code,
         s_device_cloud.wifi.wifi_ssid,
         s_provision->provision_url);
    device_cloud_emit_event(DEVICE_CLOUD_EVENT_PROVISION_CONFIG_READY, BK_OK);
    return BK_OK;
}

static bk_err_t device_cloud_start_provision(void)
{
    bk_err_t ret;

    ret = device_cloud_fetch_provision_exchange();
    if (ret == BK_OK) {
        ret = device_cloud_connect_temp_mqtt();
    }
    if (ret != BK_OK) {
        device_cloud_emit_event(DEVICE_CLOUD_EVENT_ERROR, ret);
    }
    return ret;
}

bk_err_t device_cloud_handle_binding_result(void)
{
    cJSON *root;
    bk_err_t ret = BK_FAIL;

    if (!s_provision ||
        !s_provision->binding_payload ||
        s_provision->binding_payload_len == 0) {
        return BK_ERR_STATE;
    }

    LOGI("handle bindingResult payload_len=%u\r\n",
         (unsigned int)s_provision->binding_payload_len);
    root = cJSON_Parse(s_provision->binding_payload);
    if (!root) {
        LOGE("parse bindingResult payload failed\r\n");
        goto out_no_root;
    }

    ret = device_cloud_save_binding_result(root);
    if (ret != BK_OK) {
        goto out;
    }

    ret = device_cloud_complete_provisioning();

out:
    cJSON_Delete(root);
out_no_root:
    if (ret != BK_OK) {
        device_cloud_emit_event(DEVICE_CLOUD_EVENT_ERROR, ret);
    }
    return ret;
}

bk_err_t device_cloud_connect_online(void)
{
    bk_err_t ret;
    core_mqtt_client_result_t result;

    /* The client owns reconnect; only start it once. */
    if (core_mqtt_client_is_started()) {
        /* Sync from the real session: a short WiFi drop may keep it alive. */
        g_cloud_mqtt.mqtt_connected = core_mqtt_client_is_connected();
        LOGI("MQTT already started, online=%d\r\n", g_cloud_mqtt.mqtt_connected);
        return BK_OK;
    }

    s_connect_online_active = 1;

    ret = device_cloud_connect_mqtt();
    if (ret == BK_OK) {
        s_connect_online_active = 0;
        device_cloud_emit_online();
        return BK_OK;
    }

    core_mqtt_client_get_last_result(&result);
    if (result.stage == CORE_MQTT_CLIENT_STAGE_NONE) {
        LOGW("MQTT credential missing or client start failed, refresh credentials\r\n");
    } else if (result.stage != CORE_MQTT_CLIENT_STAGE_CONNACK ||
               (result.connack_reason != 0x86 && result.connack_reason != 0x87)) {
        LOGE("cloud connect failed stage=%d status=%d, skip credential refresh\r\n",
             (int)result.stage, result.mqtt_status);
        s_connect_online_active = 0;
        device_cloud_emit_event(DEVICE_CLOUD_EVENT_ERROR, ret);
        return ret;
    } else {
        LOGW("saved MQTT connect failed: auth reason=0x%02x, refresh credentials\r\n",
             result.connack_reason);
    }
    core_mqtt_client_set_message_callback(NULL, NULL);
    (void)core_mqtt_client_destroy();

    ret = device_cloud_fetch_mqtt_credentials();
    if (ret != BK_OK) {
        LOGE("cloud connect prepare failed: %d\r\n", ret);
        s_connect_online_active = 0;
        device_cloud_emit_event(DEVICE_CLOUD_EVENT_ERROR, ret);
        return ret;
    }

    ret = device_cloud_connect_mqtt();
    if (ret != BK_OK) {
        s_connect_online_active = 0;
        device_cloud_emit_event(DEVICE_CLOUD_EVENT_ERROR, ret);
        return ret;
    }

    /* Only the credential entry is rewritten here: the 8 KB env area keeps one
     * sector for GC, so a full profile rewrite after every refresh no longer fits */
    ret = device_cloud_save_mqtt_credentials_to_flash();
    if (ret != BK_OK) {
        LOGW("save refreshed mqtt credential failed: %d\r\n", ret);
    }

    s_connect_online_active = 0;
    device_cloud_emit_online();
    return BK_OK;
}

bk_err_t device_cloud_disconnect(void)
{
    core_mqtt_client_set_message_callback(NULL, NULL);
    (void)core_mqtt_client_destroy();
    g_cloud_mqtt.mqtt_connected = false;
    device_cloud_free_provision_context();
    device_cloud_emit_event(DEVICE_CLOUD_EVENT_DISCONNECTED, BK_OK);
    return BK_OK;
}

bk_err_t device_cloud_request_upload_url(const char *ext,
                                         device_cloud_upload_url_cb_t cb,
                                         void *user_data)
{
    char url[DEVICE_CLOUD_HTTP_URL_SIZE];
    char body[DEVICE_CLOUD_UPLOAD_BODY_SIZE];
    char *response = NULL;
    size_t response_len = 0;
    cJSON *root = NULL;
    cJSON *data;
    const char *object_key;
    const char *upload_url;
    const char *file_ext = (ext && ext[0]) ? ext : "jpg";
    int len;
    bk_err_t ret = BK_FAIL;

    ret = device_cloud_fetch_msg_token();
    if (ret != BK_OK) {
        LOGE("fetch msg token before requesting upload URL failed: %d\r\n", ret);
        goto out;
    }

    ret = device_cloud_build_url(url, sizeof(url), g_cloud_identity->msg_server_url, DEVICE_CLOUD_MSG_UPLOAD_URL_PATH);
    if (ret != BK_OK) {
        LOGE("build upload-url failed: %d\r\n", ret);
        goto out;
    }

    len = os_snprintf(body, sizeof(body), "{\"device_id\":\"%s\",\"ext\":\"%s\"}", g_cloud_identity->device_uid, file_ext);
    if (len < 0 || (size_t)len >= sizeof(body)) {
        LOGE("build upload-url body failed\r\n");
        ret = BK_ERR_PARAM;
        goto out;
    }

    ret = device_cloud_http_post(url, body, g_cloud_identity->msg_token, &response, &response_len);
    if (ret != BK_OK || !response) {
        goto out;
    }

    root = cJSON_Parse(response);
    if (!root) {
        ret = BK_FAIL;
        goto out;
    }

    object_key = device_cloud_get_json_string(root, "object_key");
    upload_url = device_cloud_get_json_string(root, "upload_url");
    if (!object_key || !upload_url) {
        data = device_cloud_get_data_object(root);
        object_key = device_cloud_get_json_string(data, "object_key");
        upload_url = device_cloud_get_json_string(data, "upload_url");
    }
    if (!object_key || !upload_url) {
        ret = BK_FAIL;
        goto out;
    }

out:
    if (cb) {
        cb(ret, (ret == BK_OK && root) ? object_key : NULL, (ret == BK_OK && root) ? upload_url : NULL, user_data);
    }
    if (root) {
        cJSON_Delete(root);
    }
    if (response) {
        web_free(response);
    }
    return ret;
}

bk_err_t device_cloud_upload_image(const void *image_data, uint32_t image_len, const char *ext, device_cloud_upload_done_cb_t cb, void *user_data)
{
    char url[DEVICE_CLOUD_HTTP_URL_SIZE];
    char body[DEVICE_CLOUD_UPLOAD_BODY_SIZE];
    char *response = NULL;
    size_t response_len = 0;
    const char *file_ext = (ext && ext[0]) ? ext : "jpg";
    int len;
    bk_err_t ret = BK_FAIL;

    if (!image_data || image_len == 0) {
        ret = BK_ERR_PARAM;
        goto out;
    }

    ret = device_cloud_fetch_msg_token();
    if (ret != BK_OK) {
        LOGE("fetch msg token before image upload failed: %d\r\n", ret);
        goto out;
    }

    ret = device_cloud_build_url(url, sizeof(url), g_cloud_identity->msg_server_url, DEVICE_CLOUD_MSG_UPLOAD_URL_PATH);
    if (ret != BK_OK) {
        LOGE("build upload-url failed: %d\r\n", ret);
        goto out;
    }

    len = os_snprintf(body, sizeof(body), "{\"device_id\":\"%s\",\"ext\":\"%s\"}", g_cloud_identity->device_uid, file_ext);
    if (len < 0 || (size_t)len >= sizeof(body)) {
        LOGE("build upload-url body failed\r\n");
        ret = BK_ERR_PARAM;
        goto out;
    }

    ret = device_cloud_http_post(url, body, g_cloud_identity->msg_token, &response, &response_len);
    if (ret == BK_OK && response) {
        ret = device_cloud_handle_upload_url_response(response, image_data, image_len);
    }

out:
    if (response) {
        web_free(response);
    }
    if (cb) {
        cb(ret, user_data);
    }
    return ret;
}
