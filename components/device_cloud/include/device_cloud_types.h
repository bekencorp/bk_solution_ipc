#pragma once

#include <stdint.h>
#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DEVICE_CLOUD_PROVISION_CODE_SIZE      32
#define DEVICE_CLOUD_URL_SIZE                 256
#define DEVICE_CLOUD_TOKEN_SIZE               1024
#define DEVICE_CLOUD_NAME_SIZE                128
#define DEVICE_CLOUD_DEVICE_UID_SIZE          64
#define DEVICE_CLOUD_MQTT_TOPIC_SIZE          128
#define DEVICE_CLOUD_WIFI_SSID_SIZE           64
#define DEVICE_CLOUD_WIFI_PASSWORD_SIZE       64

typedef enum {
    DEVICE_CLOUD_EVENT_PROVISION_CONFIG_READY = 0,
    DEVICE_CLOUD_EVENT_WIFI_READY,
    DEVICE_CLOUD_EVENT_WIFI_LOST,
    DEVICE_CLOUD_EVENT_WIFI_CONNECT_FAILED,
    DEVICE_CLOUD_EVENT_TEMP_MQTT_CONNECTED,
    DEVICE_CLOUD_EVENT_BINDING_RESULT,
    DEVICE_CLOUD_EVENT_MQTT_CONNECTED,
    DEVICE_CLOUD_EVENT_ONLINE,
    DEVICE_CLOUD_EVENT_DISCONNECTED,
    DEVICE_CLOUD_EVENT_ERROR,
} device_cloud_event_t;

typedef struct {
    bk_err_t result;
    const void *data;
    uint32_t data_len;
} device_cloud_event_data_t;

typedef struct {
    char ssid[DEVICE_CLOUD_WIFI_SSID_SIZE];
    char password[DEVICE_CLOUD_WIFI_PASSWORD_SIZE];
} device_cloud_wifi_config_t;

typedef struct {
    int provision_version;
    char provision_code[DEVICE_CLOUD_PROVISION_CODE_SIZE];
    char provision_url[DEVICE_CLOUD_URL_SIZE];
    device_cloud_wifi_config_t wifi;
} device_cloud_provision_config_t;

typedef void (*device_cloud_event_cb_t)(device_cloud_event_t event,
                                        const device_cloud_event_data_t *data,
                                        void *user_data);

typedef void (*device_cloud_upload_url_cb_t)(bk_err_t result,
                                             const char *object_key,
                                             const char *upload_url,
                                             void *user_data);

typedef void (*device_cloud_upload_done_cb_t)(bk_err_t result,
                                              void *user_data);

/* Return the read-only JSON fragment to append to lanPreviewReady. It must start
 * with ',', for example ,"bitmap":["0x0100305F"],"options":[{...}].
 * NULL means no capability fields are sent this time. The callback must not
 * block and must not modify the returned buffer. */
typedef const char *(*device_cloud_capabilities_cb_t)(void);

#ifdef __cplusplus
}
#endif
