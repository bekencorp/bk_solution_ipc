#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <common/bk_err.h>
#include "device_cloud.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DEVICE_CLOUD_IOT_MQTT_CREDENTIALS_PATH "/device/board_mqtt_credentials/"
#define DEVICE_CLOUD_IOT_MSG_TOKEN_PATH       "/device/board_msg_token/"
#define DEVICE_CLOUD_MSG_UPLOAD_URL_PATH      "/media/upload-url"
#define DEVICE_CLOUD_HTTP_HEADER_SIZE         1024
#define DEVICE_CLOUD_HTTP_URL_SIZE            256
#define DEVICE_CLOUD_UPLOAD_BODY_SIZE         128
#define DEVICE_CLOUD_MQTT_PAYLOAD_SIZE        384
/* lanPreviewReady has its own larger buffer; the other MQTT events keep
 * DEVICE_CLOUD_MQTT_PAYLOAD_SIZE */
#define DEVICE_CLOUD_MEDIA_READY_PAYLOAD_SIZE 1024
#define DEVICE_CLOUD_PROVISION_PAYLOAD_SIZE   512
#define DEVICE_CLOUD_PRODUCT_ID               "ipc"
#define DEVICE_CLOUD_MOTION_METHOD            "ipc.alarm.motionDetected"
#define DEVICE_CLOUD_SOUND_METHOD             "ipc.alarm.soundDetected"
#define DEVICE_CLOUD_PROVISION_READY_METHOD   "ipc.provision.readyToBind"
#define DEVICE_CLOUD_PROVISION_BOUND_METHOD   "ipc.provision.bound"
#define DEVICE_CLOUD_MEDIA_PREPARE_PREVIEW_METHOD "ipc.media.prepareLanPreview"
#define DEVICE_CLOUD_MEDIA_PREVIEW_READY_METHOD   "ipc.media.lanPreviewReady"
#define DEVICE_CLOUD_PROVISION_DEVICE_UUID    "ipc-device-uuid"
#define DEVICE_CLOUD_PROVISION_MODEL_ID       "1001"
#define DEVICE_CLOUD_PROVISION_FW_VERSION     "1.0.0"
#define DEVICE_CLOUD_PROVISION_FROM_BOARD     "..."
#define DEVICE_CLOUD_PROFILE_DEVICE_ID_SIZE   16
#define DEVICE_CLOUD_PROFILE_DEVICE_UID_SIZE  32
#define DEVICE_CLOUD_PROFILE_URL_SIZE         96
#define DEVICE_CLOUD_PROFILE_NAME_SIZE        64
#define DEVICE_CLOUD_PROFILE_TOKEN_SIZE       512
#define DEVICE_CLOUD_P2P_DID_SIZE             64
#define DEVICE_CLOUD_P2P_API_LICENSE_SIZE     32
#define DEVICE_CLOUD_P2P_KEY_SIZE             32
#define DEVICE_CLOUD_P2P_INIT_STRING_SIZE     256
#define DEVICE_CLOUD_LAN_PREVIEW_SESSION_SIZE 64
#define DEVICE_CLOUD_LAN_PREVIEW_TRANSPORT_SIZE 16
#define DEVICE_CLOUD_LAN_BROADCAST_PORT       52110

typedef bk_err_t (*device_cloud_wifi_ready_cb_t)(void);

typedef struct {
    int provision_version;
    char provision_code[DEVICE_CLOUD_PROVISION_CODE_SIZE];
    char provision_url[DEVICE_CLOUD_HTTP_URL_SIZE];
    bool binding_result_received;
    char *binding_payload;
    uint32_t binding_payload_len;
} device_cloud_provision_ctx_t;

typedef struct {
    char broker_url[DEVICE_CLOUD_URL_SIZE];
    char client_id[DEVICE_CLOUD_NAME_SIZE];
    char username[DEVICE_CLOUD_NAME_SIZE];
    char password[DEVICE_CLOUD_TOKEN_SIZE];
} device_cloud_temp_mqtt_ctx_t;

typedef struct {
    bool connecting;
    bool connected;
    device_cloud_wifi_ready_cb_t ready_cb;
    char wifi_ssid[DEVICE_CLOUD_WIFI_SSID_SIZE];
    char wifi_password[DEVICE_CLOUD_WIFI_PASSWORD_SIZE];
} device_cloud_wifi_ctx_t;

typedef struct {
    int device_id;
    char device_uid[DEVICE_CLOUD_DEVICE_UID_SIZE];
    char device_auth_token[DEVICE_CLOUD_TOKEN_SIZE];
    char iot_server_url[DEVICE_CLOUD_URL_SIZE];
    char msg_server_url[DEVICE_CLOUD_HTTP_URL_SIZE];
    char msg_token[DEVICE_CLOUD_TOKEN_SIZE];
    char p2p_did[DEVICE_CLOUD_P2P_DID_SIZE];
    char p2p_api_license[DEVICE_CLOUD_P2P_API_LICENSE_SIZE];
    char p2p_key[DEVICE_CLOUD_P2P_KEY_SIZE];
    char p2p_init_string[DEVICE_CLOUD_P2P_INIT_STRING_SIZE];
} device_cloud_identity_ctx_t;

typedef struct {
    bool mqtt_connected;
    char mqtt_broker_url[DEVICE_CLOUD_HTTP_URL_SIZE];
    char mqtt_client_id[DEVICE_CLOUD_NAME_SIZE];
    char mqtt_username[DEVICE_CLOUD_NAME_SIZE];
    char mqtt_password[DEVICE_CLOUD_TOKEN_SIZE];
    int mqtt_expires_in;
} device_cloud_mqtt_ctx_t;

typedef struct {
    char lan_preview_session_id[DEVICE_CLOUD_LAN_PREVIEW_SESSION_SIZE];
    char lan_preview_transport[DEVICE_CLOUD_LAN_PREVIEW_TRANSPORT_SIZE];
    char p2p_preview_session_id[DEVICE_CLOUD_LAN_PREVIEW_SESSION_SIZE];
} device_cloud_preview_ctx_t;

typedef struct {
    bool initialized;
    bool wifi_events_registered;
    device_cloud_event_cb_t event_cb;
    void *event_user_data;
    device_cloud_wifi_ctx_t wifi;
    device_cloud_preview_ctx_t preview;
} device_cloud_ctx_t;

/* On-flash layout version of dc_profile / dc_mqtt_cred. Bump this whenever the
 * blob layout changes: a device holding another version treats its saved
 * profile as invalid, wipes the project env entries and re-provisions */
#define DEVICE_CLOUD_PROFILE_VERSION   1u

/* CS2 credentials as delivered by the binding result. They are persisted in a
 * dedicated AES-256-GCM entry keyed from the chip UID, so a raw flash dump does
 * not reveal the DID/API license/key/init string, and the device can rebuild its
 * PPCS listener after a reboot or a Wi-Fi switch. */
typedef struct {
    char p2p_did[DEVICE_CLOUD_P2P_DID_SIZE];
    char p2p_api_license[DEVICE_CLOUD_P2P_API_LICENSE_SIZE];
    char p2p_key[DEVICE_CLOUD_P2P_KEY_SIZE];
    char p2p_init_string[DEVICE_CLOUD_P2P_INIT_STRING_SIZE];
} device_cloud_cs2_credentials_t;

typedef struct {
    bool registered;
    int device_id;
    device_cloud_wifi_config_t wifi;
    char device_uid[DEVICE_CLOUD_PROFILE_DEVICE_UID_SIZE];
    char device_auth_token[DEVICE_CLOUD_PROFILE_TOKEN_SIZE];
    char iot_server_url[DEVICE_CLOUD_PROFILE_URL_SIZE];
    char msg_server_url[DEVICE_CLOUD_PROFILE_URL_SIZE];
    char mqtt_broker_url[DEVICE_CLOUD_PROFILE_URL_SIZE];
    char mqtt_client_id[DEVICE_CLOUD_PROFILE_NAME_SIZE];
    char mqtt_username[DEVICE_CLOUD_PROFILE_NAME_SIZE];
    char mqtt_password[DEVICE_CLOUD_PROFILE_TOKEN_SIZE];
    char p2p_did[DEVICE_CLOUD_P2P_DID_SIZE];
    char p2p_api_license[DEVICE_CLOUD_P2P_API_LICENSE_SIZE];
    char p2p_key[DEVICE_CLOUD_P2P_KEY_SIZE];
    char p2p_init_string[DEVICE_CLOUD_P2P_INIT_STRING_SIZE];
} device_cloud_profile_config_t;

extern device_cloud_ctx_t s_device_cloud;
extern device_cloud_mqtt_ctx_t g_cloud_mqtt;
extern device_cloud_identity_ctx_t *g_cloud_identity;
/* Set once a long-press reset has cleared the registration data, to stop cloud
 * flows from writing the cleared config back to flash. It is cleared
 * automatically when a new provisioning writes the Wi-Fi config */
extern bool g_cloud_profile_cleared;

void device_cloud_emit_event(device_cloud_event_t event, bk_err_t result);
void device_cloud_free_binding_payload(void);
bk_err_t device_cloud_save_string(char *dst, size_t dst_len, const char *src);

bk_err_t device_cloud_register_wifi_events(void);
void device_cloud_unregister_wifi_events(void);
void device_cloud_wait_cs2_idle(void);
bk_err_t device_cloud_wifi_connect_with_ready_cb(device_cloud_wifi_ready_cb_t ready_cb);
bk_err_t device_cloud_save_profile_to_flash(void);
bk_err_t device_cloud_save_mqtt_credentials_to_flash(void);
bk_err_t device_cloud_load_profile_from_flash(device_cloud_profile_config_t *profile);

/* Serializes access to the shared profile/MQTT credential blobs
 * (device_cloud_store.c). Called from device_cloud_init/deinit(). */
bk_err_t device_cloud_store_init(void);
void device_cloud_store_deinit(void);

/* Encrypted CS2 credential store (device_cloud_cs2.c). The lock must be
 * created by device_cloud_cs2_init() before any other CS2 API runs. */
bk_err_t device_cloud_cs2_init(void);
void device_cloud_cs2_deinit(void);
bool device_cloud_cs2_credentials_ready(void);
bk_err_t device_cloud_cs2_snapshot(device_cloud_cs2_credentials_t *creds);
bk_err_t device_cloud_cs2_save(const device_cloud_cs2_credentials_t *creds);
bk_err_t device_cloud_cs2_save_identity(void);
bk_err_t device_cloud_cs2_load(device_cloud_cs2_credentials_t *creds);
bk_err_t device_cloud_cs2_clear(void);
bk_err_t device_cloud_cs2_autostart(void);
bool device_cloud_is_provisioning(void);

#ifdef __cplusplus
}
#endif
