#pragma once

#include <stdint.h>
#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PT_PROVISION_SSID_SIZE          64
#define PT_PROVISION_PASSWORD_SIZE      64
#define PT_PROVISION_URL_SIZE           256
#define PT_PROVISION_TOKEN_SIZE         1024
#define PT_PROVISION_NAME_SIZE          128
#define PT_PROVISION_DEVICE_UID_SIZE    64
#define PT_PROVISION_CODE_SIZE          32

typedef enum {
    PT_STATE_BOOTING = 0,
    PT_STATE_UNPROVISIONED,
    PT_STATE_WORKING,
    PT_STATE_ERROR,
    PT_STATE_MAX,
} pt_state_t;

typedef enum {
    PT_EVT_BOOT_COMPLETED = 0,
    PT_EVT_REGISTER_STATUS,
    PT_EVT_PROVISION_START,
    PT_EVT_PROVISION_CONFIG_READY,
    PT_EVT_PROVISION_FAILED,
    PT_EVT_WIFI_READY,
    PT_EVT_WIFI_LOST,
    PT_EVT_WIFI_CONNECT_FAILED,
    PT_EVT_CLOUD_CONNECTED,
    PT_EVT_CLOUD_CONNECT_FAILED,
    PT_EVT_CLOUD_DISCONNECTED,
    PT_EVT_CLOUD_PROVISION_BINDING_RESULT,
    PT_EVT_MONITOR_MOTION_DETECTED,
    PT_EVT_MONITOR_MOTION_CLEARED,
    PT_EVT_RECORD_REEVALUATE,
    PT_EVT_SERVICE_ERROR,
    PT_EVT_PRIVACY_ENTER,
    PT_EVT_PRIVACY_EXIT,
    PT_EVT_EXIT,
    PT_EVT_MAX,
} pt_event_id_t;

typedef enum {
    PT_SERVICE_HARDWARE = 0,
    PT_SERVICE_MONITOR,
    PT_SERVICE_QR_PROVISION,
    PT_SERVICE_LIGHT,
    PT_SERVICE_MAX,
} pt_service_id_t;

typedef enum {
    PT_CMD_HARDWARE_BOOT_INIT = 0,
    PT_CMD_HARDWARE_CAMERA_TURN_ON,
    PT_CMD_HARDWARE_CAMERA_TURN_OFF,

    PT_CMD_MONITOR_START,
    PT_CMD_MONITOR_STOP,
    PT_CMD_MONITOR_IMAGE_CHANGE_BEGIN,
    PT_CMD_MONITOR_IMAGE_CHANGE_END,

    PT_CMD_QR_PROVISION_START,
    PT_CMD_QR_PROVISION_STOP,

    PT_CMD_LIGHT_START,
    PT_CMD_LIGHT_STOP,
    PT_CMD_LIGHT_SET_MOTION,

    PT_CMD_MAX,
} pt_command_id_t;

typedef enum {
    PT_REGISTER_STATUS_UNREGISTERED = 0,
    PT_REGISTER_STATUS_REGISTERED = 1,
} pt_register_status_t;

typedef enum {
    PT_CAMERA_PROFILE_WORKING = 0,
    PT_CAMERA_PROFILE_QR_PROVISION = 1,
    PT_CAMERA_PROFILE_MAX,
} pt_camera_profile_t;

typedef struct {
    int provision_version;
    char provision_code[PT_PROVISION_CODE_SIZE];
    char provision_url[PT_PROVISION_URL_SIZE];
    char wifi_ssid[PT_PROVISION_SSID_SIZE];
    char wifi_password[PT_PROVISION_PASSWORD_SIZE];
    char device_uid[PT_PROVISION_DEVICE_UID_SIZE];
    char device_auth_token[PT_PROVISION_TOKEN_SIZE];
    char iot_server_url[PT_PROVISION_URL_SIZE];
    char temp_mqtt_broker_url[PT_PROVISION_URL_SIZE];
    char temp_mqtt_client_id[PT_PROVISION_NAME_SIZE];
    char temp_mqtt_username[PT_PROVISION_NAME_SIZE];
    char temp_mqtt_password[PT_PROVISION_TOKEN_SIZE];
} pt_provision_config_t;

typedef struct {
    pt_register_status_t status;
    pt_provision_config_t config;
} pt_register_info_t;

typedef struct {
    pt_event_id_t id;
    int result;
    void *data;
    uint32_t data_len;
} pt_event_t;

typedef struct {
    pt_service_id_t target;
    pt_command_id_t id;
    int result;
    uintptr_t value;
    void *data;
    uint32_t data_len;
} pt_command_t;

#ifdef __cplusplus
}
#endif
