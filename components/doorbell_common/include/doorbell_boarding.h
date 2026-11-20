#ifndef __DOORBELL_BOARDING_H__
#define __DOORBELL_BOARDING_H__

#if CONFIG_BLUETOOTH_HOST_ONLY || CONFIG_BLUETOOTH_SUPPORT_AP_PWD_ALL
#include "ble_boarding.h"
#else
typedef enum
{
    BOARDING_OP_UNKNOWN = 0,
    BOARDING_OP_STATION_START = 1,
    BOARDING_OP_SOFT_AP_START = 2,
    BOARDING_OP_SERVICE_UDP_START = 3,
    BOARDING_OP_SERVICE_TCP_START = 4,
    BOARDING_OP_SET_CS2_DID = 5,
    BOARDING_OP_SET_CS2_APILICENSE = 6,
    BOARDING_OP_SET_CS2_KEY = 7,
    BOARDING_OP_SET_CS2_INIT_STRING = 8,
    BOARDING_OP_SRRVICE_CS2_START = 9,
    BOARDING_OP_BLE_DISABLE = 10,
    BOARDING_OP_SET_WIFI_CHANNEL = 11,
    BOARDING_OP_AGORA_AGENT_RSP = 12,
    BOARDING_OP_SET_AGORA_AGENT_INFO = 13,
    BOARDING_OP_NET_PAN_START = 14,
    BOARDING_OP_NETWORK_PROVISIONING_FIRST_TIME = 15,
    BOARDING_OP_START_AGENT_FROM_DEV = 16,
#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
    BOARDING_OP_SET_SERVER_NET_INFO = 17,
    BOARDING_OP_CONNECTION_SERVER_FAILED = 18,
#endif
} boarding_opcode_t;

typedef void (*ble_boarding_op_cb_t)(uint16_t opcode, uint16_t length, uint8_t *data);
typedef struct
{
    char *ssid_value;
    char *password_value;
    ble_boarding_op_cb_t cb;
    uint8_t boarding_notify[2];
    uint16_t ssid_length;
    uint16_t password_length;
} ble_boarding_info_t;
#endif

typedef struct
{
    ble_boarding_info_t boarding_info;
    uint16_t channel;
} doorbell_boarding_info_t;

#if CONFIG_BLE_BOARDING_JSON_PROFILE
typedef void (*doorbell_json_rx_cb_t)(const uint8_t *data, uint16_t length, void *user_data);
#endif

int doorbell_boarding_init(void);
void doorbell_boarding_event_notify(uint16_t opcode, int status);
void doorbell_boarding_ble_disable(void);
int doorbell_boarding_notify(uint8_t *data, uint16_t length);
void doorbell_boarding_event_notify_with_data(uint16_t opcode, int status, char *payload, uint16_t length);
void doorbell_boarding_operation_handle(uint16_t opcode, uint16_t length, uint8_t *data);
#if CONFIG_BLE_BOARDING_JSON_PROFILE
void doorbell_register_json_rx_cb(doorbell_json_rx_cb_t cb, void *user_data);
/* Creates the mutex that serializes the CS2 start/restart/stop state machine.
 * Must be called before the first doorbell_start_p2p_cs2_service(). */
void doorbell_boarding_cs2_state_init(void);
#endif

#endif
