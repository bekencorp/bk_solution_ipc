#ifndef __DOORBELL_COMM_H__
#define __DOORBELL_COMM_H__

#include <stdbool.h>
#include <common/bk_err.h>

#define UVC_DEVICE_ID (0xFDF6)

typedef enum
{
    DBEVT_WIFI_STATION_CONNECT,
    DBEVT_WIFI_STATION_CONNECTED,
    DBEVT_WIFI_STATION_DISCONNECTED,

    DBEVT_P2P_CS2_SERVICE_START_REQUEST,
    DBEVT_P2P_CS2_SERVICE_START_RESPONSE,

    DBEVT_LAN_UDP_SERVICE_START_REQUEST,
    DBEVT_LAN_UDP_SERVICE_START_RESPONSE,

    DBEVT_LAN_TCP_SERVICE_START_REQUEST,
    DBEVT_LAN_TCP_SERVICE_START_RESPONSE,


    DBEVT_WIFI_SOFT_AP_TURNING_ON,

    DBEVT_REMOTE_DEVICE_CONNECTED,
    DBEVT_REMOTE_DEVICE_DISCONNECTED,

    DBEVT_START_WIFI_STATION,
    DBEVT_START_TCP_SERVICE,
    DBEVT_START_BOARDING_EVENT,
    DBEVT_BLE_DISABLE,
    DBEVT_SDP,
    DBEVT_EXIT,

    DBEVT_IMAGE_TCP_SERVICE_DISCONNECTED,
    DBEVT_VOICE_EVENT,
#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
    DBEVT_SET_SERVER_NET_INFO,
#endif
    DBEVT_LAN_TCP_SERVICE_STOP,
    DBEVT_LAN_UDP_SERVICE_STOP,
    DBEVT_LAN_TCP_SERVICE_STOP_RESPONSE,
    DBEVT_LAN_UDP_SERVICE_STOP_RESPONSE,

    /* Rebind: the phone sent a new DID while a CS2 listener is still running.
     * The new credentials wait in the boarding layer until the core has stopped
     * the old listener, because the running service keeps a pointer to the
     * live credential struct. */
    DBEVT_P2P_CS2_SERVICE_RESTART_REQUEST,
} dbevt_t;

typedef enum
{
    DOORBELL_SERVICE_NONE = 0,
    DOORBELL_SERVICE_P2P_CS2 = 1,
    DOORBELL_SERVICE_LAN_UDP = 2,
    DOORBELL_SERVICE_LAN_TCP = 3
} doorbell_service_t;


typedef struct
{
    uint32_t event;
    uint32_t param;
} doorbell_msg_t;

typedef void (*doorbell_event_cb_t)(dbevt_t event,
                                    bk_err_t result,
                                    void *user_data);

typedef enum
{
    DB_TURN_OFF,
    DB_TURN_ON,
} doorbell_state_t;




bk_err_t doorbell_send_msg(doorbell_msg_t *msg);
bk_err_t doorbell_register_event_cb(doorbell_event_cb_t cb,
                                    void *user_data);
bk_err_t doorbell_start_p2p_cs2_service(const char *did,
                                        const char *api_license,
                                        const char *key,
                                        const char *init_string);
void doorbell_clear_p2p_cs2_started(void);

/* Live CS2 credential struct owned by the boarding layer. The pointer stays
 * valid for the lifetime of the listener. */
void *doorbell_get_p2p_cs2_key(void);

/* True while credentials parked by a restart request are waiting to be applied.
 * False means the restart was already handled (or never requested). */
bool doorbell_pending_p2p_cs2_key_valid(void);

/* Promote the credentials parked by a restart request. The caller must have
 * stopped the previous listener first. */
bk_err_t doorbell_apply_pending_p2p_cs2_key(void);

void doorbell_core_init(void);


typedef struct
{
    int (*init)(void *param);
    void (*deinit)(void);
    int (*camera_state_changed)(doorbell_state_t state);
    int (*audio_state_changed)(doorbell_state_t state);
    const void *camera_transfer_cb;
    const void *audio_transfer_cb;
} doorbell_service_interface_t;



#endif
