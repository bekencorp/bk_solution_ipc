#include "bk_private/bk_init.h"
#include <components/system.h>
#include <os/os.h>
#include <components/shell_task.h>

#include <modules/wifi.h>
#include <components/event.h>
#include <components/netif.h>


#include "doorbell_comm.h"
#include "doorbell_cmd.h"
#include "doorbell_devices.h"
#include "doorbell_audio_device.h"
#include "doorbell_network.h"

#include "doorbell_boarding.h"
#include "components/bluetooth/bk_dm_bluetooth.h"

#include "doorbell_network_transfer.h"
#include "network_transfer.h"

#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
#include "doorbell_keepalive.h"
#endif

#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)
#define LOGD(...) BK_LOGD(TAG, ##__VA_ARGS__)
#define LOGV(...) BK_LOGV(TAG, ##__VA_ARGS__)

#define TAG "db-core"

typedef struct
{
    uint32_t enabled : 1;
    uint32_t service : 6;
    uint32_t stopping : 1;    // indicate if the service is stopped

    char *id;
    beken_thread_t thd;
    beken_queue_t queue;
} doorbell_info_t;

doorbell_info_t *db_info = NULL;

const doorbell_service_interface_t *doorbell_current_service = NULL;
static doorbell_event_cb_t s_doorbell_event_cb = NULL;
static void *s_doorbell_event_user_data = NULL;

static void doorbell_emit_event(dbevt_t event, bk_err_t result)
{
    if (s_doorbell_event_cb)
    {
        s_doorbell_event_cb(event, result, s_doorbell_event_user_data);
    }
}

bk_err_t doorbell_register_event_cb(doorbell_event_cb_t cb,
                                    void *user_data)
{
    s_doorbell_event_cb = cb;
    s_doorbell_event_user_data = user_data;
    return BK_OK;
}

static const char *doorbell_service_name(uint32_t service)
{
    if (service == DOORBELL_SERVICE_P2P_CS2)
    {
        return "cs2_service";
    }

    if (service == DOORBELL_SERVICE_LAN_TCP)
    {
        return "tcp_service";
    }

    if (service == DOORBELL_SERVICE_LAN_UDP)
    {
        return "udp_service";
    }

    return NULL;
}

static bk_err_t doorbell_stop_current_service(void)
{
    const char *service_name;
    uint32_t service;
    bk_err_t ret;

    if (!db_info || db_info->service == DOORBELL_SERVICE_NONE)
    {
        return BK_OK;
    }

    service = db_info->service;
    service_name = doorbell_service_name(service);
    if (service_name == NULL)
    {
        LOGW("current service %d is unknown\n", db_info->service);
        return BK_ERR_STATE;
    }

#if !CONFIG_NTWK_CLIENT_SERVICE_ENABLE
    if (service == DOORBELL_SERVICE_LAN_TCP ||
        service == DOORBELL_SERVICE_LAN_UDP)
    {
        ret = ntwk_sdp_stop();
        if (ret != BK_OK)
        {
            LOGW("stop sdp failed: %d\n", ret);
        }
    }
#endif

    ret = doorbell_bk_network_transfer_deinit((char *)service_name);
    if (ret == BK_OK)
    {
        if (service == DOORBELL_SERVICE_P2P_CS2)
        {
            doorbell_clear_p2p_cs2_started();
        }
        db_info->service = DOORBELL_SERVICE_NONE;
    }

    return ret;
}

/* Persist the transport selected by the phone. Rewriting the same value on
 * every start would add an EasyFlash entry per boot, so only write on change.
 * doorbell_set_transport_service() also serializes the RMW across threads. */
static void doorbell_save_transport_service(uint8_t service)
{
    (void)doorbell_set_transport_service(service);
}

bk_err_t doorbell_send_msg(doorbell_msg_t *msg)
{
    bk_err_t ret = BK_OK;

    if (!db_info || !db_info->queue)
    {
        LOGE("%s not initialized\n", __func__);
        return BK_ERR_STATE;
    }

    if (db_info->queue)
    {
        ret = rtos_push_to_queue(&db_info->queue, msg, BEKEN_NO_WAIT);

        if (BK_OK != ret)
        {
            LOGE("%s failed\n", __func__);
            return BK_FAIL;
        }

        return ret;
    }

    return BK_ERR_STATE;
}

static void doorbell_message_handle(void *param)
{
    bk_err_t ret = BK_OK;
    doorbell_msg_t msg;

    while (1)
    {
        ret = rtos_pop_from_queue(&db_info->queue, &msg, BEKEN_WAIT_FOREVER);

        if (kNoErr == ret)
        {
            LOGD("######%s, event:%d\n", __func__, msg.event);
            switch (msg.event)
            {
                case DBEVT_WIFI_STATION_CONNECT:
                {
                    LOGD("DBEVT_WIFI_STATION_CONNECT\n");

                    doorbell_boarding_info_t *doorbell_boarding_info = (doorbell_boarding_info_t *) msg.param;
                    doorbell_wifi_sta_connect(doorbell_boarding_info->boarding_info.ssid_value,
                                              doorbell_boarding_info->boarding_info.password_value);
                }
                break;

                case DBEVT_WIFI_STATION_CONNECTED:
                {
                    LOGD("DBEVT_WIFI_STATION_CONNECTED\n");

                    netif_ip4_config_t ip4_config;
                    extern uint32_t uap_ip_is_start(void);

                    os_memset(&ip4_config, 0x0, sizeof(netif_ip4_config_t));
                    bk_netif_get_ip4_config(NETIF_IF_AP, &ip4_config);
                    if (uap_ip_is_start())
                    {
                        bk_netif_get_ip4_config(NETIF_IF_AP, &ip4_config);
                    }
                    else
                    {
                        bk_netif_get_ip4_config(NETIF_IF_STA, &ip4_config);
                    }

                    LOGD("ip: %s\n", ip4_config.ip);

                    doorbell_boarding_event_notify_with_data(BOARDING_OP_STATION_START, BK_OK, ip4_config.ip, strlen(ip4_config.ip));
                }
                break;

                case DBEVT_WIFI_STATION_DISCONNECTED:
                {
                    LOGD("DBEVT_WIFI_STATION_DISCONNECTED\n");
                }
                break;

                case DBEVT_WIFI_SOFT_AP_TURNING_ON:
                {
                    LOGD("%s, DBEVT_WIFI_SOFT_AP_TURNING_ON, warning: not adapt\n", __func__);
                }
                break;

                case DBEVT_LAN_UDP_SERVICE_START_REQUEST:
                {
                    LOGD("DBEVT_LAN_UDP_SERVICE_START_REQUEST\n");

                    if (db_info->service != DOORBELL_SERVICE_NONE)
                    {
                        LOGW("DBEVT_LAN_UDP_SERVICE_START_REQUEST service: %d already start up\n", db_info->service);
                        if (db_info->service == DOORBELL_SERVICE_LAN_UDP)
                        {
#if !CONFIG_NTWK_CLIENT_SERVICE_ENABLE
                            ntwk_sdp_reload(1000);
#endif
                            doorbell_emit_event(DBEVT_LAN_UDP_SERVICE_START_RESPONSE, BK_OK);
                            break;
                        }
#if !CONFIG_NTWK_CLIENT_SERVICE_ENABLE
                        ret = doorbell_stop_current_service();
                        if (ret == BK_OK)
                        {
                            LOGI("switch LAN service to udp_service\n");
                        }
                        else
                        {
                            doorbell_emit_event(DBEVT_LAN_UDP_SERVICE_START_RESPONSE, ret);
                            break;
                        }
#else
                        doorbell_emit_event(DBEVT_LAN_UDP_SERVICE_START_RESPONSE, BK_FAIL);
                        break;
#endif
                    }

                    db_info->service = DOORBELL_SERVICE_LAN_UDP;

                    ret = doorbell_bk_network_transfer_init("udp_service", NULL);
                    if (ret != BK_OK)
                    {
                        db_info->service = DOORBELL_SERVICE_NONE;
                        doorbell_emit_event(DBEVT_LAN_UDP_SERVICE_START_RESPONSE, ret);
                    }
                }
                break;

                case DBEVT_LAN_UDP_SERVICE_START_RESPONSE:
                {
                    bk_err_t result = BK_OK;
                    LOGD("DBEVT_LAN_UDP_SERVICE_START_RESPONSE\n");
#if !CONFIG_NTWK_CLIENT_SERVICE_ENABLE
                    result = ntwk_sdp_start("doorbell-udp", NTWK_TRANS_CMD_PORT, NTWK_TRANS_UDP_VIDEO_PORT, NTWK_TRANS_UDP_AUDIO_PORT);
                    if (result != BK_OK)
                    {
                        LOGW("start udp sdp failed: %d\n", result);
                    }
#endif
                    if (result == BK_OK)
                    {
                        /* Record the transport only after the service is up. */
                        doorbell_save_transport_service(DOORBELL_SERVICE_LAN_UDP);
                    }
                    doorbell_emit_event(DBEVT_LAN_UDP_SERVICE_START_RESPONSE, result);
                }
                break;

                case DBEVT_LAN_TCP_SERVICE_START_REQUEST:
                {
                    LOGD("DBEVT_LAN_TCP_SERVICE_START_REQUEST\n");

                    if (db_info->service != DOORBELL_SERVICE_NONE)
                    {
                        LOGW("DBEVT_LAN_TCP_SERVICE_START_REQUEST service: %d already start up\n", db_info->service);
                        if (db_info->service == DOORBELL_SERVICE_LAN_TCP)
                        {
#if !CONFIG_NTWK_CLIENT_SERVICE_ENABLE
                            ntwk_sdp_reload(1000);
#endif
                            doorbell_emit_event(DBEVT_LAN_TCP_SERVICE_START_RESPONSE, BK_OK);
                            break;
                        }
#if !CONFIG_NTWK_CLIENT_SERVICE_ENABLE
                        ret = doorbell_stop_current_service();
                        if (ret == BK_OK)
                        {
                            LOGI("switch LAN service to tcp_service\n");
                        }
                        else
                        {
                            doorbell_emit_event(DBEVT_LAN_TCP_SERVICE_START_RESPONSE, ret);
                            break;
                        }
#else
                        doorbell_emit_event(DBEVT_LAN_TCP_SERVICE_START_RESPONSE, BK_FAIL);
                        break;
#endif
                    }

                    db_info->service = DOORBELL_SERVICE_LAN_TCP;

                    ret = doorbell_bk_network_transfer_init("tcp_service", NULL);
                    if (ret != BK_OK)
                    {
                        db_info->service = DOORBELL_SERVICE_NONE;
                        doorbell_emit_event(DBEVT_LAN_TCP_SERVICE_START_RESPONSE, ret);
                    }
                }
                break;

                case DBEVT_LAN_TCP_SERVICE_START_RESPONSE:
                {
                    bk_err_t result = BK_OK;
                    LOGD("DBEVT_LAN_TCP_SERVICE_START_RESPONSE\n");
                    #if !CONFIG_NTWK_CLIENT_SERVICE_ENABLE
                    result = ntwk_sdp_start("doorbell-tcp", NTWK_TRANS_CMD_PORT, NTWK_TRANS_TCP_VIDEO_PORT, NTWK_TRANS_TCP_AUDIO_PORT);
                    if (result != BK_OK)
                    {
                        LOGW("start tcp sdp failed: %d\n", result);
                    }
                    #endif

                    if (result == BK_OK)
                    {
                        /* Record the transport only after the service is up. */
                        doorbell_save_transport_service(DOORBELL_SERVICE_LAN_TCP);
                    }
                    doorbell_emit_event(DBEVT_LAN_TCP_SERVICE_START_RESPONSE, result);
                }
                break;

                case DBEVT_P2P_CS2_SERVICE_START_REQUEST:
                {
                    LOGD("DBEVT_P2P_CS2_SERVICE_START_REQUEST\n");

                    if (db_info->service != DOORBELL_SERVICE_NONE)
                    {
                        LOGW("DBEVT_P2P_CS2_SERVICE_START_REQUEST service: %d already start up\n", db_info->service);

                        /* Stop the old listener before the credential struct is
                         * used again; the CS2 engine keeps a pointer to it. */
                        ret = doorbell_stop_current_service();
                        if (ret != BK_OK)
                        {
                            LOGE("stop current service before CS2 failed: %d\n", ret);
                            doorbell_emit_event(DBEVT_P2P_CS2_SERVICE_START_RESPONSE, ret);
                            break;
                        }
                    }

                    db_info->service = DOORBELL_SERVICE_P2P_CS2;

                    ret = doorbell_bk_network_transfer_init("cs2_service", (void *)msg.param);
                    if (ret != BK_OK)
                    {
                        db_info->service = DOORBELL_SERVICE_NONE;
                        doorbell_clear_p2p_cs2_started();
                        LOGE("start cs2_service failed: %d\n", ret);
                        doorbell_emit_event(DBEVT_P2P_CS2_SERVICE_START_RESPONSE, ret);
                    }
                    else
                    {
                        /* Remember the phone's transport choice only after the
                         * listener is actually up, so a failed start cannot make
                         * a later boot skip a working LAN transport. */
                        doorbell_save_transport_service(DOORBELL_SERVICE_P2P_CS2);
                    }
                }
                break;

                case DBEVT_P2P_CS2_SERVICE_RESTART_REQUEST:
                {
                    LOGI("DBEVT_P2P_CS2_SERVICE_RESTART_REQUEST\n");

                    if (!doorbell_pending_p2p_cs2_key_valid())
                    {
                        /* A newer restart event already consumed the pending
                         * credentials; this one is stale, keep the listener. */
                        LOGI("no pending CS2 credentials, restart already handled\n");
                        doorbell_emit_event(DBEVT_P2P_CS2_SERVICE_START_RESPONSE, BK_OK);
                        break;
                    }

                    /* Rebind: stop the listener registered with the old DID
                     * before the boarding layer replaces the live credential
                     * struct, then register the new credentials. */
                    ret = doorbell_stop_current_service();
                    if (ret != BK_OK)
                    {
                        LOGE("stop old CS2 listener failed: %d\n", ret);
                        doorbell_emit_event(DBEVT_P2P_CS2_SERVICE_START_RESPONSE, ret);
                        break;
                    }

                    ret = doorbell_apply_pending_p2p_cs2_key();
                    if (ret != BK_OK)
                    {
                        LOGE("apply pending CS2 credentials failed: %d\n", ret);
                        doorbell_emit_event(DBEVT_P2P_CS2_SERVICE_START_RESPONSE, ret);
                        break;
                    }

                    db_info->service = DOORBELL_SERVICE_P2P_CS2;

                    ret = doorbell_bk_network_transfer_init(
                        "cs2_service", doorbell_get_p2p_cs2_key());
                    if (ret != BK_OK)
                    {
                        db_info->service = DOORBELL_SERVICE_NONE;
                        doorbell_clear_p2p_cs2_started();
                        LOGE("restart cs2_service failed: %d\n", ret);
                        doorbell_emit_event(DBEVT_P2P_CS2_SERVICE_START_RESPONSE, ret);
                    }
                    else
                    {
                        doorbell_save_transport_service(DOORBELL_SERVICE_P2P_CS2);
                    }
                }
                break;

                case DBEVT_P2P_CS2_SERVICE_START_RESPONSE:
                {
                    doorbell_emit_event(DBEVT_P2P_CS2_SERVICE_START_RESPONSE, BK_OK);
                }
                break;

                case DBEVT_BLE_DISABLE:
                {
#if CONFIG_BLUETOOTH_AP
                    bk_bluetooth_deinit();
                    LOGD("close bluetooth finish!\r\n");
#endif
                }
                break;

                case DBEVT_REMOTE_DEVICE_CONNECTED:
                {
                    #if !CONFIG_NTWK_CLIENT_SERVICE_ENABLE
                    if (db_info->service == DOORBELL_SERVICE_LAN_UDP)
                    {
                        ntwk_sdp_reload(60000);
                    }
                    else if (db_info->service == DOORBELL_SERVICE_LAN_TCP)
                    {
                        ntwk_sdp_reload(60000);
                    }
                    #else
                    doorbell_keepalive_on_service_start_success();
                    doorbell_keepalive_start_mm_status_check();
                    #endif
                }
                break;

                case DBEVT_REMOTE_DEVICE_DISCONNECTED:
                {
                    if (db_info->stopping)
                    {
                        LOGD("DBEVT_REMOTE_DEVICE_DISCONNECTED is stopping, skip\r\n");
                        break;
                    }

                    db_info->stopping = BK_TRUE;

                    doorbell_video_transfer_turn_off();

#ifdef CONFIG_VOICE_SERVICE
                    doorbell_audio_turn_off();
#endif

#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
                    if (db_info->service == DOORBELL_SERVICE_LAN_TCP)
                    {
                        doorbell_bk_network_transfer_deinit("tcp_service");
                    }
                    else if (db_info->service == DOORBELL_SERVICE_LAN_UDP)
                    {
                        doorbell_bk_network_transfer_deinit("udp_service");
                    }
#endif

                    /* Same as a PREVIEW disconnect: only stop the network-side
                     * transfer, do not turn off camera/display. In this project
                     * (ptz_camera) the ISP/H264/Hub is kept resident by the local
                     * state machine, and recording/monitoring keep using that
                     * source; if the App drops abruptly (without a turn-off
                     * command) the resident source must not be torn down. */

                    #if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
                    /* Abrupt disconnect: phone may not have sent TURN_OFF, clear stale
                     * votes so the keepalive idle check can detect idle and sleep. */
                    doorbell_mm_service_vote(MM_STATUS_ALL_BIT, false);
                    #endif
                    #if !CONFIG_NTWK_CLIENT_SERVICE_ENABLE
                    if (db_info->service == DOORBELL_SERVICE_LAN_UDP)
                    {
                        ntwk_sdp_start("doorbell-udp", NTWK_TRANS_CMD_PORT, NTWK_TRANS_UDP_VIDEO_PORT, NTWK_TRANS_UDP_AUDIO_PORT);
                    }
                    else if (db_info->service == DOORBELL_SERVICE_LAN_TCP)
                    {
                        ntwk_sdp_start("doorbell-tcp", NTWK_TRANS_CMD_PORT, NTWK_TRANS_TCP_VIDEO_PORT, NTWK_TRANS_TCP_AUDIO_PORT);
                    }
                    #else
                    db_info->service = DOORBELL_SERVICE_NONE;
                    #endif
                    db_info->stopping = BK_FALSE;
                }
                break;

                case DBEVT_IMAGE_TCP_SERVICE_DISCONNECTED:
                {
                    doorbell_video_transfer_turn_off();
                    #if !CONFIG_NTWK_CLIENT_SERVICE_ENABLE
                    if (db_info->service == DOORBELL_SERVICE_LAN_UDP)
                    {
                        ntwk_sdp_start("doorbell-udp", NTWK_TRANS_CMD_PORT, NTWK_TRANS_UDP_VIDEO_PORT, NTWK_TRANS_UDP_AUDIO_PORT);
                    }
                    else if (db_info->service == DOORBELL_SERVICE_LAN_TCP)
                    {
                        ntwk_sdp_start("doorbell-tcp", NTWK_TRANS_CMD_PORT, NTWK_TRANS_TCP_VIDEO_PORT, NTWK_TRANS_TCP_AUDIO_PORT);
                    }
                    #endif

                }
                break;

                case DBEVT_LAN_TCP_SERVICE_STOP:
                {
                    bk_err_t result = BK_OK;
                    LOGD("DBEVT_LAN_TCP_SERVICE_STOP\n");
#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
                    if (doorbell_mm_service_get_status() != 0) {
                        doorbell_keepalive_cancel_pending_service_stop();
                        LOGI("Multimedia active, skip LAN TCP service stop\n");
                        break;
                    }
#endif
                    if (db_info->service == DOORBELL_SERVICE_LAN_TCP ||
                        db_info->service == DOORBELL_SERVICE_NONE) {
                        result = doorbell_stop_current_service();
                    } else {
                        result = BK_FAIL;
                    }
                    doorbell_emit_event(DBEVT_LAN_TCP_SERVICE_STOP_RESPONSE, result);
                }
                break;

                case DBEVT_LAN_UDP_SERVICE_STOP:
                {
                    bk_err_t result = BK_OK;
                    LOGD("DBEVT_LAN_UDP_SERVICE_STOP\n");
#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
                    if (doorbell_mm_service_get_status() != 0) {
                        doorbell_keepalive_cancel_pending_service_stop();
                        LOGI("Multimedia active, skip LAN UDP service stop\n");
                        break;
                    }
#endif
                    if (db_info->service == DOORBELL_SERVICE_LAN_UDP ||
                        db_info->service == DOORBELL_SERVICE_NONE) {
                        result = doorbell_stop_current_service();
                    } else {
                        result = BK_FAIL;
                    }
                    doorbell_emit_event(DBEVT_LAN_UDP_SERVICE_STOP_RESPONSE, result);
                }
                break;

                case DBEVT_LAN_TCP_SERVICE_STOP_RESPONSE:
                {
                    LOGD("DBEVT_LAN_TCP_SERVICE_STOP_RESPONSE\n");
#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
                    doorbell_keepalive_send_keepalive();
#endif
                    doorbell_emit_event(DBEVT_LAN_TCP_SERVICE_STOP_RESPONSE, BK_OK);
                }
                break;

                case DBEVT_LAN_UDP_SERVICE_STOP_RESPONSE:
                {
                    LOGD("DBEVT_LAN_UDP_SERVICE_STOP_RESPONSE\n");
#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
                    doorbell_keepalive_send_keepalive();
#endif
                    doorbell_emit_event(DBEVT_LAN_UDP_SERVICE_STOP_RESPONSE, BK_OK);
                }
                break;
                case DBEVT_EXIT:
                    goto exit;
                    break;

                default:
                    break;
            }
        }
    }

exit:

#if !CONFIG_NTWK_CLIENT_SERVICE_ENABLE
    ntwk_sdp_stop();
#endif
    /* delate msg queue */
    ret = rtos_deinit_queue(&db_info->queue);

    if (ret != kNoErr)
    {
        LOGE("delate message queue fail\n");
    }

    db_info->queue = NULL;

    LOGE("delate message queue complete\n");

    /* delate task */
    rtos_delete_thread(NULL);

    db_info->thd = NULL;

    LOGE("delate task complete\n");
}


void doorbell_core_init(void)
{
    bk_err_t ret = BK_OK;

    (void)doorbell_network_sync_init();
#if CONFIG_BLE_BOARDING_JSON_PROFILE
    doorbell_boarding_cs2_state_init();
#endif

    if (db_info == NULL)
    {
        db_info = os_malloc(sizeof(doorbell_info_t));

        if (db_info == NULL)
        {
            LOGE("%s, malloc db_info failed\n", __func__);
            goto error;
        }

        os_memset(db_info, 0, sizeof(doorbell_info_t));
    }


    if (db_info->queue != NULL)
    {
        ret = BK_FAIL;
        LOGE("%s, db_info->queue allready init, exit!\n", __func__);
        goto error;
    }

    if (db_info->thd != NULL)
    {
        ret = BK_FAIL;
        LOGE("%s, db_info->thd allready init, exit!\n", __func__);
        goto error;
    }

    ret = rtos_init_queue(&db_info->queue,
                          "db_info->queue",
                          sizeof(doorbell_msg_t),
                          10);

    if (ret != BK_OK)
    {
        LOGE("%s, ceate doorbell message queue failed\n");
        goto error;
    }

    ret = rtos_create_thread(&db_info->thd,
                             BEKEN_DEFAULT_WORKER_PRIORITY,
                             "db_info->thd",
                             (beken_thread_function_t)doorbell_message_handle,
                             1024 * 6,
                             NULL);

    if (ret != BK_OK)
    {
        LOGE("create media major thread fail\n");
        goto error;
    }

    doorbell_devices_init();
#ifdef CONFIG_VOICE_SERVICE
    doorbell_audio_device_init();
#endif

#if CONFIG_BLUETOOTH_HOST_ONLY || CONFIG_BLUETOOTH_SUPPORT_AP_PWD_ALL
    doorbell_boarding_init();
#endif

    db_info->enabled = BK_TRUE;
    db_info->stopping = BK_FALSE;

    LOGD("%s success\n", __func__);

    return;

error:

    LOGE("%s fail\n", __func__);
}

