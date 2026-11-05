#include <common/bk_include.h>
#include "cli.h"
#include <os/mem.h>
#include <os/str.h>
#include <os/os.h>
#include <driver/int.h>
#include <common/bk_err.h>
#include <getopt.h>

#include "lwip/sockets.h"
#include "lwip/udp.h"
#include "net.h"
#include "string.h"
#include <components/netif.h>

#include <common/bk_generic.h>

#include "doorbell_comm.h"
#include "doorbell_network.h"

#include "doorbell_devices.h"
#include "doorbell_audio_device.h"
#include "doorbell_cmd.h"
#include "ipc_device_control.h"
#include "app_display.h"

#include "network_transfer.h"

#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
#include "doorbell_keepalive.h"
#endif

#define TAG "db-cmd"

#define LOGI(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)
#define LOGD(...) BK_LOGD(TAG, ##__VA_ARGS__)
#define LOGV(...) BK_LOGV(TAG, ##__VA_ARGS__)

#define DOORBELL_CMD_BUFFER (1460)
#define DOORBELL_NOTIFY_FLAGS (0xFF << 24)

typedef enum
{
    DBNOTIFY_HEARTBEAT = 1 | (DOORBELL_NOTIFY_FLAGS),
} dbnotify_t;

typedef struct
{
    beken_timer_t timer;
    uint32_t intval_ms;
    in_addr_t remote_address;
} db_cmd_info_t;


db_cmd_info_t *db_cmd_info = NULL;
#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
static uint32_t mm_service_status = 0;
#endif
static const ipc_device_control_ops_t *s_device_control_ops = NULL;

bk_err_t ipc_device_control_register(const ipc_device_control_ops_t *ops)
{
    if (ops == NULL)
    {
        return BK_ERR_PARAM;
    }

    s_device_control_ops = ops;
    LOGI("IPC device control callbacks registered\n");
    return BK_OK;
}

void ipc_device_control_cmd_disconnected(void)
{
    LOGI("IPC CMD channel disconnected\n");
    if (s_device_control_ops != NULL &&
        s_device_control_ops->cmd_disconnected != NULL)
    {
        s_device_control_ops->cmd_disconnected();
    }
}

static void doorbell_device_control_report(uint32_t opcode,
                                           uint8_t status,
                                           const uint8_t *payload,
                                           uint16_t payload_len)
{
    uint8_t buffer[sizeof(db_evt_head_t) + 2] = {0};
    db_evt_head_t *evt = (db_evt_head_t *)buffer;

    evt->opcode = CHECK_ENDIAN_UINT32(opcode);
    evt->status = status;
    evt->flags = CHECK_ENDIAN_UINT16(EVT_FLAGS_COMPLETE);
    evt->length = CHECK_ENDIAN_UINT16(payload_len);
    if (payload_len > 0 && payload != NULL)
    {
        os_memcpy(evt->payload, payload, payload_len);
    }

    LOGI("APP TX opcode=%u status=%u flags=%u length=%u payload=[%02x %02x]\n",
         opcode, status, EVT_FLAGS_COMPLETE, payload_len,
         payload_len > 0 ? payload[0] : 0,
         payload_len > 1 ? payload[1] : 0);
    ntwk_trans_ctrl_send(buffer, sizeof(db_evt_head_t) + payload_len);
}

void doorbell_transmission_event_report(uint32_t opcode, uint8_t status, uint16_t flags)
{
    LOGD("%s, %d\n", __func__, opcode);

    db_evt_head_t evt;
    evt.opcode = CHECK_ENDIAN_UINT32(opcode);
    evt.status = status;
    evt.length = CHECK_ENDIAN_UINT16(0);
    evt.flags = CHECK_ENDIAN_UINT16(flags);

    uint8_t *evt_data = (uint8_t *)&evt;
    char hex[sizeof(db_evt_head_t) * 3 + 1] = {0};
    int pos = 0;

    for (uint32_t i = 0; i < sizeof(db_evt_head_t); i++)
    {
        pos += os_snprintf(hex + pos, sizeof(hex) - pos, "%02x%s",
                           evt_data[i],
                           (i + 1 < sizeof(db_evt_head_t)) ? " " : "");
    }

    LOGD("%s data: opcode=%u status=%u flags=%u length=%u total_len=%u raw=[%s]\n",
         __func__, opcode, status, flags, 0, (uint32_t)sizeof(db_evt_head_t), hex);

    ntwk_trans_ctrl_send((uint8_t *)&evt, sizeof(db_evt_head_t));
}

#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
void doorbell_transmission_device_power_on_notify(void)
{
    LOGI("Notify device power on to server\r\n");
    doorbell_transmission_event_report(DBCMD_DEVICE_POWER_ON_NOTIFY, EVT_STATUS_OK, EVT_FLAGS_COMPLETE);
}

static void doorbell_device_power_on_notify_response_handle(uint32_t param, uint8_t *payload, uint16_t length)
{

}
#endif

static void doorbell_keep_alive_timer_handler(void *data)
{
    LOGD("doorbell_keep_alive_timer_handler\n");

    db_evt_head_t evt;
    evt.opcode = CHECK_ENDIAN_UINT16(DBNOTIFY_HEARTBEAT);
    evt.status = EVT_STATUS_OK;
    evt.length = CHECK_ENDIAN_UINT16(0);
    evt.flags = EVT_FLAGS_COMPLETE;

    ntwk_trans_ctrl_send((uint8_t *)&evt, sizeof(db_evt_head_t));
}

int doorbell_keep_alive_start_timer(UINT32 time_ms)
{
    if (db_cmd_info)
    {
        int err;
        UINT32 org_ms = db_cmd_info->intval_ms;

        if (org_ms != 0)
        {
            if ((org_ms != time_ms))
            {
                if (db_cmd_info->timer.handle != NULL)
                {
                    err = rtos_deinit_timer(&db_cmd_info->timer);
                    if (BK_OK != err)
                    {
                        LOGE("deinit time fail\r\n");
                        return BK_FAIL;
                    }
                    db_cmd_info->timer.handle = NULL;
                }
            }
            else
            {
                LOGE("timer aready start\r\n");
                return BK_OK;
            }
        }

        err = rtos_init_timer(&db_cmd_info->timer,
                              time_ms,
                              doorbell_keep_alive_timer_handler,
                              NULL);
        if (BK_OK != err)
        {
            LOGE("init timer fail\r\n");
            return BK_FAIL;
        }
        db_cmd_info->intval_ms = time_ms;

        err = rtos_start_timer(&db_cmd_info->timer);
        if (BK_OK != err)
        {
            LOGE("start timer fail\r\n");
            return BK_FAIL;
        }
        LOGD("doorbell_keep_alive_start_timer\r\n");

        return BK_OK;
    }
    return BK_FAIL;
}

int doorbell_keep_alive_stop_timer(void)
{
    if (db_cmd_info)
    {
        int err;

        err = rtos_stop_timer(&db_cmd_info->timer);
        if (BK_OK != err)
        {
            LOGE("stop time fail\r\n");
            return BK_FAIL;
        }

        return BK_OK;
    }
    return BK_FAIL;
}

bk_err_t doorbell_cmd_server_init(void)
{
    if (db_cmd_info != NULL)
    {
        LOGE("db_cmd_info already init\n");
        return BK_FAIL;
    }

    db_cmd_info = os_malloc(sizeof(db_cmd_info_t));

    if (db_cmd_info == NULL)
    {
        LOGE("malloc db_cmd_info\n");
        return BK_FAIL;
    }

    os_memset(db_cmd_info, 0, sizeof(db_cmd_info_t));
    return BK_OK;
}

bk_err_t doorbell_cmd_server_deinit(void)
{

    if (db_cmd_info == NULL)
    {
        LOGE("db_cmd_info not init\n");
        return BK_FAIL;
    }

    os_free(db_cmd_info);
    db_cmd_info = NULL;
    return BK_OK;
}

void doorbell_transmission_cmd_recive_callback(uint8_t *data, uint16_t length)
{
    db_cmd_head_t cmd, *ptr = (db_cmd_head_t *)data;
    uint8_t *p = ptr->payload;

    if (length < sizeof(db_cmd_head_t))
    {
        LOGE("cmd not enough\n");
        return;
    }

    cmd.opcode = CHECK_ENDIAN_UINT32(ptr->opcode);
    cmd.param = CHECK_ENDIAN_UINT32(ptr->param);
    cmd.length = CHECK_ENDIAN_UINT16(ptr->length);

    LOGI("APP RX opcode=%u param=%u length=%u frame_length=%u\n",
         cmd.opcode, cmd.param, cmd.length, length);

    if ((uint32_t)cmd.length + sizeof(db_cmd_head_t) > length)
    {
        LOGE("APP RX invalid frame length: opcode=%u payload=%u frame=%u\n",
             cmd.opcode, cmd.length, length);
        doorbell_device_control_report(cmd.opcode,
                                       EVT_STATUS_INVALID_PARAM,
                                       NULL, 0);
        return;
    }

#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
    doorbell_keepalive_stop_mm_status_check();
#endif

    switch (cmd.opcode)
    {
        case DBCMD_SET_SERVICE_TYPE:
        {
            LOGD("DBCMD_SET_SOLUTION: %d, %s(%d)\n", cmd.opcode, ptr->payload, strlen((char *)ptr->payload));
            db_evt_head_t evt;
            doorbell_msg_t msg;

            evt.opcode = CHECK_ENDIAN_UINT16(cmd.opcode);
            evt.status = EVT_STATUS_OK;
            evt.length = CHECK_ENDIAN_UINT16(0);
            evt.flags = EVT_FLAGS_COMPLETE;

            if (!os_strncmp((const char *)ptr->payload, "doorbell-udp", strlen("doorbell-udp")))
            {
                msg.event = DBEVT_LAN_UDP_SERVICE_START_REQUEST;
                doorbell_send_msg(&msg);
            }
            else if (!os_strncmp((const char *)ptr->payload, "doorbell-tcp", strlen("doorbell-tcp")))
            {
                msg.event = DBEVT_LAN_TCP_SERVICE_START_REQUEST;
                doorbell_send_msg(&msg);
            }
            else
            {
                evt.status = EVT_STATUS_ERROR;

                LOGE("DBCMD_SET_SERVICE_TYPE error\n");
            }

            ntwk_trans_ctrl_send((uint8_t *)&evt, sizeof(db_evt_head_t));
        }
        break;

        case DBCMD_SET_KEEP_ALIVE:
        {
            LOGD("DBCMD_SET_KEEP_ALIVE: %u\n", cmd.param);

            if (cmd.param)
            {
                doorbell_cmd_server_init();
                doorbell_keep_alive_start_timer(cmd.param);
            }
            else
            {
                doorbell_keep_alive_stop_timer();
                doorbell_cmd_server_deinit();
            }

            doorbell_transmission_event_report(cmd.opcode, EVT_STATUS_OK, EVT_FLAGS_COMPLETE);
        }
        break;

        case DBCMD_GET_SUPPORTED_CAMERA_DEVICES:
        {
            doorbell_get_supported_camera_devices(cmd.opcode);
        }
        break;

        case DBCMD_SET_CAMERA_TURN_ON:
        {
#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
            bool camera_vote_was_set = (doorbell_mm_service_get_status() & MM_STATUS_CAMERA_MASK) != 0;
            doorbell_mm_service_vote(MM_STATUS_CAMERA_BIT, true);
#endif

            if (cmd.length != sizeof(camera_parameters_t))
            {
                LOGV("error\n");
            }

            camera_parameters_t parameters = {0};

            parameters.id = cmd.param & 0xFFFF;
            STREAM_TO_UINT16(parameters.width, p);
            STREAM_TO_UINT16(parameters.height, p);
            STREAM_TO_UINT16(parameters.format, p);
            STREAM_TO_UINT16(parameters.protocol, p);
            if (cmd.length > 4 * sizeof(uint16_t))
            {
                STREAM_TO_UINT16(parameters.rotate, p);
            }
            else
            {
                parameters.rotate = -1;
            }

#ifdef CONFIG_STANDARD_DUALSTREAM
            if (cmd.length > 5 * sizeof(uint16_t))
            {
                STREAM_TO_UINT16(parameters.dualstream, p);
                STREAM_TO_UINT16(parameters.d_width, p);
                STREAM_TO_UINT16(parameters.d_height, p);
            }
#endif

#if (CONFIG_ASR_SERVICE_WITH_MIC)
            doorbell_asr_turn_off();
#endif

            int cam_ret = doorbell_camera_turn_on(&parameters);
            if (cam_ret != BK_OK)
            {
                LOGE("doorbell_camera_turn_on failed\n");
            }

            doorbell_transmission_event_report(cmd.opcode, cam_ret & 0xFF, EVT_FLAGS_COMPLETE);

            int trans_ret = BK_OK;
            if (cam_ret == BK_OK)
            {
                trans_ret = doorbell_video_transfer_turn_on();
                if (trans_ret != BK_OK)
                {
                    LOGE("doorbell_video_transfer_turn_on failed\n");
                    doorbell_camera_turn_off();
                }
            }

            #if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
            int ret = (cam_ret == BK_OK && trans_ret == BK_OK) ? BK_OK : BK_FAIL;
            if (ret != BK_OK && !camera_vote_was_set)
            {
                doorbell_mm_service_vote(MM_STATUS_CAMERA_BIT, false);
            }
            #endif
        }
        break;

        case DBCMD_SET_CAMERA_TURN_OFF:
        {
            doorbell_video_transfer_turn_off();
            int ret = doorbell_camera_turn_off();
            if (ret != BK_OK)
            {
                LOGE("doorbell_camera_turn_off failed\n");
            }

            #if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
            if (ret == BK_OK)
            {
                doorbell_mm_service_vote(MM_STATUS_CAMERA_BIT, false);
            }
            #endif

            doorbell_transmission_event_report(cmd.opcode, ret & 0xFF, EVT_FLAGS_COMPLETE);
        }
        break;

        case DBCMD_GET_CAMERA_STATUS:
        {

        }
        break;

        case DBCMD_SET_AUDIO_TURN_ON:
        {
#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
            bool audio_vote_was_set = (doorbell_mm_service_get_status() & MM_STATUS_AUDIO_MASK) != 0;
            doorbell_mm_service_vote(MM_STATUS_AUDIO_BIT, true);
#endif

#ifdef CONFIG_VOICE_SERVICE
            audio_parameters_t parameters;

            STREAM_TO_UINT8(parameters.aec, p);
            STREAM_TO_UINT8(parameters.uac, p);
            STREAM_TO_UINT32(parameters.rmt_recorder_sample_rate, p);
            STREAM_TO_UINT32(parameters.rmt_player_sample_rate, p);
            STREAM_TO_UINT8(parameters.rmt_recorder_fmt, p);
            STREAM_TO_UINT8(parameters.rmt_player_fmt, p);

#if (CONFIG_ASR_SERVICE_WITH_MIC)
            doorbell_asr_turn_off();
#endif
            int ret = doorbell_audio_turn_on(&parameters);
#else
            int ret = BK_FAIL;
#endif
            #if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
            if (ret != BK_OK && !audio_vote_was_set)
            {
                doorbell_mm_service_vote(MM_STATUS_AUDIO_BIT, false);
            }
            #endif

            doorbell_transmission_event_report(cmd.opcode, ret & 0xFF, EVT_FLAGS_COMPLETE);
        }
        break;

        case DBCMD_SET_AUDIO_TURN_OFF:
        {
            LOGD("DBCMD_SET_AUDIO_TURN_OFF\n");
#ifdef CONFIG_VOICE_SERVICE
            int ret = doorbell_audio_turn_off();
#else
            int ret = BK_FAIL;
#endif
            #if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
            if (ret == BK_OK)
            {
                doorbell_mm_service_vote(MM_STATUS_AUDIO_BIT, false);
            }
            #endif

            doorbell_transmission_event_report(cmd.opcode, ret & 0xFF, EVT_FLAGS_COMPLETE);
        }
        break;

        case DBCMD_GET_AUDIO_STATUS:
        {

        }
        break;

        case DBCMD_SET_LCD_TURN_ON:
        {
#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
            bool lcd_vote_was_set = (doorbell_mm_service_get_status() & MM_STATUS_LCD_MASK) != 0;
            doorbell_mm_service_vote(MM_STATUS_LCD_BIT, true);
#endif

            //display_parameters_t parameters = {0};
            //STREAM_TO_UINT16(parameters.id, p);
            //STREAM_TO_UINT16(parameters.rotate_angle, p);
            //STREAM_TO_UINT16(parameters.pixel_format, p);

#if CONFIG_BK_DISPLAY
            int ret = doorbell_display_turn_on(app_display_board_config_get());
#else
            int ret = BK_ERR_NOT_SUPPORT;
#endif
            if (ret != BK_OK)
            {
                LOGE("doorbell_display_turn_on failed\n");
            }
            #if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
            if (ret != BK_OK && !lcd_vote_was_set)
            {
                doorbell_mm_service_vote(MM_STATUS_LCD_BIT, false);
            }
            #endif
            doorbell_transmission_event_report(cmd.opcode, ret & 0xFF, EVT_FLAGS_COMPLETE);
        }
        break;

        case DBCMD_SET_LCD_TURN_OFF:
        {
            int ret = doorbell_display_turn_off();
            if (ret != BK_OK)
            {
                LOGE("doorbell_display_turn_off failed\n");
            }
            #if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
            if (ret == BK_OK)
            {
                doorbell_mm_service_vote(MM_STATUS_LCD_BIT, false);
            }
            #endif
            doorbell_transmission_event_report(cmd.opcode, ret & 0xFF, EVT_FLAGS_COMPLETE);
        }
        break;

        case DBCMD_GET_SUPPORTED_LCD_DEVICES:
        {
            doorbell_get_supported_lcd_devices(cmd.opcode);
        }
        break;

        case DBCMD_GET_LCD_STATUS:
        {
            doorbell_get_lcd_status(cmd.opcode);

        }
        break;

        case DBCMD_GET_HUMAN_DETECTION:
        case DBCMD_GET_SMART_LIGHT:
        case DBCMD_GET_ALARM_SOUND:
        case DBCMD_GET_3DNR:
        {
            bool enabled = false;
            uint8_t payload[2] = {1, 0};
            ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;

            if (cmd.param != 0 || cmd.length != 0)
            {
                status = IPC_DEVICE_CTRL_INVALID_PARAM;
            }
            else if (s_device_control_ops != NULL)
            {
                if (cmd.opcode == DBCMD_GET_HUMAN_DETECTION &&
                    s_device_control_ops->get_human_detection != NULL)
                {
                    status = s_device_control_ops->get_human_detection(&enabled);
                }
                else if (cmd.opcode == DBCMD_GET_SMART_LIGHT &&
                         s_device_control_ops->get_smart_light != NULL)
                {
                    status = s_device_control_ops->get_smart_light(&enabled);
                }
                else if (cmd.opcode == DBCMD_GET_ALARM_SOUND &&
                         s_device_control_ops->get_alarm_sound != NULL)
                {
                    status = s_device_control_ops->get_alarm_sound(&enabled);
                }
                else if (cmd.opcode == DBCMD_GET_3DNR &&
                         s_device_control_ops->get_3dnr != NULL)
                {
                    status = s_device_control_ops->get_3dnr(&enabled);
                }
            }

            payload[1] = enabled ? 1 : 0;
            doorbell_device_control_report(cmd.opcode, status,
                                           (status == IPC_DEVICE_CTRL_OK ||
                                            status == IPC_DEVICE_CTRL_ALREADY) ?
                                               payload : NULL,
                                           (status == IPC_DEVICE_CTRL_OK ||
                                            status == IPC_DEVICE_CTRL_ALREADY) ?
                                               sizeof(payload) : 0);
        }
        break;

        case DBCMD_SET_HUMAN_DETECTION:
        case DBCMD_SET_SMART_LIGHT:
        case DBCMD_SET_ALARM_SOUND:
        case DBCMD_SET_3DNR:
        {
            bool final_enabled = false;
            uint8_t payload[2] = {1, 0};
            ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;

            LOGI("APP RX switch opcode=%u payload=[%02x %02x]\n",
                 cmd.opcode,
                 cmd.length > 0 ? ptr->payload[0] : 0,
                 cmd.length > 1 ? ptr->payload[1] : 0);

            if (cmd.param != 0 || cmd.length != 2 ||
                ptr->payload[0] != 1 || ptr->payload[1] > 1)
            {
                status = IPC_DEVICE_CTRL_INVALID_PARAM;
            }
            else if (s_device_control_ops != NULL)
            {
                if (cmd.opcode == DBCMD_SET_HUMAN_DETECTION &&
                    s_device_control_ops->set_human_detection != NULL)
                {
                    status = s_device_control_ops->set_human_detection(
                        ptr->payload[1] != 0, &final_enabled);
                }
                else if (cmd.opcode == DBCMD_SET_SMART_LIGHT &&
                         s_device_control_ops->set_smart_light != NULL)
                {
                    status = s_device_control_ops->set_smart_light(
                        ptr->payload[1] != 0, &final_enabled);
                }
                else if (cmd.opcode == DBCMD_SET_ALARM_SOUND &&
                         s_device_control_ops->set_alarm_sound != NULL)
                {
                    status = s_device_control_ops->set_alarm_sound(
                        ptr->payload[1] != 0, &final_enabled);
                }
                else if (cmd.opcode == DBCMD_SET_3DNR &&
                         s_device_control_ops->set_3dnr != NULL)
                {
                    status = s_device_control_ops->set_3dnr(
                        ptr->payload[1] != 0, &final_enabled);
                }
            }

            payload[1] = final_enabled ? 1 : 0;
            doorbell_device_control_report(cmd.opcode, status,
                                           (status == IPC_DEVICE_CTRL_OK ||
                                            status == IPC_DEVICE_CTRL_ALREADY) ?
                                               payload : NULL,
                                           (status == IPC_DEVICE_CTRL_OK ||
                                            status == IPC_DEVICE_CTRL_ALREADY) ?
                                               sizeof(payload) : 0);
        }
        break;

        case DBCMD_PTZ_MOVE:
        {
            ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
            uint16_t duration_ms = 0;

            if (cmd.length == 6)
            {
                duration_ms = (uint16_t)ptr->payload[4] |
                              ((uint16_t)ptr->payload[5] << 8);
            }
            LOGI("APP RX PTZ MOVE payload=[%02x %02x %02x %02x %02x %02x] "
                 "direction=%u speed=%u duration=%u\n",
                 cmd.length > 0 ? ptr->payload[0] : 0,
                 cmd.length > 1 ? ptr->payload[1] : 0,
                 cmd.length > 2 ? ptr->payload[2] : 0,
                 cmd.length > 3 ? ptr->payload[3] : 0,
                 cmd.length > 4 ? ptr->payload[4] : 0,
                 cmd.length > 5 ? ptr->payload[5] : 0,
                 cmd.length > 1 ? ptr->payload[1] : 0,
                 cmd.length > 2 ? ptr->payload[2] : 0,
                 duration_ms);

            if (cmd.param != 0 || cmd.length != 6 ||
                ptr->payload[0] != 1 ||
                ptr->payload[1] < IPC_PTZ_DIR_UP ||
                ptr->payload[1] > IPC_PTZ_DIR_RIGHT ||
                ptr->payload[2] < 1 || ptr->payload[2] > 100 ||
                ptr->payload[3] != 0 || duration_ms == 0)
            {
                status = IPC_DEVICE_CTRL_INVALID_PARAM;
            }
            else if (s_device_control_ops != NULL &&
                     s_device_control_ops->ptz_move != NULL)
            {
                status = s_device_control_ops->ptz_move(
                    (ipc_ptz_direction_t)ptr->payload[1],
                    ptr->payload[2], duration_ms);
            }

            doorbell_device_control_report(cmd.opcode, status, NULL, 0);
        }
        break;

        case DBCMD_PTZ_STOP:
        {
            ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;

            LOGI("APP RX PTZ STOP\n");
            if (cmd.param != 0 || cmd.length != 0)
            {
                status = IPC_DEVICE_CTRL_INVALID_PARAM;
            }
            else if (s_device_control_ops != NULL &&
                     s_device_control_ops->ptz_stop != NULL)
            {
                status = s_device_control_ops->ptz_stop();
            }
            doorbell_device_control_report(cmd.opcode, status, NULL, 0);
        }
        break;

        case DBCMD_PTZ_HOME:
        {
            ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;

            LOGI("APP RX PTZ HOME\n");
            if (cmd.param != 0 || cmd.length != 0)
            {
                status = IPC_DEVICE_CTRL_INVALID_PARAM;
            }
            else if (s_device_control_ops != NULL &&
                     s_device_control_ops->ptz_home != NULL)
            {
                status = s_device_control_ops->ptz_home();
            }
            doorbell_device_control_report(cmd.opcode, status, NULL, 0);
        }
        break;

        case DBCMD_PNG:
        {
            doorbell_transmission_event_report(cmd.opcode, EVT_STATUS_OK, EVT_FLAGS_COMPLETE);
        }
        break;

        case DBCMD_SET_ACOUSTICS:
        {
#ifdef CONFIG_VOICE_SERVICE
            uint32_t param;
            STREAM_TO_UINT32(param, p);

            int ret = doorbell_audio_acoustics(cmd.param, param);
#else
            int ret = BK_FAIL;
#endif
            doorbell_transmission_event_report(cmd.opcode, ret & 0xFF, EVT_FLAGS_COMPLETE);
        }
        break;
#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
        case DBCMD_WAKE_UP_REQUEST:
        {
            LOGD("DBCMD_WAKE_UP_REQUEST\n");
            doorbell_transmission_event_report(cmd.opcode, EVT_STATUS_OK, EVT_FLAGS_COMPLETE);
        }
        break;
        case DBCMD_DEVICE_POWER_ON_NOTIFY:
        {
            LOGD("DBCMD_DEVICE_POWER_ON_NOTIFY\n");
            doorbell_device_power_on_notify_response_handle(cmd.param, p, cmd.length);
        }
        break;
#endif

        default:
        {
            doorbell_transmission_event_report(cmd.opcode, EVT_STATUS_UNKNOWN, EVT_FLAGS_COMPLETE);
        }
        break;
    }

#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
    if (doorbell_mm_service_get_status() == 0)
    {
        doorbell_keepalive_start_mm_status_check();
    }
#endif
}

#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
uint32_t doorbell_mm_service_vote(mm_status_bit_t service_bit, bool vote_add)
{
    uint32_t bit_mask = 0;

    switch (service_bit)
    {
        case MM_STATUS_CAMERA_BIT:
            bit_mask = MM_STATUS_CAMERA_MASK;
            break;
        case MM_STATUS_AUDIO_BIT:
            bit_mask = MM_STATUS_AUDIO_MASK;
            break;
        case MM_STATUS_LCD_BIT:
            bit_mask = MM_STATUS_LCD_MASK;
            break;
        case MM_STATUS_ALL_BIT:
            bit_mask = MM_STATUS_ALL_MASK;
            break;
        default:
            LOGE("%s: invalid service bit %d\n", __func__, service_bit);
            return mm_service_status;
    }

    if (vote_add)
    {
        // Add vote (set bit)
        mm_service_status |= bit_mask;
        LOGD("%s: Service bit %d vote added, status: 0x%x\n", __func__, service_bit, mm_service_status);
        doorbell_keepalive_stop_mm_status_check();
    }
    else
    {
        // Remove vote (clear bit)
        mm_service_status &= ~bit_mask;
        LOGD("%s: Service bit %d vote removed, status: 0x%x\n", __func__, service_bit, mm_service_status);
        if (mm_service_status == 0)
        {
            LOGI("%s: All multimedia services are idle, start keepalive countdown\n", __func__);
            doorbell_keepalive_start_mm_status_check();
        }
    }

    LOGD("%s: status=0x%x\n", __func__, mm_service_status);

#if (CONFIG_ASR_SERVICE_WITH_MIC)
    /* Central choke point: a newly active service (incl. LCD) turns ASR off. */
    doorbell_asr_arbitrate();
#endif

    return mm_service_status;
}

uint32_t doorbell_mm_service_get_status(void)
{
    LOGD("%s: Status bitmap: 0x%x (Camera:%d, Audio:%d, LCD:%d)\n", 
         __func__, mm_service_status,
         (mm_service_status & MM_STATUS_CAMERA_MASK) ? 1 : 0,
         (mm_service_status & MM_STATUS_AUDIO_MASK) ? 1 : 0,
         (mm_service_status & MM_STATUS_LCD_MASK) ? 1 : 0);

    return mm_service_status;
}
#endif