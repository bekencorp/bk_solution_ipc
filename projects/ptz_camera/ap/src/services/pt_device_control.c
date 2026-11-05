#include "pt_device_control.h"

#include <components/log.h>
#include <components/system.h>
#include <os/os.h>

#include "doorbell_audio_device.h"
#include "doorbell_devices.h"
#include "doorbell_jsonrpc.h"
#include "doorbell_network_transfer.h"
#include "ipc_device_control.h"
#include "network_transfer.h"
#include "prompt_tone.h"
#include "pt_capabilities.h"
#include "pt_hardware_service.h"
#include "pt_light_service.h"
#include "pt_monitor_service.h"
#include "pt_motor.h"
#include "pt_person_follow.h"
#include "pt_playback_service.h"
#include "pt_record_service.h"
#include "pt_sd_storage_service.h"
#include "pt_settings.h"
#if CONFIG_VIDEO_OSD
#include "video_osd.h"
#endif

#define TAG "pt_ctrl"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define PT_FOLLOW_RESUME_DELAY_MS    (10000u)
#define PT_FORMAT_THREAD_STACK       (6144U)
#define PT_REBOOT_THREAD_STACK       (6144U)
#define PT_REBOOT_RESPONSE_DELAY_MS  (500U)
#define PT_REBOOT_TIMEOUT_MS         (3000U)

typedef struct {
    bool initialized;
    bool format_active;
    beken_thread_t format_thread;
    bool reboot_pending;
    bool reboot_timer_initialized;
    beken_thread_t reboot_thread;
    beken2_timer_t reboot_timer;
    bool manual_ptz_active;
    bool home_active;
    bool duration_timer_initialized;
    bool resume_timer_initialized;
    bool resume_pending;
    beken_mutex_t lock;
    beken2_timer_t duration_timer;
    beken2_timer_t resume_timer;
} pt_device_control_ctx_t;

static pt_device_control_ctx_t s_control;

static ipc_device_ctrl_status_t pt_device_control_status(bk_err_t ret)
{
    if (ret == BK_OK) {
        return IPC_DEVICE_CTRL_OK;
    }
    if (ret == BK_ERR_PARAM) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    if (ret == BK_ERR_BUSY) {
        return IPC_DEVICE_CTRL_BUSY;
    }
    if (ret == BK_ERR_NOT_SUPPORT) {
        return IPC_DEVICE_CTRL_UNSUPPORTED;
    }
    if (ret == BK_ERR_STATE) {
        return IPC_DEVICE_CTRL_NOT_READY;
    }
    return IPC_DEVICE_CTRL_ERROR;
}

static void pt_device_control_start_resume_locked(void);

static void pt_device_control_resume_timer(void *larg, void *rarg)
{
    (void)larg;
    (void)rarg;
    if (rtos_lock_mutex(&s_control.lock) != BK_OK) {
        return;
    }
    s_control.resume_pending = false;
    if (!s_control.manual_ptz_active) {
        pt_person_follow_set_manual_override(false);
        LOGI("manual PTZ cooldown expired, automatic follow resumed\r\n");
    }
    (void)rtos_unlock_mutex(&s_control.lock);
}

static void pt_device_control_start_resume_locked(void)
{
    bk_err_t ret;

    if (s_control.resume_timer_initialized) {
        ret = rtos_oneshot_reload_timer_ex(
            &s_control.resume_timer, PT_FOLLOW_RESUME_DELAY_MS,
            pt_device_control_resume_timer, NULL, NULL);
    } else {
        ret = rtos_init_oneshot_timer(
            &s_control.resume_timer, PT_FOLLOW_RESUME_DELAY_MS,
            pt_device_control_resume_timer, NULL, NULL);
        if (ret == BK_OK) {
            s_control.resume_timer_initialized = true;
            ret = rtos_start_oneshot_timer(&s_control.resume_timer);
        }
    }

    s_control.resume_pending = ret == BK_OK;
    if (ret == BK_OK) {
        LOGI("automatic follow will resume in %u ms\r\n",
             (unsigned int)PT_FOLLOW_RESUME_DELAY_MS);
    } else {
        LOGE("start follow resume timer failed: %d\r\n", ret);
    }
}

static void pt_device_control_duration_timer(void *larg, void *rarg)
{
    (void)larg;
    (void)rarg;
    if (rtos_lock_mutex(&s_control.lock) != BK_OK) {
        return;
    }
    if (s_control.manual_ptz_active) {
        s_control.manual_ptz_active = false;
        s_control.home_active = false;
        (void)pt_motor_stop();
        LOGI("manual PTZ stopped: duration expired\r\n");
        pt_device_control_start_resume_locked();
    }
    (void)rtos_unlock_mutex(&s_control.lock);
}

static void pt_device_control_motor_idle(void *user_data)
{
    (void)user_data;
    if (!s_control.initialized ||
        rtos_lock_mutex(&s_control.lock) != BK_OK) {
        return;
    }
    if (s_control.manual_ptz_active) {
        s_control.manual_ptz_active = false;
        if (s_control.duration_timer_initialized &&
            rtos_is_oneshot_timer_running(&s_control.duration_timer)) {
            (void)rtos_stop_oneshot_timer(&s_control.duration_timer);
        }
        LOGI("manual PTZ stopped: %s\r\n",
             s_control.home_active ? "home position reached" :
                                     "software limit reached");
        s_control.home_active = false;
        pt_device_control_start_resume_locked();
    }
    (void)rtos_unlock_mutex(&s_control.lock);
}

bk_err_t pt_device_control_set_smart_enabled(bool enabled)
{
    return pt_light_service_set_smart_enabled(enabled);
}

bk_err_t pt_device_control_get_smart_enabled(bool *enabled)
{
    return pt_light_service_get_smart_enabled(enabled);
}

bk_err_t pt_device_control_set_alarm_sound_enabled(bool enabled)
{
    return pt_monitor_service_set_alarm_sound_enabled(enabled);
}

bk_err_t pt_device_control_get_alarm_sound_enabled(bool *enabled)
{
    return pt_monitor_service_get_alarm_sound_enabled(enabled);
}

static ipc_device_ctrl_status_t pt_device_control_get_smart(bool *enabled)
{
    bk_err_t ret = pt_device_control_get_smart_enabled(enabled);

    LOGI("APP get SMART light: ret=%d enabled=%u\r\n",
         ret, enabled != NULL ? (unsigned int)*enabled : 0);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_set_smart(
    bool enabled, bool *final_enabled)
{
    bool current = false;
    bk_err_t ret;

    if (pt_device_control_get_smart_enabled(&current) == BK_OK &&
        current == enabled) {
        *final_enabled = current;
        LOGI("APP set SMART light: already %u\r\n",
             (unsigned int)current);
        return IPC_DEVICE_CTRL_ALREADY;
    }

    ret = pt_device_control_set_smart_enabled(enabled);
    if (ret == BK_OK) {
        ret = pt_device_control_get_smart_enabled(final_enabled);
    }
    LOGI("APP set SMART light: request=%u ret=%d final=%u\r\n",
         (unsigned int)enabled, ret,
         final_enabled != NULL ? (unsigned int)*final_enabled : 0);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_get_night_vision(
    ipc_night_vision_t *mode)
{
    pt_night_vision_t current = PT_NIGHT_VISION_AUTO;
    bk_err_t ret;

    if (mode == NULL) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    ret = pt_light_service_get_night_vision(&current);
    if (ret == BK_OK) {
        *mode = (ipc_night_vision_t)current;
    }
    LOGI("APP get night vision: ret=%d mode=%d\r\n", ret, (int)current);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_set_night_vision(
    ipc_night_vision_t mode, ipc_night_vision_t *final_mode)
{
    pt_night_vision_t current = PT_NIGHT_VISION_AUTO;
    bk_err_t ret;

    if (mode > IPC_NIGHT_VISION_OFF) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    if (pt_light_service_get_night_vision(&current) == BK_OK &&
        (ipc_night_vision_t)current == mode) {
        if (final_mode != NULL) {
            *final_mode = mode;
        }
        LOGI("APP set night vision: already %d\r\n", (int)mode);
        return IPC_DEVICE_CTRL_ALREADY;
    }

    ret = pt_light_service_set_night_vision((pt_night_vision_t)mode);
    if (ret == BK_OK) {
        ret = pt_light_service_get_night_vision(&current);
    }
    if (final_mode != NULL) {
        *final_mode = (ipc_night_vision_t)current;
    }
    LOGI("APP set night vision: request=%d ret=%d final=%d\r\n",
         (int)mode, ret, (int)current);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_get_osd(bool *enabled)
{
    if (enabled == NULL) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    *enabled = pt_settings_get_u8(PT_SLOT_OSD_ENABLE) != 0;
    LOGI("APP get osd: enabled=%u\r\n", (unsigned int)*enabled);
    return IPC_DEVICE_CTRL_OK;
}

static ipc_device_ctrl_status_t pt_device_control_set_osd(bool enabled,
                                                          bool *final_enabled)
{
    bool current = pt_settings_get_u8(PT_SLOT_OSD_ENABLE) != 0;
    bk_err_t ret;

    if (current == enabled) {
        if (final_enabled != NULL) {
            *final_enabled = current;
        }
        LOGI("APP set osd: already %u\r\n", (unsigned int)current);
        return IPC_DEVICE_CTRL_ALREADY;
    }

    ret = pt_settings_set_u8(PT_SLOT_OSD_ENABLE, enabled ? 1 : 0);
#if CONFIG_VIDEO_OSD
    if (ret == BK_OK) {
        video_osd_set_draw_enabled(enabled);
    }
#endif
    if (final_enabled != NULL) {
        *final_enabled = pt_settings_get_u8(PT_SLOT_OSD_ENABLE) != 0;
    }
    LOGI("APP set osd: request=%u ret=%d final=%u\r\n",
         (unsigned int)enabled, ret,
         final_enabled != NULL ? (unsigned int)*final_enabled : 0);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_get_flip(bool *enabled)
{
    if (enabled == NULL) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    *enabled = pt_settings_get_u8(PT_SLOT_FLIP_ENABLE) != 0;
    LOGI("APP get flip: enabled=%u\r\n", (unsigned int)*enabled);
    return IPC_DEVICE_CTRL_OK;
}

static ipc_device_ctrl_status_t pt_device_control_set_flip(bool enabled,
                                                           bool *final_enabled)
{
    bool current = pt_settings_get_u8(PT_SLOT_FLIP_ENABLE) != 0;
    bk_err_t ret;

    if (current == enabled) {
        if (final_enabled != NULL) {
            *final_enabled = current;
        }
        LOGI("APP set flip: already %u\r\n", (unsigned int)current);
        return IPC_DEVICE_CTRL_ALREADY;
    }

    ret = pt_settings_set_u8(PT_SLOT_FLIP_ENABLE, enabled ? 1 : 0);
    if (ret == BK_OK) {
        pt_hardware_service_view_flip_reload();
        /* Directions were just inverted: drop the follow window and stop. */
        pt_person_follow_stop();
    }
    if (final_enabled != NULL) {
        *final_enabled = pt_settings_get_u8(PT_SLOT_FLIP_ENABLE) != 0;
    }
    LOGI("APP set flip: request=%u ret=%d final=%u\r\n",
         (unsigned int)enabled, ret,
         final_enabled != NULL ? (unsigned int)*final_enabled : 0);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_get_anti_flicker(
    ipc_anti_flicker_t *mode)
{
    if (mode == NULL) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    *mode = (ipc_anti_flicker_t)pt_settings_get_u8(PT_SLOT_ANTI_FLICKER);
    LOGI("APP get anti-flicker: mode=%d\r\n", (int)*mode);
    return IPC_DEVICE_CTRL_OK;
}

static ipc_device_ctrl_status_t pt_device_control_set_anti_flicker(
    ipc_anti_flicker_t mode, ipc_anti_flicker_t *final_mode)
{
    ipc_anti_flicker_t current =
        (ipc_anti_flicker_t)pt_settings_get_u8(PT_SLOT_ANTI_FLICKER);
    bk_err_t ret;

    if (mode > IPC_ANTI_FLICKER_60HZ) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    if (current == mode) {
        if (final_mode != NULL) {
            *final_mode = current;
        }
        LOGI("APP set anti-flicker: already %d\r\n", (int)mode);
        return IPC_DEVICE_CTRL_ALREADY;
    }

    ret = pt_settings_set_u8(PT_SLOT_ANTI_FLICKER, (uint8_t)mode);
    if (ret == BK_OK) {
        ret = pt_hardware_service_anti_flicker_reload();
    }
    if (final_mode != NULL) {
        *final_mode = (ipc_anti_flicker_t)pt_settings_get_u8(PT_SLOT_ANTI_FLICKER);
    }
    LOGI("APP set anti-flicker: request=%d ret=%d final=%d\r\n",
         (int)mode, ret,
         final_mode != NULL ? (int)*final_mode : -1);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_get_alarm_sound(bool *enabled)
{
    bk_err_t ret = pt_device_control_get_alarm_sound_enabled(enabled);

    LOGI("APP get alarm sound: ret=%d enabled=%u\r\n",
         ret, enabled != NULL ? (unsigned int)*enabled : 0);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_set_alarm_sound(
    bool enabled, bool *final_enabled)
{
    bool current = false;
    bk_err_t ret;

    if (pt_device_control_get_alarm_sound_enabled(&current) == BK_OK &&
        current == enabled) {
        *final_enabled = current;
        LOGI("APP set alarm sound: already %u\r\n",
             (unsigned int)current);
        return IPC_DEVICE_CTRL_ALREADY;
    }

    ret = pt_device_control_set_alarm_sound_enabled(enabled);
    if (ret == BK_OK) {
        ret = pt_device_control_get_alarm_sound_enabled(final_enabled);
    }
    LOGI("APP set alarm sound: request=%u ret=%d final=%u\r\n",
         (unsigned int)enabled, ret,
         final_enabled != NULL ? (unsigned int)*final_enabled : 0);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_ptz_move(
    ipc_ptz_direction_t direction, uint8_t speed, uint16_t duration_ms)
{
    pt_motor_dir_t motor_direction;
    pt_motor_dir_t move_direction;
    pt_motor_pos_t pos;
    bool at_limit;
    bk_err_t ret;

    switch (direction) {
    case IPC_PTZ_DIR_UP:
        motor_direction = PT_MOTOR_DIR_UP;
        break;
    case IPC_PTZ_DIR_DOWN:
        motor_direction = PT_MOTOR_DIR_DOWN;
        break;
    case IPC_PTZ_DIR_LEFT:
        motor_direction = PT_MOTOR_DIR_LEFT;
        break;
    case IPC_PTZ_DIR_RIGHT:
        motor_direction = PT_MOTOR_DIR_RIGHT;
        break;
    default:
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    /* Screen direction -> physical direction (flip aware); limits stay
     * physical. */
    move_direction = pt_motor_view_dir(motor_direction);

    ret = pt_motor_get_pos(&pos);
    if (ret != BK_OK) {
        LOGW("APP PTZ MOVE rejected: motor not ready ret=%d\r\n", ret);
        return pt_device_control_status(ret);
    }
    at_limit = (move_direction == PT_MOTOR_DIR_UP &&
                pos.tilt >= PT_MOTOR_MAX_TILT_STEP) ||
               (move_direction == PT_MOTOR_DIR_DOWN && pos.tilt <= 0) ||
               (move_direction == PT_MOTOR_DIR_LEFT && pos.pan <= 0) ||
               (move_direction == PT_MOTOR_DIR_RIGHT &&
                pos.pan >= PT_MOTOR_MAX_PAN_STEP);

    if (rtos_lock_mutex(&s_control.lock) != BK_OK) {
        return IPC_DEVICE_CTRL_BUSY;
    }
    if (s_control.resume_timer_initialized &&
        rtos_is_oneshot_timer_running(&s_control.resume_timer)) {
        (void)rtos_stop_oneshot_timer(&s_control.resume_timer);
    }
    s_control.resume_pending = false;
    pt_person_follow_set_manual_override(true);
    s_control.home_active = false;

    if (at_limit) {
        s_control.manual_ptz_active = false;
        (void)pt_motor_stop();
        LOGI("APP PTZ MOVE already at software limit: direction=%u "
             "requested_speed=%u actual_speed=FIXED\r\n",
             direction, speed);
        pt_device_control_start_resume_locked();
        (void)rtos_unlock_mutex(&s_control.lock);
        return IPC_DEVICE_CTRL_ALREADY;
    }

    s_control.manual_ptz_active = true;
    ret = pt_motor_move(move_direction);
    if (ret == BK_OK) {
        if (s_control.duration_timer_initialized) {
            ret = rtos_oneshot_reload_timer_ex(
                &s_control.duration_timer, duration_ms,
                pt_device_control_duration_timer, NULL, NULL);
        } else {
            ret = rtos_init_oneshot_timer(
                &s_control.duration_timer, duration_ms,
                pt_device_control_duration_timer, NULL, NULL);
            if (ret == BK_OK) {
                s_control.duration_timer_initialized = true;
                ret = rtos_start_oneshot_timer(&s_control.duration_timer);
            }
        }
    }

    if (ret != BK_OK) {
        s_control.manual_ptz_active = false;
        (void)pt_motor_stop();
        pt_device_control_start_resume_locked();
        LOGE("APP PTZ MOVE failed: ret=%d\r\n", ret);
    } else {
        LOGI("APP PTZ MOVE: direction=%u requested_speed=%u "
             "actual_speed=FIXED duration=%u\r\n",
             direction, speed, duration_ms);
    }
    (void)rtos_unlock_mutex(&s_control.lock);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_ptz_home(void)
{
    pt_motor_pos_t pos;
    bk_err_t ret = pt_motor_get_pos(&pos);

    if (ret != BK_OK) {
        LOGW("APP PTZ HOME rejected: motor not ready ret=%d\r\n", ret);
        return pt_device_control_status(ret);
    }
    if (rtos_lock_mutex(&s_control.lock) != BK_OK) {
        return IPC_DEVICE_CTRL_BUSY;
    }

    if (s_control.duration_timer_initialized &&
        rtos_is_oneshot_timer_running(&s_control.duration_timer)) {
        (void)rtos_stop_oneshot_timer(&s_control.duration_timer);
    }
    if (s_control.resume_timer_initialized &&
        rtos_is_oneshot_timer_running(&s_control.resume_timer)) {
        (void)rtos_stop_oneshot_timer(&s_control.resume_timer);
    }
    s_control.resume_pending = false;
    pt_person_follow_set_manual_override(true);

    if (pos.pan == PT_MOTOR_DEFAULT_PAN_STEP &&
        pos.tilt == PT_MOTOR_DEFAULT_TILT_STEP) {
        s_control.manual_ptz_active = false;
        s_control.home_active = false;
        (void)pt_motor_stop();
        LOGI("APP PTZ HOME: already at home position\r\n");
        pt_device_control_start_resume_locked();
        (void)rtos_unlock_mutex(&s_control.lock);
        return IPC_DEVICE_CTRL_ALREADY;
    }

    s_control.manual_ptz_active = true;
    s_control.home_active = true;
    ret = pt_motor_go_pos(PT_MOTOR_DEFAULT_PAN_STEP,
                          PT_MOTOR_DEFAULT_TILT_STEP);
    if (ret != BK_OK) {
        s_control.manual_ptz_active = false;
        s_control.home_active = false;
        pt_device_control_start_resume_locked();
        LOGE("APP PTZ HOME failed: ret=%d\r\n", ret);
    } else {
        LOGI("APP PTZ HOME: pan=%d->%d tilt=%d->%d\r\n",
             pos.pan, PT_MOTOR_DEFAULT_PAN_STEP,
             pos.tilt, PT_MOTOR_DEFAULT_TILT_STEP);
    }
    (void)rtos_unlock_mutex(&s_control.lock);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_ptz_stop(void)
{
    bk_err_t ret;

    if (rtos_lock_mutex(&s_control.lock) != BK_OK) {
        return IPC_DEVICE_CTRL_BUSY;
    }
    if (!s_control.manual_ptz_active) {
        LOGI("APP PTZ STOP: already stopped\r\n");
        (void)rtos_unlock_mutex(&s_control.lock);
        return IPC_DEVICE_CTRL_ALREADY;
    }

    s_control.manual_ptz_active = false;
    s_control.home_active = false;
    if (s_control.duration_timer_initialized &&
        rtos_is_oneshot_timer_running(&s_control.duration_timer)) {
        (void)rtos_stop_oneshot_timer(&s_control.duration_timer);
    }
    ret = pt_motor_stop();
    LOGI("APP PTZ STOP: ret=%d\r\n", ret);
    pt_device_control_start_resume_locked();
    (void)rtos_unlock_mutex(&s_control.lock);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_get_follow(bool *enabled)
{
    if (enabled == NULL) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    *enabled = pt_person_follow_get_enabled();
    LOGI("APP get follow: enabled=%u\r\n", *enabled ? 1u : 0u);
    return IPC_DEVICE_CTRL_OK;
}

static ipc_device_ctrl_status_t pt_device_control_set_follow(bool enabled,
                                                             bool *final_enabled)
{
    bool current = pt_person_follow_get_enabled();

    if (current == enabled) {
        if (final_enabled != NULL) {
            *final_enabled = current;
        }
        LOGI("APP set follow: already %u\r\n", current ? 1u : 0u);
        return IPC_DEVICE_CTRL_ALREADY;
    }

    /* Stop the in-flight follow pulse immediately when disabled and clear the sampling
     * state; once re-enabled, samples accumulate again from the next frame. */
    pt_person_follow_set_enabled(enabled);
    (void)pt_settings_set_u8(PT_SLOT_FOLLOW_ENABLE, enabled ? 1 : 0);
    if (final_enabled != NULL) {
        *final_enabled = pt_person_follow_get_enabled();
    }
    LOGI("APP set follow: request=%u final=%u\r\n",
         enabled ? 1u : 0u,
         final_enabled != NULL ? (unsigned int)*final_enabled : 0u);
    return IPC_DEVICE_CTRL_OK;
}

static void pt_device_control_disconnected(void)
{
    /* Stop playback automatically on disconnect: raise abort first to interrupt
     * sending, then let the playback thread clean up, so the event thread never blocks. */
    pt_playback_service_stop();
    if (!s_control.initialized ||
        rtos_lock_mutex(&s_control.lock) != BK_OK) {
        return;
    }
    if (s_control.manual_ptz_active) {
        s_control.manual_ptz_active = false;
        s_control.home_active = false;
        if (s_control.duration_timer_initialized &&
            rtos_is_oneshot_timer_running(&s_control.duration_timer)) {
            (void)rtos_stop_oneshot_timer(&s_control.duration_timer);
        }
        (void)pt_motor_stop();
        LOGI("manual PTZ stopped: CMD disconnected\r\n");
        pt_device_control_start_resume_locked();
    }
    (void)rtos_unlock_mutex(&s_control.lock);
}

static void pt_device_control_format_progress_notify(uint8_t progress,
                                                       const char *status)
{
    cJSON *params = cJSON_CreateObject();

    if (params == NULL) {
        return;
    }
    cJSON_AddNumberToObject(params, "progress", (double)progress);
    cJSON_AddStringToObject(params, "status", status);
    (void)doorbell_jsonrpc_send_notify("doorbell.notify.storage.formatProgress",
                                       params);
}

static void pt_device_control_format_progress_cb(uint8_t progress, void *user_data)
{
    uint8_t *last_progress = (uint8_t *)user_data;

    if (last_progress != NULL) {
        *last_progress = progress;
    }
    pt_device_control_format_progress_notify(progress, "formatting");
}

static void pt_device_control_format_worker(void *arg)
{
    pt_sd_format_result_t result = PT_SD_FORMAT_ERR_STATE;
    uint8_t progress = 0U;
    bk_err_t ret;

    (void)arg;
    /* 任一等待期间都不持有 s_control.lock，避免与状态回调互相等待。 */
    pt_playback_service_set_format_gate(true);
    ret = pt_playback_service_stop();
    if (ret == BK_OK) {
        ret = pt_record_service_set_format_gate(true);
        if (ret == BK_OK) {
            result = pt_sd_storage_format_sync(
                    pt_device_control_format_progress_cb, &progress);
        }
        /* 停止失败时 gate 也可能已置位，必须无条件恢复。 */
        (void)pt_record_service_set_format_gate(false);
    } else {
        LOGE("format aborted: playback stop failed ret=%d\r\n", ret);
    }
    pt_playback_service_set_format_gate(false);

    LOGI("SD format finished result=%d\r\n", result);
    if (result == PT_SD_FORMAT_OK) {
        pt_device_control_format_progress_notify(100U, "done");
    } else {
        pt_device_control_format_progress_notify(progress, "failed");
    }
    if (rtos_lock_mutex(&s_control.lock) == BK_OK) {
        s_control.format_active = false;
        s_control.format_thread = NULL;
        (void)rtos_unlock_mutex(&s_control.lock);
    } else {
        s_control.format_active = false;
        s_control.format_thread = NULL;
    }
    rtos_delete_thread(NULL);
}

static const char *pt_device_control_storage_status_name(pt_sd_status_t status)
{
    switch (status) {
    case PT_SD_STATUS_ABSENT:
        return "absent";
    case PT_SD_STATUS_MOUNTING:
    case PT_SD_STATUS_FORMATTING:
        return "mounting";
    case PT_SD_STATUS_READY:
        return "ready";
    default:
        return "error";
    }
}

static void pt_device_control_storage_get_info(void *params, void *id)
{
    cJSON *json_id = (cJSON *)id;
    pt_sd_storage_info_t info;
    cJSON *result;

    (void)params;
    if (pt_sd_storage_get_info(&info) != BK_OK) {
        (void)doorbell_rpc_send_ctrl_status(json_id, IPC_DEVICE_CTRL_ERROR, NULL);
        return;
    }
    result = cJSON_CreateObject();
    if (result == NULL) {
        (void)doorbell_rpc_send_error(json_id, DB_RPC_ERR_INTERNAL, "no mem", NULL);
        return;
    }
    cJSON_AddStringToObject(result, "status",
                            pt_device_control_storage_status_name(info.status));
    cJSON_AddNumberToObject(result, "totalKB", (double)info.total_kb);
    cJSON_AddNumberToObject(result, "usedKB", (double)info.used_kb);
    cJSON_AddNumberToObject(result, "freeKB", (double)info.free_kb);
    cJSON_AddBoolToObject(result, "formatting", info.formatting);
    cJSON_AddNumberToObject(result, "progress", (double)info.progress);
    (void)doorbell_rpc_send_result(json_id, result);
}

static void pt_device_control_storage_format(void *params, void *id)
{
    cJSON *json_id = (cJSON *)id;
    cJSON *result;
    bk_err_t ret;

    (void)params;
    result = cJSON_CreateObject();
    if (result == NULL) {
        (void)doorbell_rpc_send_error(json_id, DB_RPC_ERR_INTERNAL, "no mem", NULL);
        return;
    }
    cJSON_AddBoolToObject(result, "accepted", true);

    if (rtos_lock_mutex(&s_control.lock) != BK_OK) {
        cJSON_Delete(result);
        (void)doorbell_rpc_send_ctrl_status(json_id, IPC_DEVICE_CTRL_ERROR, NULL);
        return;
    }
    if (s_control.format_active) {
        (void)rtos_unlock_mutex(&s_control.lock);
        cJSON_Delete(result);
        (void)doorbell_rpc_send_ctrl_status(json_id, IPC_DEVICE_CTRL_BUSY, NULL);
        return;
    }
    if (pt_sd_storage_get_status() != PT_SD_STATUS_READY) {
        (void)rtos_unlock_mutex(&s_control.lock);
        cJSON_Delete(result);
        (void)doorbell_rpc_send_ctrl_status(json_id, IPC_DEVICE_CTRL_NOT_READY, NULL);
        return;
    }
    s_control.format_active = true;
    ret = rtos_create_thread(&s_control.format_thread,
                             BEKEN_DEFAULT_WORKER_PRIORITY,
                             "pt_fmt",
                             pt_device_control_format_worker,
                             PT_FORMAT_THREAD_STACK,
                             NULL);
    if (ret != BK_OK) {
        s_control.format_active = false;
        s_control.format_thread = NULL;
    }
    (void)rtos_unlock_mutex(&s_control.lock);

    if (ret != BK_OK) {
        LOGE("create format worker failed ret=%d\r\n", ret);
        cJSON_Delete(result);
        (void)doorbell_rpc_send_ctrl_status(json_id, IPC_DEVICE_CTRL_ERROR, NULL);
        return;
    }
    (void)doorbell_rpc_send_result(json_id, result);
}

static void pt_device_control_reboot_timeout(void *larg, void *rarg)
{
    (void)larg;
    (void)rarg;
    bk_reboot();
}

static void pt_device_control_reboot_worker(void *arg)
{
    const char *service_name;
    bk_err_t ret;

    (void)arg;
    ret = rtos_oneshot_reload_timer_ex(
        &s_control.reboot_timer, PT_REBOOT_TIMEOUT_MS,
        pt_device_control_reboot_timeout, NULL, NULL);
    if (ret == BK_OK) {
        ret = rtos_start_oneshot_timer(&s_control.reboot_timer);
    }
    if (ret != BK_OK) {
        LOGE("start reboot watchdog failed ret=%d\r\n", ret);
        bk_reboot();
    }

    /* 给 CTRL 应答留出发送时间，看门狗预算同时覆盖该延迟。 */
    rtos_delay_milliseconds(PT_REBOOT_RESPONSE_DELAY_MS);
    (void)doorbell_video_transfer_turn_off();
    pt_playback_service_set_format_gate(true);
    (void)pt_playback_service_stop();
    (void)pt_record_service_set_format_gate(true);
    (void)prompt_tone_stop();
    (void)doorbell_audio_turn_off();

    service_name = ntwk_trans_get_service_name();
    if (service_name != NULL) {
        (void)doorbell_bk_network_transfer_deinit((char *)service_name);
    }

    (void)rtos_stop_oneshot_timer(&s_control.reboot_timer);
    LOGI("graceful shutdown complete, reboot\r\n");
    bk_reboot();
    rtos_delete_thread(NULL);
}

static void pt_device_control_reboot(void *params, void *id)
{
    cJSON *json_id = (cJSON *)id;
    cJSON *result;
    bk_err_t ret;

    (void)params;
    result = cJSON_CreateObject();
    if (result == NULL) {
        (void)doorbell_rpc_send_error(json_id, DB_RPC_ERR_INTERNAL, "no mem", NULL);
        return;
    }
    cJSON_AddBoolToObject(result, "accepted", true);

    if (rtos_lock_mutex(&s_control.lock) != BK_OK) {
        cJSON_Delete(result);
        (void)doorbell_rpc_send_ctrl_status(json_id, IPC_DEVICE_CTRL_ERROR, NULL);
        return;
    }
    if (s_control.reboot_pending) {
        (void)rtos_unlock_mutex(&s_control.lock);
        cJSON_Delete(result);
        (void)doorbell_rpc_send_ctrl_status(json_id, IPC_DEVICE_CTRL_BUSY, NULL);
        return;
    }
    if (!s_control.reboot_timer_initialized) {
        ret = rtos_init_oneshot_timer(
            &s_control.reboot_timer, PT_REBOOT_RESPONSE_DELAY_MS,
            pt_device_control_reboot_timeout, NULL, NULL);
        if (ret != BK_OK) {
            (void)rtos_unlock_mutex(&s_control.lock);
            cJSON_Delete(result);
            (void)doorbell_rpc_send_ctrl_status(json_id, IPC_DEVICE_CTRL_ERROR, NULL);
            return;
        }
        s_control.reboot_timer_initialized = true;
    }
    s_control.reboot_pending = true;
    (void)rtos_unlock_mutex(&s_control.lock);

    /* 必须先应答，再异步关闭网络，禁止在 RPC 调用栈直接重启。 */
    (void)doorbell_rpc_send_result(json_id, result);
    ret = rtos_create_thread(&s_control.reboot_thread,
                             BEKEN_DEFAULT_WORKER_PRIORITY,
                             "pt_reboot",
                             pt_device_control_reboot_worker,
                             PT_REBOOT_THREAD_STACK,
                             NULL);
    if (ret != BK_OK) {
        LOGE("create reboot worker failed ret=%d, use timer fallback\r\n", ret);
        ret = rtos_start_oneshot_timer(&s_control.reboot_timer);
        if (ret != BK_OK) {
            LOGE("start reboot fallback timer failed ret=%d\r\n", ret);
        }
    }
}

static const ipc_device_control_ops_t s_ipc_control_ops = {
    .get_smart_light = pt_device_control_get_smart,
    .set_smart_light = pt_device_control_set_smart,
    .get_night_vision = pt_device_control_get_night_vision,
    .set_night_vision = pt_device_control_set_night_vision,
    .get_osd = pt_device_control_get_osd,
    .set_osd = pt_device_control_set_osd,
    .get_flip = pt_device_control_get_flip,
    .set_flip = pt_device_control_set_flip,
    .get_anti_flicker = pt_device_control_get_anti_flicker,
    .set_anti_flicker = pt_device_control_set_anti_flicker,
    .ptz_move = pt_device_control_ptz_move,
    .ptz_stop = pt_device_control_ptz_stop,
    .ptz_home = pt_device_control_ptz_home,
    .get_follow = pt_device_control_get_follow,
    .set_follow = pt_device_control_set_follow,
    .get_alarm_sound = pt_device_control_get_alarm_sound,
    .set_alarm_sound = pt_device_control_set_alarm_sound,
    .get_record_mode = pt_record_service_get_mode,
    .set_record_mode = pt_record_service_set_mode,
    .cmd_disconnected = pt_device_control_disconnected,
    .playback_query_days = pt_playback_service_cmd_query_days,
    .playback_query_range = pt_playback_service_cmd_query_range,
    .playback_start = pt_playback_service_cmd_start,
    .playback_seek = pt_playback_service_cmd_seek,
    .playback_set_speed = pt_playback_service_cmd_set_speed,
    .playback_set_audio = pt_playback_service_cmd_set_audio,
    .playback_pause = pt_playback_service_cmd_pause,
    .playback_resume = pt_playback_service_cmd_resume,
    .playback_stop = pt_playback_service_cmd_stop,
    .playback_get_status = pt_playback_service_cmd_get_status,
    .playback_active = pt_playback_service_is_active,
    .storage_get_info = pt_device_control_storage_get_info,
    .storage_format = pt_device_control_storage_format,
    .device_reboot = pt_device_control_reboot,
};

bk_err_t pt_device_control_init(void)
{
    bk_err_t ret;

    if (s_control.initialized) {
        return BK_OK;
    }
    ret = rtos_init_mutex(&s_control.lock);
    if (ret != BK_OK) {
        return ret;
    }
    s_control.initialized = true;
    ret = pt_playback_service_init();
    if (ret != BK_OK) {
        s_control.initialized = false;
        (void)rtos_deinit_mutex(&s_control.lock);
        return ret;
    }
    pt_motor_register_idle_callback(pt_device_control_motor_idle, NULL);
    ret = ipc_device_control_register(&s_ipc_control_ops);
    if (ret != BK_OK) {
        (void)pt_playback_service_deinit();
        s_control.initialized = false;
        (void)rtos_deinit_mutex(&s_control.lock);
        return ret;
    }
    /* Capability table registration failure is only logged and does not block startup;
     * if the callback is unregistered, lanPreviewReady sends only the original fields. */
    (void)pt_capabilities_register();
    /* Follow switch is restored from the persisted config (default off); the other
     * switches are restored by their own services during init */
    pt_person_follow_set_enabled(pt_settings_get_u8(PT_SLOT_FOLLOW_ENABLE) != 0);
#if CONFIG_VIDEO_OSD
    /* Latch the watermark setting before the camera comes up. */
    video_osd_set_draw_enabled(pt_settings_get_u8(PT_SLOT_OSD_ENABLE) != 0);
#endif
    LOGI("device control ready; SMART=off alarm=off speed=fixed\r\n");
    return BK_OK;
}
