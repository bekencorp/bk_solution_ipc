#include "pt_device_control.h"

#include <components/log.h>
#include <os/os.h>

#include "ipc_device_control.h"
#include "pt_light_service.h"
#include "pt_monitor_service.h"
#include "pt_motor.h"
#include "pt_person_follow.h"
#if CONFIG_PTZ_CAMERA_3DNR_SUPPORT
#include "pt_3dnr_bringup.h"
#endif
#include "pt_playback_service.h"
#include "pt_record_service.h"

#define TAG "pt_ctrl"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define PT_FOLLOW_RESUME_DELAY_MS (10000u)

typedef struct {
    bool initialized;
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
    bool person_enabled = false;

    (void)larg;
    (void)rarg;
    if (rtos_lock_mutex(&s_control.lock) != BK_OK) {
        return;
    }
    s_control.resume_pending = false;
    if (!s_control.manual_ptz_active &&
        pt_monitor_service_get_person_enabled(&person_enabled) == BK_OK &&
        person_enabled) {
        pt_person_follow_set_manual_override(false);
        LOGI("manual PTZ cooldown expired, automatic follow resumed\r\n");
    } else if (!s_control.manual_ptz_active) {
        pt_person_follow_set_manual_override(false);
    }
    (void)rtos_unlock_mutex(&s_control.lock);
}

static void pt_device_control_start_resume_locked(void)
{
    bool person_enabled = false;
    bk_err_t ret;

    if (pt_monitor_service_get_person_enabled(&person_enabled) != BK_OK ||
        !person_enabled) {
        s_control.resume_pending = false;
        pt_person_follow_set_manual_override(false);
        return;
    }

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

bk_err_t pt_device_control_set_person_enabled(bool enabled)
{
    bk_err_t ret = pt_monitor_service_set_person_enabled(enabled);

    if (ret != BK_OK || !s_control.initialized) {
        return ret;
    }

    if (rtos_lock_mutex(&s_control.lock) != BK_OK) {
        return BK_FAIL;
    }
    if (!enabled) {
        if (s_control.resume_timer_initialized &&
            rtos_is_oneshot_timer_running(&s_control.resume_timer)) {
            (void)rtos_stop_oneshot_timer(&s_control.resume_timer);
        }
        s_control.resume_pending = false;
        if (!s_control.manual_ptz_active) {
            pt_person_follow_set_manual_override(false);
        }
    } else if (!s_control.manual_ptz_active && !s_control.resume_pending) {
        pt_person_follow_set_manual_override(false);
    }
    (void)rtos_unlock_mutex(&s_control.lock);
    return BK_OK;
}

bk_err_t pt_device_control_get_person_enabled(bool *enabled)
{
    return pt_monitor_service_get_person_enabled(enabled);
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

static ipc_device_ctrl_status_t pt_device_control_get_person(bool *enabled)
{
    bk_err_t ret = pt_device_control_get_person_enabled(enabled);

    LOGI("APP get human detection: ret=%d enabled=%u\r\n",
         ret, enabled != NULL ? (unsigned int)*enabled : 0);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_set_person(
    bool enabled, bool *final_enabled)
{
    bool current = false;
    bk_err_t ret;

    if (pt_device_control_get_person_enabled(&current) == BK_OK &&
        current == enabled) {
        *final_enabled = current;
        LOGI("APP set human detection: already %u\r\n",
             (unsigned int)current);
        return IPC_DEVICE_CTRL_ALREADY;
    }

    ret = pt_device_control_set_person_enabled(enabled);
    if (ret == BK_OK) {
        ret = pt_device_control_get_person_enabled(final_enabled);
    }
    LOGI("APP set human detection: request=%u ret=%d final=%u\r\n",
         (unsigned int)enabled, ret,
         final_enabled != NULL ? (unsigned int)*final_enabled : 0);
    return pt_device_control_status(ret);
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

    ret = pt_motor_get_pos(&pos);
    if (ret != BK_OK) {
        LOGW("APP PTZ MOVE rejected: motor not ready ret=%d\r\n", ret);
        return pt_device_control_status(ret);
    }
    at_limit = (direction == IPC_PTZ_DIR_UP &&
                pos.tilt >= PT_MOTOR_MAX_TILT_STEP) ||
               (direction == IPC_PTZ_DIR_DOWN && pos.tilt <= 0) ||
               (direction == IPC_PTZ_DIR_LEFT && pos.pan <= 0) ||
               (direction == IPC_PTZ_DIR_RIGHT &&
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
    ret = pt_motor_move(motor_direction);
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

static ipc_device_ctrl_status_t pt_device_control_get_3dnr(bool *enabled)
{
#if CONFIG_PTZ_CAMERA_3DNR_SUPPORT
    if (enabled == NULL) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    *enabled = pt_3dnr_mode_enabled();
    return IPC_DEVICE_CTRL_OK;
#else
    (void)enabled;
    return IPC_DEVICE_CTRL_UNSUPPORTED;
#endif
}

static ipc_device_ctrl_status_t pt_device_control_set_3dnr(bool enabled,
                                                           bool *final_enabled)
{
#if CONFIG_PTZ_CAMERA_3DNR_SUPPORT
    /* Session-level setting: only the RAM flag is touched here, so a running
     * preview keeps the pipeline it was started with and the new pipeline is
     * built at the next camera turn-on. Like the other APK settings this is
     * RAM-only and resets to disabled on reboot. */
    pt_3dnr_mode_set(enabled);
    if (final_enabled != NULL) {
        *final_enabled = pt_3dnr_mode_enabled();
    }
    LOGI("APP SET 3DNR: enabled=%d (effective at next camera session)\r\n",
         pt_3dnr_mode_enabled() ? 1 : 0);
    return IPC_DEVICE_CTRL_OK;
#else
    (void)enabled;
    (void)final_enabled;
    return IPC_DEVICE_CTRL_UNSUPPORTED;
#endif
}

static void pt_device_control_disconnected(void)
{
    /* 断连时自动停止回放：先置 abort 打断发送，再由
     * 回放线程自行收尾，避免在事件线程内长时间阻塞。 */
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

static const ipc_device_control_ops_t s_ipc_control_ops = {
    .get_human_detection = pt_device_control_get_person,
    .set_human_detection = pt_device_control_set_person,
    .get_smart_light = pt_device_control_get_smart,
    .set_smart_light = pt_device_control_set_smart,
    .ptz_move = pt_device_control_ptz_move,
    .ptz_stop = pt_device_control_ptz_stop,
    .ptz_home = pt_device_control_ptz_home,
    .get_alarm_sound = pt_device_control_get_alarm_sound,
    .set_alarm_sound = pt_device_control_set_alarm_sound,
    .get_3dnr = pt_device_control_get_3dnr,
    .set_3dnr = pt_device_control_set_3dnr,
    .get_record_mode = pt_record_service_get_mode,
    .set_record_mode = pt_record_service_set_mode,
    .cmd_disconnected = pt_device_control_disconnected,
    .playback_query_days = pt_playback_service_cmd_query_days,
    .playback_query_range = pt_playback_service_cmd_query_range,
    .playback_start = pt_playback_service_cmd_start,
    .playback_seek = pt_playback_service_cmd_seek,
    .playback_pause = pt_playback_service_cmd_pause,
    .playback_resume = pt_playback_service_cmd_resume,
    .playback_stop = pt_playback_service_cmd_stop,
    .playback_get_status = pt_playback_service_cmd_get_status,
    .playback_active = pt_playback_service_is_active,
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
    LOGI("device control ready; human=off SMART=off alarm=off speed=fixed\r\n");
    return BK_OK;
}
