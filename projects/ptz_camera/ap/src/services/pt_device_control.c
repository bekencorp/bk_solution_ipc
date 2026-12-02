#include "pt_device_control.h"

#include <components/log.h>
#include <components/system.h>
#include <driver/flash.h>
#include <driver/flash_partition.h>
#include <os/mem.h>
#include <os/os.h>

#include "doorbell_audio_device.h"
#include "doorbell_devices.h"
#include "doorbell_jsonrpc.h"
#include "doorbell_network_transfer.h"
#if defined(CONFIG_INTEGRATION_DOORBELL)
#include "audio_frame_pump.h"
#endif
#include "device_cloud.h"
#include "ipc_device_control.h"
#include "network_transfer.h"
#include "prompt_tone.h"
#include "audio_output.h"
#include "pt_download_service.h"
#include "pt_hardware_service.h"
#include "pt_light_service.h"
#include "pt_monitor_service.h"
#include "pt_motor.h"
#include "pt_person_follow.h"
#include "pt_playback_service.h"
#include "pt_privacy_service.h"
#include "pt_ptz_session.h"
#include "pt_record_service.h"
#include "pt_sd_storage_service.h"
#include "pt_settings.h"
#include "pt_siren.h"
#include "pt_sound_service.h"
#include "pt_state_store.h"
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
/* Factory reset also finalizes the clip and sweeps the ENV area, so it needs a
 * larger watchdog budget than the plain reboot. */
#define PT_FACTORY_RESET_TIMEOUT_MS  (20000U)
/* Give the async log queue time to drain before the reset cuts the UART. */
#define PT_REBOOT_LOG_FLUSH_DELAY_MS (200U)

/* Why the reboot worker was spawned. */
typedef enum {
    PT_REBOOT_MODE_PLAIN = 0,
    PT_REBOOT_MODE_FACTORY_RESET,
    PT_REBOOT_MODE_UNBIND,
} pt_reboot_mode_t;

typedef struct {
    bool initialized;
    bool format_active;
    beken_thread_t format_thread;
    pt_device_control_format_done_cb_t format_done;
    void *format_done_user;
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
static bool pt_device_control_motion_blocked(void);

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
        pt_ptz_session_manual_end();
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
        pt_ptz_session_manual_end();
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

bk_err_t pt_device_control_set_motion_enabled(bool enabled)
{
    return pt_monitor_service_set_motion_enabled(enabled);
}

bk_err_t pt_device_control_get_motion_enabled(bool *enabled)
{
    return pt_monitor_service_get_motion_enabled(enabled);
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

/* The light service only lives while the pipeline runs; fall back to the
 * persisted value so config reads stay valid in privacy mode. */
static pt_night_vision_t pt_device_control_night_vision_current(void)
{
    pt_night_vision_t mode = PT_NIGHT_VISION_AUTO;

    if (pt_light_service_get_night_vision(&mode) != BK_OK) {
        mode = (pt_night_vision_t)pt_settings_get_u8(PT_SLOT_NIGHT_VISION);
        if (mode > PT_NIGHT_VISION_OFF) {
            mode = PT_NIGHT_VISION_AUTO;
        }
    }
    return mode;
}

static ipc_device_ctrl_status_t pt_device_control_get_night_vision(
    ipc_night_vision_t *mode)
{
    if (mode == NULL) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    *mode = (ipc_night_vision_t)pt_device_control_night_vision_current();
    LOGI("APP get night vision: mode=%d\r\n", (int)*mode);
    return IPC_DEVICE_CTRL_OK;
}

static ipc_device_ctrl_status_t pt_device_control_set_night_vision(
    ipc_night_vision_t mode, ipc_night_vision_t *final_mode)
{
    pt_night_vision_t current;
    bk_err_t ret;

    if (mode > IPC_NIGHT_VISION_OFF) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    current = pt_device_control_night_vision_current();
    if ((ipc_night_vision_t)current == mode) {
        if (final_mode != NULL) {
            *final_mode = mode;
        }
        LOGI("APP set night vision: already %d\r\n", (int)mode);
        return IPC_DEVICE_CTRL_ALREADY;
    }

    ret = pt_light_service_set_night_vision((pt_night_vision_t)mode);
    if (ret != BK_OK && !pt_hardware_service_camera_is_on()) {
        /* Pipeline stopped (for example privacy): keep the preference and
         * apply it on the next turn-on. A failure while running is real. */
        ret = pt_settings_set_u8(PT_SLOT_NIGHT_VISION, (uint8_t)mode);
    }
    if (final_mode != NULL) {
        *final_mode = (ipc_night_vision_t)
            pt_device_control_night_vision_current();
    }
    LOGI("APP set night vision: request=%d ret=%d final=%d\r\n",
         (int)mode, ret, final_mode != NULL ? (int)*final_mode : -1);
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

static ipc_device_ctrl_status_t pt_device_control_get_flip(ipc_image_flip_t *mode)
{
    if (mode == NULL) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    *mode = (ipc_image_flip_t)pt_view_mode_from_u8(
        pt_settings_get_u8(PT_SLOT_FLIP_ENABLE));
    LOGI("APP get flip: mode=%d\r\n", (int)*mode);
    return IPC_DEVICE_CTRL_OK;
}

static ipc_device_ctrl_status_t pt_device_control_set_flip(
    ipc_image_flip_t mode, ipc_image_flip_t *final_mode)
{
    ipc_image_flip_t current = (ipc_image_flip_t)pt_view_mode_from_u8(
        pt_settings_get_u8(PT_SLOT_FLIP_ENABLE));
    bk_err_t ret;

    if ((uint32_t)mode > (uint32_t)IPC_IMAGE_FLIP_MIRROR) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    if (current == mode) {
        if (final_mode != NULL) {
            *final_mode = current;
        }
        LOGI("APP set flip: already %d\r\n", (int)current);
        return IPC_DEVICE_CTRL_ALREADY;
    }

    /* Remapping directions while a motor owner is moving would corrupt the
     * in-flight step sequence. Privacy already stopped the mechanism, and the
     * new mapping is applied on the next pipeline start, so it stays writable. */
    if (!pt_device_control_motion_blocked() && !pt_ptz_session_can_follow()) {
        LOGW("APP set flip rejected: PTZ busy\r\n");
        return IPC_DEVICE_CTRL_BUSY;
    }

    ret = pt_settings_set_u8(PT_SLOT_FLIP_ENABLE, (uint8_t)mode);
    if (ret == BK_OK) {
        pt_hardware_service_view_flip_reload();
        /* Image orientation changed: drop the follow window and stop. */
        pt_person_follow_stop();
    }
    if (final_mode != NULL) {
        *final_mode = (ipc_image_flip_t)pt_view_mode_from_u8(
            pt_settings_get_u8(PT_SLOT_FLIP_ENABLE));
    }
    LOGI("APP set flip: request=%d ret=%d final=%d\r\n",
         (int)mode, ret, final_mode != NULL ? (int)*final_mode : -1);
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

static ipc_device_ctrl_status_t pt_device_control_get_privacy(bool *enabled)
{
    if (enabled == NULL) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    *enabled = pt_privacy_service_is_enabled();
    LOGI("APP get privacy: enabled=%u\r\n", (unsigned int)*enabled);
    return IPC_DEVICE_CTRL_OK;
}

static ipc_device_ctrl_status_t pt_device_control_set_privacy(
    bool enabled, bool *final_enabled)
{
    bk_err_t ret;

    if (enabled && pt_playback_service_is_active()) {
        /* Playback owns the video channel and is not available in privacy. */
        pt_playback_service_stop();
    }
    if (enabled) {
        /* Download is a video-channel session; stop it before privacy takes over. */
        pt_download_service_stop();
    }

    ret = pt_privacy_service_set(enabled);
    if (final_enabled != NULL) {
        *final_enabled = pt_privacy_service_is_enabled();
    }
    LOGI("APP set privacy: request=%u ret=%d final=%u\r\n",
         (unsigned int)enabled, ret,
         final_enabled != NULL ? (unsigned int)*final_enabled : 0);
    return pt_device_control_status(ret);
}

/* Privacy keeps the mechanism idle: motion commands are accepted but not
 * executed, while PTZ stop always stays available. During entering/exiting or
 * after a failed transition the pipeline is not trustworthy either. */
static bool pt_device_control_motion_blocked(void)
{
    return pt_privacy_service_is_active();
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

static ipc_device_ctrl_status_t pt_device_control_get_siren(bool *enabled)
{
    bool on = false;
    bk_err_t ret = pt_siren_get(&on);

    if (ret == BK_OK && enabled != NULL) {
        *enabled = on;
    }
    LOGI("APP get siren: ret=%d on=%u\r\n", ret, on ? 1u : 0u);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_set_siren(
    bool enabled, bool *final_enabled)
{
    bk_err_t ret = pt_siren_set(enabled);

    if (ret == BK_OK) {
        (void)pt_siren_get(final_enabled);
    }
    LOGI("APP set siren: request=%u ret=%d final=%u\r\n",
         (unsigned int)enabled, ret,
         (final_enabled != NULL && *final_enabled) ? 1u : 0u);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_get_speaker_volume(
    uint8_t *volume)
{
    if (volume == NULL) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    *volume = audio_output_get_volume();
    LOGI("APP get speaker volume: %u\r\n", (unsigned int)*volume);
    return IPC_DEVICE_CTRL_OK;
}

static ipc_device_ctrl_status_t pt_device_control_set_speaker_volume(
    uint8_t volume, uint8_t *final_volume)
{
    bk_err_t ret;

    if (volume > 100U) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    ret = audio_output_set_volume(volume);
    if (ret == BK_OK) {
        (void)pt_settings_set_u8(PT_SLOT_SPEAKER_VOLUME, volume);
    }
    if (final_volume != NULL) {
        *final_volume = audio_output_get_volume();
    }
    LOGI("APP set speaker volume: request=%u ret=%d final=%u\r\n",
         (unsigned int)volume, ret,
         final_volume != NULL ? (unsigned int)*final_volume : 0);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_get_sound_detection(
    bool *enabled)
{
    bk_err_t ret = pt_sound_service_get_enabled(enabled);

    if (ret != BK_OK) {
        return pt_device_control_status(ret);
    }
    LOGI("APP get sound detection: %u\r\n", enabled != NULL && *enabled ? 1U : 0U);
    return IPC_DEVICE_CTRL_OK;
}

static ipc_device_ctrl_status_t pt_device_control_set_sound_detection(
    bool enabled, bool *final_enabled)
{
    bool current = false;
    bk_err_t ret;

    if (pt_sound_service_get_enabled(&current) == BK_OK && current == enabled) {
        if (final_enabled != NULL) {
            *final_enabled = current;
        }
        LOGI("APP set sound detection: already %u\r\n",
             current ? 1U : 0U);
        return IPC_DEVICE_CTRL_ALREADY;
    }

    ret = pt_sound_service_set_enabled(enabled, final_enabled);
    LOGI("APP set sound detection: request=%u ret=%d\r\n",
         enabled ? 1U : 0U, ret);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_get_sound_sensitivity(
    uint8_t *level)
{
    bk_err_t ret = pt_sound_service_get_sensitivity(level);

    if (ret != BK_OK) {
        return pt_device_control_status(ret);
    }
    LOGI("APP get sound sensitivity: %u\r\n", (unsigned int)*level);
    return IPC_DEVICE_CTRL_OK;
}

static ipc_device_ctrl_status_t pt_device_control_set_sound_sensitivity(
    uint8_t level, uint8_t *final_level)
{
    uint8_t current = 0;
    bk_err_t ret;

    if (pt_sound_service_get_sensitivity(&current) == BK_OK &&
        current == level) {
        if (final_level != NULL) {
            *final_level = current;
        }
        LOGI("APP set sound sensitivity: already %u\r\n",
             (unsigned int)current);
        return IPC_DEVICE_CTRL_ALREADY;
    }

    ret = pt_sound_service_set_sensitivity(level, final_level);
    LOGI("APP set sound sensitivity: request=%u ret=%d\r\n",
         (unsigned int)level, ret);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_get_motion(bool *enabled)
{
    bk_err_t ret = pt_device_control_get_motion_enabled(enabled);

    LOGI("APP get motion detection: ret=%d enabled=%u\r\n",
         ret, enabled != NULL ? (unsigned int)*enabled : 0);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_set_motion(
    bool enabled, bool *final_enabled)
{
    bool current = false;
    bk_err_t ret;

    if (pt_device_control_get_motion_enabled(&current) == BK_OK &&
        current == enabled) {
        if (final_enabled != NULL) {
            *final_enabled = current;
        }
        LOGI("APP set motion detection: already %u\r\n",
             (unsigned int)current);
        return IPC_DEVICE_CTRL_ALREADY;
    }

    ret = pt_device_control_set_motion_enabled(enabled);
    if (ret == BK_OK && final_enabled != NULL) {
        ret = pt_device_control_get_motion_enabled(final_enabled);
    }
    LOGI("APP set motion detection: request=%u ret=%d final=%u\r\n",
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

    if (pt_device_control_motion_blocked()) {
        LOGI("APP PTZ MOVE rejected: privacy mode\r\n");
        return IPC_DEVICE_CTRL_PRIVACY;
    }

    /* Manual PTZ is a session owner: anything else holding the mechanism is
     * answered BUSY instead of being preempted. */
    if (pt_ptz_session_manual_begin() != BK_OK) {
        LOGW("APP PTZ MOVE rejected: busy\r\n");
        return IPC_DEVICE_CTRL_BUSY;
    }

    ret = pt_motor_get_pos(&pos);
    if (ret != BK_OK) {
        LOGW("APP PTZ MOVE rejected: motor not ready ret=%d\r\n", ret);
        pt_ptz_session_manual_end();
        return pt_device_control_status(ret);
    }
    at_limit = (move_direction == PT_MOTOR_DIR_UP &&
                pos.tilt >= PT_MOTOR_MAX_TILT_STEP) ||
               (move_direction == PT_MOTOR_DIR_DOWN && pos.tilt <= 0) ||
               (move_direction == PT_MOTOR_DIR_LEFT && pos.pan <= 0) ||
               (move_direction == PT_MOTOR_DIR_RIGHT &&
                pos.pan >= PT_MOTOR_MAX_PAN_STEP);

    if (rtos_lock_mutex(&s_control.lock) != BK_OK) {
        pt_ptz_session_manual_end();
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
        pt_ptz_session_manual_end();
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
        (void)rtos_unlock_mutex(&s_control.lock);
        pt_ptz_session_manual_end();
        return pt_device_control_status(ret);
    }

    LOGI("APP PTZ MOVE: direction=%u requested_speed=%u "
         "actual_speed=FIXED duration=%u\r\n",
         direction, speed, duration_ms);
    (void)rtos_unlock_mutex(&s_control.lock);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_ptz_home(void)
{
    pt_motor_pos_t pos;
    bk_err_t ret;

    if (pt_device_control_motion_blocked()) {
        LOGI("APP PTZ HOME rejected: privacy mode\r\n");
        return IPC_DEVICE_CTRL_PRIVACY;
    }

    /* Home is a manual move: same session owner and the same BUSY answer. */
    if (pt_ptz_session_manual_begin() != BK_OK) {
        LOGW("APP PTZ HOME rejected: busy\r\n");
        return IPC_DEVICE_CTRL_BUSY;
    }

    ret = pt_motor_get_pos(&pos);
    if (ret != BK_OK) {
        LOGW("APP PTZ HOME rejected: motor not ready ret=%d\r\n", ret);
        pt_ptz_session_manual_end();
        return pt_device_control_status(ret);
    }
    if (rtos_lock_mutex(&s_control.lock) != BK_OK) {
        pt_ptz_session_manual_end();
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
        pt_ptz_session_manual_end();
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

    /* On success the session is released by the motor-idle callback. */
    if (ret != BK_OK) {
        pt_ptz_session_manual_end();
    }
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_ptz_stop(void)
{
    bk_err_t ret;

    /* Preset / cruise / calibration own the mechanism: a stop from the APP must
     * not silently abort the running sequence. */
    if (pt_ptz_session_is_busy()) {
        LOGW("APP PTZ STOP rejected: busy\r\n");
        return IPC_DEVICE_CTRL_BUSY;
    }
    if (rtos_lock_mutex(&s_control.lock) != BK_OK) {
        return IPC_DEVICE_CTRL_BUSY;
    }
    if (!s_control.manual_ptz_active) {
        LOGI("APP PTZ STOP: already stopped\r\n");
        (void)rtos_unlock_mutex(&s_control.lock);
        pt_ptz_session_manual_end();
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
    pt_ptz_session_manual_end();
    return pt_device_control_status(ret);
}

/* ---- PTZ preset points ---- */

static ipc_device_ctrl_status_t pt_device_control_ptz_get_presets(
    ipc_ptz_preset_t *presets, uint8_t *count)
{
    pt_preset_t preset;
    uint8_t capacity;
    uint8_t i;

    if (presets == NULL || count == NULL) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }

    capacity = (*count > IPC_PTZ_PRESET_MAX) ? IPC_PTZ_PRESET_MAX : *count;
    os_memset(presets, 0, sizeof(*presets) * capacity);
    for (i = 0u; i < capacity; i++) {
        if (pt_settings_get_preset(i, &preset) != BK_OK || preset.used == 0u) {
            continue;
        }
        presets[i].used = 1u;
        presets[i].pan = preset.pan;
        presets[i].tilt = preset.tilt;
    }
    *count = capacity;
    LOGI("APP get presets: slots=%u\r\n", capacity);
    return IPC_DEVICE_CTRL_OK;
}

static ipc_device_ctrl_status_t pt_device_control_ptz_set_preset(
    uint8_t index, ipc_ptz_preset_t *saved)
{
    pt_preset_t preset;
    bk_err_t ret;

    if (saved == NULL || index >= IPC_PTZ_PRESET_MAX) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }

    ret = pt_ptz_session_preset_save(index, &preset);
    if (ret == BK_OK) {
        saved->used = preset.used;
        saved->pan = preset.pan;
        saved->tilt = preset.tilt;
    }
    LOGI("APP set preset %u: ret=%d\r\n", index, ret);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_ptz_delete_preset(
    uint8_t index)
{
    bk_err_t ret;

    if (index >= IPC_PTZ_PRESET_MAX) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }

    ret = pt_ptz_session_preset_delete(index);
    LOGI("APP delete preset %u: ret=%d\r\n", index, ret);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_ptz_goto_preset(
    uint8_t index)
{
    bk_err_t ret;

    if (index >= IPC_PTZ_PRESET_MAX) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    if (pt_device_control_motion_blocked()) {
        LOGI("APP goto preset %u ignored: privacy mode\r\n", index);
        return IPC_DEVICE_CTRL_PRIVACY;
    }

    ret = pt_ptz_session_preset_goto(index);
    LOGI("APP goto preset %u: ret=%d\r\n", index, ret);
    return pt_device_control_status(ret);
}

/* ---- PTZ cruise ---- */

static ipc_device_ctrl_status_t pt_device_control_ptz_get_cruise(
    bool *enabled, uint8_t *mode,
    uint16_t windows[IPC_PTZ_CRUISE_WINDOW_MAX][2])
{
    pt_cruise_t cruise;
    uint8_t i;

    if (enabled == NULL || mode == NULL || windows == NULL) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }

    os_memset(windows, 0, sizeof(*windows) * IPC_PTZ_CRUISE_WINDOW_MAX);
    pt_ptz_session_cruise_get(enabled, mode, &cruise);
    for (i = 0u; i < IPC_PTZ_CRUISE_WINDOW_MAX && i < PT_CRUISE_WIN_NUM; i++) {
        windows[i][0] = cruise.win[i][0];
        windows[i][1] = cruise.win[i][1];
    }
    LOGI("APP get cruise: enabled=%u mode=%u\r\n",
         *enabled ? 1u : 0u, *mode);
    return IPC_DEVICE_CTRL_OK;
}

static ipc_device_ctrl_status_t pt_device_control_ptz_set_cruise(
    bool enabled, uint8_t mode,
    const uint16_t windows[IPC_PTZ_CRUISE_WINDOW_MAX][2])
{
    pt_cruise_t cruise;
    bk_err_t ret;
    uint8_t i;

    if (windows == NULL || mode > PT_PTZ_CRUISE_MODE_PRESET) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    if (enabled && pt_device_control_motion_blocked()) {
        LOGI("APP set cruise enabled ignored: privacy mode\r\n");
        return IPC_DEVICE_CTRL_PRIVACY;
    }

    if (enabled) {
        os_memset(&cruise, 0, sizeof(cruise));
        for (i = 0u; i < PT_CRUISE_WIN_NUM && i < IPC_PTZ_CRUISE_WINDOW_MAX;
             i++) {
            cruise.win[i][0] = windows[i][0];
            cruise.win[i][1] = windows[i][1];
        }
    } else {
        /* Disabling only flips the switch: the stored mode and schedule are
         * kept so a later enable does not need the APP to resend them. */
        (void)pt_settings_get_cruise(&cruise);
        mode = pt_settings_get_u8(PT_SLOT_CRUISE_MODE);
        if (mode > PT_PTZ_CRUISE_MODE_PRESET) {
            mode = PT_PTZ_CRUISE_MODE_PANORAMA;
        }
    }

    ret = pt_ptz_session_cruise_configure(enabled, mode, &cruise);
    LOGI("APP set cruise: enabled=%u mode=%u ret=%d\r\n",
         enabled ? 1u : 0u, mode, ret);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_ptz_calibrate(void)
{
    bk_err_t ret;

    if (pt_device_control_motion_blocked()) {
        LOGI("APP calibrate ignored: privacy mode\r\n");
        return IPC_DEVICE_CTRL_PRIVACY;
    }

    ret = pt_ptz_session_calibrate();
    LOGI("APP calibrate: ret=%d\r\n", ret);
    return pt_device_control_status(ret);
}

static ipc_device_ctrl_status_t pt_device_control_get_follow(bool *enabled)
{
    if (enabled == NULL) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    /* Report the configured value, matching the ptz.follow state field; the
     * armed state differs while privacy keeps the tracker idle. */
    *enabled = pt_settings_get_u8(PT_SLOT_FOLLOW_ENABLE) != 0u;
    LOGI("APP get follow: enabled=%u\r\n", *enabled ? 1u : 0u);
    return IPC_DEVICE_CTRL_OK;
}

static ipc_device_ctrl_status_t pt_device_control_set_follow(bool enabled,
                                                             bool *final_enabled)
{
    bool configured = pt_settings_get_u8(PT_SLOT_FOLLOW_ENABLE) != 0u;
    bool blocked = pt_device_control_motion_blocked();

    if (configured == enabled) {
        /* Keep the configured value authoritative: re-apply it to the runtime
         * switch, unless privacy keeps the tracker disarmed. */
        if (!blocked || !enabled) {
            pt_person_follow_set_enabled(enabled);
        }
        if (final_enabled != NULL) {
            *final_enabled = enabled;
        }
        LOGI("APP set follow: already %u\r\n", enabled ? 1u : 0u);
        return IPC_DEVICE_CTRL_ALREADY;
    }

    if (pt_settings_set_u8(PT_SLOT_FOLLOW_ENABLE, enabled ? 1u : 0u) != BK_OK) {
        if (final_enabled != NULL) {
            *final_enabled = configured;
        }
        LOGE("APP set follow: persist failed\r\n");
        return IPC_DEVICE_CTRL_ERROR;
    }

    if (blocked) {
        /* Persist the target but do not arm the tracker while the pipeline is
         * unavailable; privacy exit re-applies the setting. */
        if (!enabled) {
            pt_person_follow_set_enabled(false);
        }
        if (final_enabled != NULL) {
            *final_enabled = enabled;
        }
        LOGI("APP set follow deferred: privacy active\r\n");
        return IPC_DEVICE_CTRL_OK;
    }

    /* Stop the in-flight follow pulse immediately when disabled and clear the sampling
     * state; once re-enabled, samples accumulate again from the next frame. */
    pt_person_follow_set_enabled(enabled);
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
    /* Stop playback/download automatically on disconnect: raise abort first to
     * interrupt sending, then let the worker threads clean up, so the event
     * thread never blocks. */
    pt_playback_service_stop();
    pt_download_service_stop();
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
        pt_ptz_session_manual_end();
    }
    (void)rtos_unlock_mutex(&s_control.lock);
}

static void pt_device_control_format_progress_cb(uint8_t progress, void *user_data)
{
    (void)progress;
    (void)user_data;
    pt_state_store_notify_command_field("storage.formatting");
    pt_state_store_notify_command_field("storage.progress");
}

static void pt_device_control_format_worker(void *arg)
{
    pt_sd_format_result_t result = PT_SD_FORMAT_ERR_STATE;
    pt_device_control_format_done_cb_t done = NULL;
    void *user = NULL;
    bk_err_t ret;

    (void)arg;
    /* s_control.lock is not held during any wait, avoiding a deadlock with the status callbacks. */
    pt_playback_service_set_format_gate(true);
    /* Claim STORAGE atomically first (clip delete returns BUSY when accepted or
     * running), then stop playback. */
    ret = pt_record_service_set_format_gate(true);
    if (ret == BK_OK) {
        ret = pt_playback_service_stop();
        if (ret == BK_OK) {
            result = pt_sd_storage_format_sync(
                    pt_device_control_format_progress_cb, NULL);
        } else {
            LOGE("format aborted: playback stop failed ret=%d\r\n", ret);
        }
        /* The gate may already be set even when the stop failed, so clear it unconditionally. */
        (void)pt_record_service_set_format_gate(false);
    } else if (ret == BK_ERR_BUSY) {
        LOGW("format aborted: delete clips busy\r\n");
        result = PT_SD_FORMAT_ERR_BUSY;
    } else {
        LOGE("format aborted: record gate failed ret=%d\r\n", ret);
        result = PT_SD_FORMAT_ERR_STATE;
    }
    pt_playback_service_set_format_gate(false);

    LOGI("SD format finished result=%d\r\n", result);
    pt_state_store_notify_command_field("storage.formatting");
    pt_state_store_notify_command_field("storage.progress");
    pt_state_store_notify_command_field("storage.status");
    /* Push the final formatting/progress/status, then reply, so both revisions
     * align. */
    pt_state_store_flush();

    if (rtos_lock_mutex(&s_control.lock) == BK_OK) {
        done = s_control.format_done;
        user = s_control.format_done_user;
        s_control.format_done = NULL;
        s_control.format_done_user = NULL;
        s_control.format_active = false;
        s_control.format_thread = NULL;
        (void)rtos_unlock_mutex(&s_control.lock);
    } else {
        done = s_control.format_done;
        user = s_control.format_done_user;
        s_control.format_done = NULL;
        s_control.format_done_user = NULL;
        s_control.format_active = false;
        s_control.format_thread = NULL;
    }
    if (done != NULL) {
        done(result, user);
    }
    rtos_delete_thread(NULL);
}

ipc_device_ctrl_status_t pt_device_control_format_start(
    pt_device_control_format_done_cb_t cb, void *user)
{
    bk_err_t ret;

    if (!s_control.initialized) {
        return IPC_DEVICE_CTRL_NOT_READY;
    }
    if (rtos_lock_mutex(&s_control.lock) != BK_OK) {
        return IPC_DEVICE_CTRL_ERROR;
    }
    if (s_control.format_active) {
        (void)rtos_unlock_mutex(&s_control.lock);
        return IPC_DEVICE_CTRL_BUSY;
    }
    if (pt_download_service_is_active()) {
        /* Download holds the SD file and the VIDEO channel. */
        (void)rtos_unlock_mutex(&s_control.lock);
        return IPC_DEVICE_CTRL_BUSY;
    }
    if (pt_privacy_service_is_active()) {
        (void)rtos_unlock_mutex(&s_control.lock);
        return IPC_DEVICE_CTRL_PRIVACY;
    }
    if (pt_record_service_delete_active()) {
        /* Format and delete are mutually exclusive: reject formatting while a
         * delete is pending or running. */
        (void)rtos_unlock_mutex(&s_control.lock);
        return IPC_DEVICE_CTRL_BUSY;
    }
    if (pt_sd_storage_get_status() != PT_SD_STATUS_READY) {
        (void)rtos_unlock_mutex(&s_control.lock);
        return IPC_DEVICE_CTRL_NOT_READY;
    }

    s_control.format_active = true;
    s_control.format_done = cb;
    s_control.format_done_user = user;
    ret = rtos_create_thread(&s_control.format_thread,
                             BEKEN_DEFAULT_WORKER_PRIORITY,
                             "pt_fmt",
                             pt_device_control_format_worker,
                             PT_FORMAT_THREAD_STACK,
                             NULL);
    if (ret != BK_OK) {
        s_control.format_done = NULL;
        s_control.format_done_user = NULL;
        s_control.format_active = false;
        s_control.format_thread = NULL;
    }
    (void)rtos_unlock_mutex(&s_control.lock);

    if (ret != BK_OK) {
        LOGE("create format worker failed ret=%d\r\n", ret);
        return IPC_DEVICE_CTRL_ERROR;
    }
    /* The initial progress is pushed by the format worker after the state switches
     * to FORMATTING, avoiding a formatting=false -> true flicker. */
    return IPC_DEVICE_CTRL_OK;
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
    ipc_device_ctrl_status_t status;
    cJSON *result;

    (void)params;
    status = pt_device_control_format_start(NULL, NULL);
    if (status != IPC_DEVICE_CTRL_OK) {
        (void)doorbell_rpc_send_ctrl_status(json_id, status, NULL);
        return;
    }

    result = cJSON_CreateObject();
    if (result == NULL) {
        (void)doorbell_rpc_send_error(json_id, DB_RPC_ERR_INTERNAL, "no mem", NULL);
        return;
    }
    cJSON_AddBoolToObject(result, "accepted", true);
    (void)doorbell_rpc_send_result(json_id, result);
}

static void pt_device_control_reboot_timeout(void *larg, void *rarg)
{
    (void)larg;
    (void)rarg;
    bk_reboot();
}

/* The AP ENV partition only holds project keys plus the EasyFlash "user"
 * default on this build (RTC keep-time is disabled, CP-owned keys live in the
 * other easyflash partition), so a factory reset can erase it as a whole. Both
 * the erase cycles and the stale-node/GC deadlock disappear with it. */
static void pt_device_control_erase_saved_env(void)
{
    bk_logic_partition_t *part =
        bk_flash_partition_get_info(BK_PARTITION_EASYFLASH_AP);
    uint32_t addr;
    uint32_t end;

    if (part == NULL || part->partition_length < 0x1000U) {
        LOGE("factory reset: ENV partition unavailable\r\n");
        return;
    }

    addr = part->partition_start_addr;
    end = addr + part->partition_length;
    for (; addr < end; addr += 0x1000U) {
        bk_err_t ret = bk_flash_erase_sector(addr);
        if (ret != BK_OK) {
            LOGE("factory reset: erase ENV sector 0x%x failed: %d\r\n",
                 (unsigned int)addr, ret);
        }
    }
    LOGI("factory reset: saved ENV erased\r\n");
}

static void pt_device_control_reboot_worker(void *arg)
{
    pt_reboot_mode_t mode = (pt_reboot_mode_t)(uint32_t)(uintptr_t)arg;
    /* APP unbind shares the factory-reset body: wipe the saved profile and the
     * ENV partition, then reboot into the provisioning flow. */
    bool factory_reset = (mode != PT_REBOOT_MODE_PLAIN);
    const char *service_name;
    bk_err_t ret;

    ret = rtos_oneshot_reload_timer_ex(
        &s_control.reboot_timer,
        factory_reset ? PT_FACTORY_RESET_TIMEOUT_MS : PT_REBOOT_TIMEOUT_MS,
        pt_device_control_reboot_timeout, NULL, NULL);
    if (ret == BK_OK) {
        ret = rtos_start_oneshot_timer(&s_control.reboot_timer);
    }
    if (ret != BK_OK) {
        LOGE("start reboot watchdog failed ret=%d\r\n", ret);
        bk_reboot();
    }

    if (mode != PT_REBOOT_MODE_FACTORY_RESET) {
        /* Leave time for the CTRL/MQTT reply to drain; the watchdog budget
         * covers this delay too. The key-triggered reset has no reply. */
        rtos_delay_milliseconds(PT_REBOOT_RESPONSE_DELAY_MS);
        (void)device_cloud_wait_publish_drained(1000U);
    }

    /* Stop every media producer before touching EasyFlash. The ENV sweep does a
     * lot of flash reads, and each read pauses the mic/encoder through the flash
     * op notify, which floods the log with underrun warnings while they run. */
    (void)doorbell_video_transfer_turn_off();
    pt_playback_service_set_format_gate(true);
    (void)pt_playback_service_stop();
    /* Stops the recorder and finalizes the in-flight MP4 clip before reboot.
     * This must stay ahead of the audio teardown so the last clip keeps its
     * audio track. */
    (void)pt_record_service_set_format_gate(true);
    /* Clear the prompt queue, stop the siren and tear the talk session down. */
    audio_output_stop_all(1000U);
#if defined(CONFIG_INTEGRATION_DOORBELL)
    /* Always-on capture is independent of the talk pipeline above. */
    (void)audio_frame_pump_stop();
#endif
    (void)prompt_tone_stop();
    (void)doorbell_audio_turn_off();

    if (factory_reset) {
        /* Drop the RAM copies now so the cloud layer cannot save them again;
         * the ENV partition itself is erased right before the reboot. */
        device_cloud_prepare_factory_reset();
    }

    service_name = ntwk_trans_get_service_name();
    if (service_name != NULL) {
        (void)doorbell_bk_network_transfer_deinit((char *)service_name);
    }

    (void)rtos_stop_oneshot_timer(&s_control.reboot_timer);
    LOGI("graceful shutdown complete, reboot\r\n");
    if (factory_reset) {
        LOGI("factory reset: erasing saved env\r\n");
        /* Flush the log queue before the erase: EasyFlash's RAM state is stale
         * once the partition is erased, so reboot immediately afterwards. */
        rtos_delay_milliseconds(PT_REBOOT_LOG_FLUSH_DELAY_MS);
        pt_device_control_erase_saved_env();
    }
    bk_reboot();
    rtos_delete_thread(NULL);
}

static ipc_device_ctrl_status_t pt_device_control_reboot_prepare(void)
{
    bk_err_t ret;

    if (!s_control.initialized) {
        return IPC_DEVICE_CTRL_NOT_READY;
    }
    if (rtos_lock_mutex(&s_control.lock) != BK_OK) {
        return IPC_DEVICE_CTRL_ERROR;
    }
    if (s_control.reboot_pending) {
        (void)rtos_unlock_mutex(&s_control.lock);
        return IPC_DEVICE_CTRL_BUSY;
    }
    if (!s_control.reboot_timer_initialized) {
        ret = rtos_init_oneshot_timer(
            &s_control.reboot_timer, PT_REBOOT_RESPONSE_DELAY_MS,
            pt_device_control_reboot_timeout, NULL, NULL);
        if (ret != BK_OK) {
            (void)rtos_unlock_mutex(&s_control.lock);
            return IPC_DEVICE_CTRL_ERROR;
        }
        s_control.reboot_timer_initialized = true;
    }
    s_control.reboot_pending = true;
    (void)rtos_unlock_mutex(&s_control.lock);
    return IPC_DEVICE_CTRL_OK;
}

static void pt_device_control_reboot_spawn(pt_reboot_mode_t mode)
{
    bk_err_t ret;

    ret = rtos_create_thread(&s_control.reboot_thread,
                             BEKEN_DEFAULT_WORKER_PRIORITY,
                             "pt_reboot",
                             pt_device_control_reboot_worker,
                             PT_REBOOT_THREAD_STACK,
                             (beken_thread_arg_t)(uintptr_t)mode);
    if (ret != BK_OK) {
        LOGE("create reboot worker failed ret=%d, use timer fallback\r\n", ret);
        ret = rtos_start_oneshot_timer(&s_control.reboot_timer);
        if (ret != BK_OK) {
            LOGE("start reboot fallback timer failed ret=%d\r\n", ret);
        }
    }
}

ipc_device_ctrl_status_t pt_device_control_reboot_start(void)
{
    ipc_device_ctrl_status_t status = pt_device_control_reboot_prepare();

    if (status == IPC_DEVICE_CTRL_OK) {
        pt_device_control_reboot_spawn(PT_REBOOT_MODE_PLAIN);
    }
    return status;
}

ipc_device_ctrl_status_t pt_device_control_factory_reset_start(void)
{
    ipc_device_ctrl_status_t status = pt_device_control_reboot_prepare();

    if (status == IPC_DEVICE_CTRL_OK) {
        pt_device_control_reboot_spawn(PT_REBOOT_MODE_FACTORY_RESET);
    }
    return status;
}

ipc_device_ctrl_status_t pt_device_control_unbind_start(void)
{
    ipc_device_ctrl_status_t status = pt_device_control_reboot_prepare();

    if (status == IPC_DEVICE_CTRL_OK) {
        pt_device_control_reboot_spawn(PT_REBOOT_MODE_UNBIND);
    }
    return status;
}

static void pt_device_control_reboot(void *params, void *id)
{
    cJSON *json_id = (cJSON *)id;
    ipc_device_ctrl_status_t status;
    cJSON *result;

    (void)params;
    status = pt_device_control_reboot_prepare();
    if (status != IPC_DEVICE_CTRL_OK) {
        (void)doorbell_rpc_send_ctrl_status(json_id, status, NULL);
        return;
    }
    result = cJSON_CreateObject();
    if (result == NULL) {
        (void)doorbell_rpc_send_error(json_id, DB_RPC_ERR_INTERNAL, "no mem", NULL);
        return;
    }
    cJSON_AddBoolToObject(result, "accepted", true);
    /* Reply first, then tear down the network asynchronously; never reboot directly
     * from the RPC call stack. */
    (void)doorbell_rpc_send_result(json_id, result);
    pt_device_control_reboot_spawn(PT_REBOOT_MODE_PLAIN);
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
    .get_privacy = pt_device_control_get_privacy,
    .set_privacy = pt_device_control_set_privacy,
    .privacy_enabled = pt_privacy_service_is_active,
    .ptz_move = pt_device_control_ptz_move,
    .ptz_stop = pt_device_control_ptz_stop,
    .ptz_home = pt_device_control_ptz_home,
    .ptz_get_presets = pt_device_control_ptz_get_presets,
    .ptz_set_preset = pt_device_control_ptz_set_preset,
    .ptz_delete_preset = pt_device_control_ptz_delete_preset,
    .ptz_goto_preset = pt_device_control_ptz_goto_preset,
    .ptz_get_cruise = pt_device_control_ptz_get_cruise,
    .ptz_set_cruise = pt_device_control_ptz_set_cruise,
    .ptz_calibrate = pt_device_control_ptz_calibrate,
    .get_follow = pt_device_control_get_follow,
    .set_follow = pt_device_control_set_follow,
    .get_alarm_sound = pt_device_control_get_alarm_sound,
    .set_alarm_sound = pt_device_control_set_alarm_sound,
    .get_siren = pt_device_control_get_siren,
    .set_siren = pt_device_control_set_siren,
    .get_speaker_volume = pt_device_control_get_speaker_volume,
    .set_speaker_volume = pt_device_control_set_speaker_volume,
    .get_sound_detection = pt_device_control_get_sound_detection,
    .set_sound_detection = pt_device_control_set_sound_detection,
    .get_sound_sensitivity = pt_device_control_get_sound_sensitivity,
    .set_sound_sensitivity = pt_device_control_set_sound_sensitivity,
    .get_motion_detection = pt_device_control_get_motion,
    .set_motion_detection = pt_device_control_set_motion,
    .get_record_mode = pt_record_service_get_mode,
    .set_record_mode = pt_record_service_set_mode,
    .get_record_enable = pt_record_service_get_enable,
    .set_record_enable = pt_record_service_set_enable,
    .delete_record_clips = pt_record_service_delete_clips,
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
    .download_start = pt_download_service_cmd_start,
    .download_stop = pt_download_service_cmd_stop,
    .download_active = pt_download_service_is_active,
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
