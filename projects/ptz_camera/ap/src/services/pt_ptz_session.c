#include "pt_ptz_session.h"

#include <stddef.h>
#include <sys/time.h>
#include <time.h>

#include <components/log.h>
#include <driver/aon_rtc.h>
#include <os/mem.h>
#include <os/os.h>

#include "pt_motor.h"
#include "pt_privacy_service.h"
#include "pt_settings.h"
#include "pt_state_store.h"

#define TAG "pt_ptz"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

/* Calibration: two full sweeps plus the return trip. The self-check path runs
 * at 4 ms/step, so 4050 + 1100 steps fit well inside this budget. */
#define PT_PTZ_CALIB_TIMEOUT_MS    40000u
#define PT_PTZ_MOVE_TIMEOUT_MS     10000u

/* Panorama: split the 4050-step pan range into ~10 moves, dwell between them. */
#define PT_PTZ_CRUISE_PAN_STEP     400
#define PT_PTZ_CRUISE_DWELL_MS     2000u
#define PT_PTZ_CRUISE_RETRY_MS     1000u

#define PT_PTZ_WORKER_POLL_MS      100u
#define PT_PTZ_WORKER_STACK        (4 * 1024)

typedef enum {
    PT_PTZ_JOB_NONE = 0,
    PT_PTZ_JOB_CALIB,
    PT_PTZ_JOB_PRESET,
} pt_ptz_job_t;

typedef struct {
    uint8_t row;        /* panorama row: 0 = high tilt, 1 = low tilt */
    uint8_t forward;    /* panorama sweep: 1 = pan increasing */
    uint8_t preset_idx; /* last preset served by the preset cruise */
} pt_ptz_cruise_ctx_t;

static beken_mutex_t s_lock;
static beken_semaphore_t s_wake;
static beken_thread_t s_thread;
static volatile pt_ptz_state_t s_state;
static volatile pt_ptz_job_t s_job;
static volatile uint8_t s_job_index;
static volatile bool s_cruise_stop;
static volatile bool s_cruise_active;
static volatile bool s_abort;
/* One-shot boot calibration state. s_boot_cal_done is set once the worker has
 * served the request, regardless of the sweep result: the mechanism is then
 * treated as trustworthy and cruise may start. */
static volatile bool s_boot_cal_pending;
static volatile bool s_boot_cal_done;
static const char *s_last_error = "none";
static pt_ptz_done_cb_t s_done_cb;
static pt_ptz_cruise_ctx_t s_cruise;

static void pt_ptz_session_wake(void)
{
    if (s_wake != NULL) {
        (void)rtos_set_semaphore(&s_wake);
    }
}

static bool pt_ptz_session_enter(pt_ptz_state_t state)
{
    bool ok = false;

    if (rtos_lock_mutex(&s_lock) != BK_OK) {
        return false;
    }
    if (s_state == PT_PTZ_STATE_IDLE ||
        (state == PT_PTZ_STATE_MANUAL && s_state == PT_PTZ_STATE_MANUAL)) {
        s_state = state;
        ok = true;
    }
    (void)rtos_unlock_mutex(&s_lock);
    return ok;
}

static void pt_ptz_session_leave(pt_ptz_state_t state)
{
    if (rtos_lock_mutex(&s_lock) != BK_OK) {
        return;
    }
    if (s_state == state) {
        s_state = PT_PTZ_STATE_IDLE;
    }
    (void)rtos_unlock_mutex(&s_lock);
}

static pt_ptz_job_t pt_ptz_session_take_job(uint8_t *index)
{
    pt_ptz_job_t job;

    if (rtos_lock_mutex(&s_lock) != BK_OK) {
        return PT_PTZ_JOB_NONE;
    }
    job = s_job;
    s_job = PT_PTZ_JOB_NONE;
    if (index != NULL) {
        *index = s_job_index;
    }
    (void)rtos_unlock_mutex(&s_lock);
    return job;
}

/* Empty window list means all day. The RTC must be valid: before time sync the
 * wall clock is meaningless, so cruise stays idle instead of running blindly. */
static bool pt_ptz_session_window_active(const pt_cruise_t *windows)
{
    struct timeval tv;
    struct tm now;
    uint32_t minute;
    bool has_window = false;
    uint8_t i;

    if (bk_rtc_gettimeofday(&tv, NULL) != BK_OK ||
        gmtime_r(&tv.tv_sec, &now) == NULL) {
        return false;
    }
    if (now.tm_year < 120) {
        /* tm_year is years since 1900: anything before 2020 means the RTC has
         * not been synced yet, so schedule matching would be meaningless. */
        return false;
    }

    for (i = 0u; i < PT_CRUISE_WIN_NUM; i++) {
        if (windows->win[i][0] != windows->win[i][1]) {
            has_window = true;
            break;
        }
    }
    if (!has_window) {
        return true;
    }

    minute = (uint32_t)now.tm_hour * 60u + (uint32_t)now.tm_min;
    for (i = 0u; i < PT_CRUISE_WIN_NUM; i++) {
        uint32_t start = windows->win[i][0];
        uint32_t end = windows->win[i][1];

        if (start == end) {
            continue;
        }
        if (start < end) {
            if (minute >= start && minute < end) {
                return true;
            }
        } else if (minute >= start || minute < end) {
            /* Window crosses midnight. */
            return true;
        }
    }
    return false;
}

/* Interruptible idle wait: privacy abort and cruise stop must not wait for the
 * full motor timeout. */
static bk_err_t pt_ptz_session_wait_idle(uint32_t timeout_ms, bool cruise)
{
    pt_motor_pos_t pos;
    uint32_t waited = 0u;

    while (waited < timeout_ms) {
        if (pt_motor_get_pos(&pos) != BK_OK) {
            return BK_ERR_STATE;
        }
        if (!pos.pan_running && !pos.tilt_running) {
            return BK_OK;
        }
        if (s_abort || (cruise && s_cruise_stop)) {
            return BK_ERR_BUSY;
        }
        rtos_delay_milliseconds(PT_PTZ_WORKER_POLL_MS);
        waited += PT_PTZ_WORKER_POLL_MS;
    }
    return BK_ERR_TIMEOUT;
}

static bool pt_ptz_session_delay(uint32_t delay_ms, bool cruise)
{
    uint32_t waited = 0u;

    while (waited < delay_ms) {
        if (s_abort || (cruise && s_cruise_stop)) {
            return false;
        }
        rtos_delay_milliseconds(PT_PTZ_WORKER_POLL_MS);
        waited += PT_PTZ_WORKER_POLL_MS;
    }
    return true;
}

static pt_ptz_result_t pt_ptz_session_do_calibration_to(int target_pan,
                                                        int target_tilt)
{
    bk_err_t ret;
    pt_ptz_result_t result = PT_PTZ_RESULT_OK;

    LOGI("calibration start: target pan=%d tilt=%d\r\n", target_pan, target_tilt);
    pt_motor_set_self_check_fast(true);
    ret = pt_motor_self_check();
    if (ret == BK_OK) {
        ret = pt_ptz_session_wait_idle(PT_PTZ_CALIB_TIMEOUT_MS, false);
    }
    if (ret == BK_OK) {
        ret = pt_motor_go_pos(target_pan, target_tilt);
    }
    if (ret == BK_OK) {
        ret = pt_ptz_session_wait_idle(PT_PTZ_CALIB_TIMEOUT_MS, false);
    }
    pt_motor_set_self_check_fast(false);

    if (ret == BK_ERR_BUSY) {
        s_last_error = "calibration_interrupted";
        result = PT_PTZ_RESULT_INTERRUPTED;
    } else if (ret == BK_ERR_TIMEOUT) {
        s_last_error = "calibration_timeout";
        result = PT_PTZ_RESULT_TIMEOUT;
    } else if (ret != BK_OK) {
        s_last_error = "internal";
        result = PT_PTZ_RESULT_FAILED;
    } else {
        s_last_error = "none";
        LOGI("calibration done: pan=%d tilt=%d\r\n", target_pan, target_tilt);
    }

    if (result != PT_PTZ_RESULT_OK) {
        /* A timed-out/interrupted sweep must not keep the motor running after
         * the state is released. */
        (void)pt_motor_stop();
        LOGW("calibration aborted: %d\r\n", (int)result);
    }
    return result;
}

static pt_ptz_result_t pt_ptz_session_do_calibration(void)
{
    pt_motor_pos_t saved;

    if (pt_motor_get_pos(&saved) != BK_OK) {
        s_last_error = "internal";
        return PT_PTZ_RESULT_FAILED;
    }

    return pt_ptz_session_do_calibration_to(saved.pan, saved.tilt);
}

static pt_ptz_result_t pt_ptz_session_do_goto_preset(uint8_t index)
{
    pt_preset_t preset;
    bk_err_t ret;

    if (pt_settings_get_preset(index, &preset) != BK_OK || preset.used == 0u) {
        LOGE("gotoPreset %u rejected: slot is empty\r\n", index);
        s_last_error = "preset_failed";
        return PT_PTZ_RESULT_FAILED;
    }

    ret = pt_motor_go_pos(preset.pan, preset.tilt);
    if (ret == BK_OK) {
        ret = pt_ptz_session_wait_idle(PT_PTZ_MOVE_TIMEOUT_MS, false);
    }
    LOGI("gotoPreset %u: pan=%u tilt=%u ret=%d\r\n",
         index, preset.pan, preset.tilt, ret);

    if (ret == BK_ERR_BUSY) {
        s_last_error = "preset_interrupted";
        (void)pt_motor_stop();
        return PT_PTZ_RESULT_INTERRUPTED;
    }
    if (ret == BK_ERR_TIMEOUT) {
        s_last_error = "preset_timeout";
        (void)pt_motor_stop();
        return PT_PTZ_RESULT_TIMEOUT;
    }
    if (ret != BK_OK) {
        s_last_error = "internal";
        (void)pt_motor_stop();
        return PT_PTZ_RESULT_FAILED;
    }
    s_last_error = "none";
    return PT_PTZ_RESULT_OK;
}

static void pt_ptz_session_cruise_preset(void)
{
    pt_preset_t preset;
    uint8_t i;
    uint8_t next = 0xFFu;

    for (i = 1u; i <= PT_PRESET_NUM; i++) {
        uint8_t idx = (uint8_t)((s_cruise.preset_idx + i) % PT_PRESET_NUM);

        if (pt_settings_get_preset(idx, &preset) == BK_OK && preset.used != 0u) {
            next = idx;
            break;
        }
    }

    if (next == 0xFFu) {
        /* Nothing stored yet: retry later instead of spinning. Detect nothing
         * while the motor stays still. */
        s_cruise_active = false;
        (void)pt_ptz_session_delay(PT_PTZ_CRUISE_RETRY_MS, true);
        return;
    }

    s_cruise.preset_idx = next;
    (void)pt_motor_go_pos(preset.pan, preset.tilt);
    if (pt_ptz_session_wait_idle(PT_PTZ_MOVE_TIMEOUT_MS, true) != BK_OK) {
        (void)pt_motor_stop();
        return;
    }
    (void)pt_ptz_session_delay(PT_PTZ_CRUISE_DWELL_MS, true);
}

static void pt_ptz_session_cruise_panorama(void)
{
    pt_motor_pos_t pos;
    int tilt;
    int target;

    if (pt_motor_get_pos(&pos) != BK_OK) {
        (void)pt_ptz_session_delay(PT_PTZ_CRUISE_RETRY_MS, true);
        return;
    }

    /* Reaching an end stop advances to the other tilt row and reverses the
     * sweep, forming a two-row raster over the full pan range. */
    if ((s_cruise.forward && pos.pan >= PT_MOTOR_MAX_PAN_STEP) ||
        (!s_cruise.forward && pos.pan <= 0)) {
        s_cruise.row = (uint8_t)((s_cruise.row + 1u) & 0x01u);
        s_cruise.forward = s_cruise.forward ? 0u : 1u;
    }

    tilt = (s_cruise.row == 0u) ? PT_MOTOR_MAX_TILT_STEP
                                : (PT_MOTOR_MAX_TILT_STEP / 2);

    target = s_cruise.forward ? (pos.pan + PT_PTZ_CRUISE_PAN_STEP)
                              : (pos.pan - PT_PTZ_CRUISE_PAN_STEP);
    if (target > PT_MOTOR_MAX_PAN_STEP) {
        target = PT_MOTOR_MAX_PAN_STEP;
    } else if (target < 0) {
        target = 0;
    }

    (void)pt_motor_go_pos(target, tilt);
    if (pt_ptz_session_wait_idle(PT_PTZ_MOVE_TIMEOUT_MS, true) != BK_OK) {
        (void)pt_motor_stop();
        return;
    }
    (void)pt_ptz_session_delay(PT_PTZ_CRUISE_DWELL_MS, true);
}

static void pt_ptz_session_do_cruise_step(void)
{
    pt_cruise_t windows;

    if (pt_settings_get_cruise(&windows) != BK_OK ||
        !pt_ptz_session_window_active(&windows)) {
        s_cruise_active = false;
        /* Outside the schedule: give the mechanism back so manual PTZ is
         * available again. The worker re-acquires it when the window opens. */
        pt_ptz_session_leave(PT_PTZ_STATE_CRUISE);
        (void)pt_ptz_session_delay(PT_PTZ_CRUISE_RETRY_MS, true);
        return;
    }

    s_cruise_active = true;
    if (pt_settings_get_u8(PT_SLOT_CRUISE_MODE) == PT_PTZ_CRUISE_MODE_PRESET) {
        pt_ptz_session_cruise_preset();
    } else {
        pt_ptz_session_cruise_panorama();
    }
}

/* Cruise may only grab the mechanism while it is enabled and the current time
 * is inside a configured window. */
static bool pt_ptz_session_cruise_due(void)
{
    pt_cruise_t windows;

    /* Cruise drives absolute step positions, so it must wait for the first
     * calibration that rebuilds the zero point after power-up. */
    if (!s_boot_cal_done) {
        return false;
    }
    if (s_cruise_stop || pt_privacy_service_is_active() ||
        pt_settings_get_u8(PT_SLOT_CRUISE_ENABLE) == 0u) {
        return false;
    }
    if (pt_settings_get_cruise(&windows) != BK_OK) {
        return false;
    }
    return pt_ptz_session_window_active(&windows);
}

static void pt_ptz_session_worker(void *arg)
{
    (void)arg;

    while (true) {
        pt_ptz_job_t job;
        uint8_t index = 0u;

        (void)rtos_get_semaphore(&s_wake, PT_PTZ_WORKER_POLL_MS);
        job = pt_ptz_session_take_job(&index);

        if (job == PT_PTZ_JOB_CALIB) {
            pt_ptz_result_t result = pt_ptz_session_do_calibration();

            s_abort = false;
            pt_ptz_session_leave(PT_PTZ_STATE_CALIB);
            if (s_done_cb != NULL) {
                s_done_cb(PT_PTZ_JOB_DONE_CALIB, index, result);
            }
        } else if (job == PT_PTZ_JOB_PRESET) {
            pt_ptz_result_t result = pt_ptz_session_do_goto_preset(index);

            s_abort = false;
            pt_ptz_session_leave(PT_PTZ_STATE_PRESET);
            if (s_done_cb != NULL) {
                s_done_cb(PT_PTZ_JOB_DONE_PRESET, index, result);
            }
        } else if (s_boot_cal_pending && !s_boot_cal_done &&
                   s_state == PT_PTZ_STATE_IDLE) {
            /* First calibration after the cloud connection is up. It returns to
             * the fixed center position, unlike the APP calibration which
             * restores the pre-calibration position. */
            s_boot_cal_pending = false;
            if (!pt_ptz_session_enter(PT_PTZ_STATE_CALIB)) {
                /* Another owner won the race; retry on a later poll. */
                s_boot_cal_pending = true;
            } else {
                /* Privacy may already be enabled at boot; like the APP
                 * calibration job, clear the abort so the sweep can run. */
                pt_ptz_result_t result;

                s_abort = false;
                result = pt_ptz_session_do_calibration_to(
                    PT_MOTOR_DEFAULT_PAN_STEP, PT_MOTOR_DEFAULT_TILT_STEP);

                s_abort = false;
                pt_ptz_session_leave(PT_PTZ_STATE_CALIB);
                s_boot_cal_done = true;
                LOGI("boot calibration done result=%d\r\n", (int)result);
            }
        } else if (s_state == PT_PTZ_STATE_CRUISE) {
            if (s_cruise_stop || s_abort) {
                (void)pt_motor_stop();
                s_cruise_active = false;
                s_abort = false;
                pt_ptz_session_leave(PT_PTZ_STATE_CRUISE);
                if (s_done_cb != NULL) {
                    s_done_cb(PT_PTZ_JOB_DONE_CRUISE_STOP, 0u,
                              PT_PTZ_RESULT_OK);
                }
            } else {
                pt_ptz_session_do_cruise_step();
            }
        } else if (s_state == PT_PTZ_STATE_IDLE && pt_ptz_session_cruise_due()) {
            (void)pt_ptz_session_enter(PT_PTZ_STATE_CRUISE);
        }
    }
}

bk_err_t pt_ptz_session_init(void)
{
    bk_err_t ret;

    if (s_lock != NULL) {
        return BK_OK;
    }

    ret = rtos_init_mutex(&s_lock);
    if (ret != BK_OK) {
        s_lock = NULL;
        return ret;
    }
    ret = rtos_init_semaphore(&s_wake, 1);
    if (ret != BK_OK) {
        (void)rtos_deinit_mutex(&s_lock);
        s_lock = NULL;
        return ret;
    }

    s_state = PT_PTZ_STATE_IDLE;
    s_boot_cal_pending = false;
    s_boot_cal_done = false;
    ret = rtos_create_thread(&s_thread, BEKEN_DEFAULT_WORKER_PRIORITY, "pt_ptz",
                             (beken_thread_function_t)pt_ptz_session_worker,
                             PT_PTZ_WORKER_STACK, NULL);
    if (ret != BK_OK) {
        (void)rtos_deinit_semaphore(&s_wake);
        (void)rtos_deinit_mutex(&s_lock);
        s_wake = NULL;
        s_lock = NULL;
        return ret;
    }

    /* A persisted cruise is resumed by the worker once the first calibration has
     * rebuilt the zero point, the RTC is valid and the current time falls inside
     * a configured window. */
    s_cruise.row = 0u;
    s_cruise.forward = 0u;
    s_cruise.preset_idx = (uint8_t)(PT_PRESET_NUM - 1u);

    LOGI("session ready, state=%d\r\n", (int)s_state);
    return BK_OK;
}

bk_err_t pt_ptz_session_manual_begin(void)
{
    if (s_lock == NULL) {
        return BK_ERR_STATE;
    }
    if (!pt_ptz_session_enter(PT_PTZ_STATE_MANUAL)) {
        LOGW("manual PTZ rejected: busy (state=%d)\r\n", (int)s_state);
        return BK_ERR_BUSY;
    }
    return BK_OK;
}

void pt_ptz_session_manual_end(void)
{
    if (s_lock == NULL) {
        return;
    }
    pt_ptz_session_leave(PT_PTZ_STATE_MANUAL);
}

bk_err_t pt_ptz_session_preset_save(uint8_t index, pt_preset_t *saved)
{
    pt_motor_pos_t pos;
    pt_preset_t preset;

    if (s_lock == NULL) {
        return BK_ERR_STATE;
    }
    if (index >= PT_PRESET_NUM) {
        return BK_ERR_PARAM;
    }
    if (s_state != PT_PTZ_STATE_IDLE) {
        return BK_ERR_BUSY;
    }
    if (pt_motor_get_pos(&pos) != BK_OK) {
        return BK_ERR_STATE;
    }

    preset.used = 1u;
    preset.pan = (uint16_t)pos.pan;
    preset.tilt = (uint16_t)pos.tilt;
    if (pt_settings_set_preset(index, &preset) != BK_OK) {
        return BK_FAIL;
    }

    if (saved != NULL) {
        *saved = preset;
    }
    LOGI("preset %u saved: pan=%u tilt=%u\r\n", index, preset.pan, preset.tilt);
    pt_state_store_notify_command_field("ptz.presets");
    return BK_OK;
}

bk_err_t pt_ptz_session_preset_delete(uint8_t index)
{
    pt_preset_t preset;

    if (s_lock == NULL) {
        return BK_ERR_STATE;
    }
    if (index >= PT_PRESET_NUM) {
        return BK_ERR_PARAM;
    }
    if (s_state != PT_PTZ_STATE_IDLE) {
        return BK_ERR_BUSY;
    }

    os_memset(&preset, 0, sizeof(preset));
    if (pt_settings_set_preset(index, &preset) != BK_OK) {
        return BK_FAIL;
    }
    LOGI("preset %u deleted\r\n", index);
    pt_state_store_notify_command_field("ptz.presets");
    return BK_OK;
}

bk_err_t pt_ptz_session_preset_goto(uint8_t index)
{
    pt_preset_t preset;

    if (s_lock == NULL) {
        return BK_ERR_STATE;
    }
    if (index >= PT_PRESET_NUM) {
        return BK_ERR_PARAM;
    }
    if (pt_settings_get_preset(index, &preset) != BK_OK || preset.used == 0u) {
        return BK_ERR_PARAM;
    }
    if (!pt_ptz_session_enter(PT_PTZ_STATE_PRESET)) {
        return BK_ERR_BUSY;
    }

    if (rtos_lock_mutex(&s_lock) != BK_OK) {
        pt_ptz_session_leave(PT_PTZ_STATE_PRESET);
        return BK_ERR_STATE;
    }
    s_abort = false;
    s_job_index = index;
    s_job = PT_PTZ_JOB_PRESET;
    (void)rtos_unlock_mutex(&s_lock);
    pt_ptz_session_wake();
    return BK_OK;
}

bk_err_t pt_ptz_session_cruise_configure(bool enabled, uint8_t mode,
                                         const pt_cruise_t *windows)
{
    bool fresh = false;

    if (s_lock == NULL) {
        return BK_ERR_STATE;
    }
    if (windows == NULL ||
        (mode != PT_PTZ_CRUISE_MODE_PANORAMA &&
         mode != PT_PTZ_CRUISE_MODE_PRESET)) {
        return BK_ERR_PARAM;
    }
    if (enabled && !s_boot_cal_done) {
        LOGW("cruise enable rejected: boot calibration pending\r\n");
        return BK_ERR_BUSY;
    }

    if (enabled) {
        /* Re-sending the configuration while already cruising only updates the
         * parameters: it is the same owner, not a conflict. */
        if (s_state != PT_PTZ_STATE_CRUISE) {
            if (!pt_ptz_session_enter(PT_PTZ_STATE_CRUISE)) {
                LOGW("cruise rejected: busy (state=%d)\r\n", (int)s_state);
                return BK_ERR_BUSY;
            }
            fresh = true;
        }
    }

    (void)pt_settings_set_cruise(windows);
    (void)pt_settings_set_u8(PT_SLOT_CRUISE_MODE, mode);
    (void)pt_settings_set_u8(PT_SLOT_CRUISE_ENABLE, enabled ? 1u : 0u);

    if (enabled) {
        if (fresh) {
            s_cruise.row = 0u;
            s_cruise.forward = 0u;
            s_cruise.preset_idx = (uint8_t)(PT_PRESET_NUM - 1u);
        }
        s_abort = false;
        s_cruise_stop = false;
        pt_ptz_session_wake();
        LOGI("cruise started: mode=%u\r\n", mode);
    } else {
        /* Only a running cruise owns the motor; don't disturb calibration or
         * a preset move when cruise.stop arrives. The worker leaves CRUISE on
         * its next poll. */
        s_cruise_stop = true;
        if (s_state == PT_PTZ_STATE_CRUISE) {
            (void)pt_motor_stop();
        }
        pt_ptz_session_wake();
        LOGI("cruise stop requested\r\n");
    }
    pt_state_store_notify_command_field("ptz.cruise.enabled");
    return BK_OK;
}

void pt_ptz_session_cruise_get(bool *enabled, uint8_t *mode,
                               pt_cruise_t *windows)
{
    if (enabled != NULL) {
        *enabled = pt_settings_get_u8(PT_SLOT_CRUISE_ENABLE) != 0u;
    }
    if (mode != NULL) {
        *mode = pt_settings_get_u8(PT_SLOT_CRUISE_MODE);
    }
    if (windows != NULL) {
        (void)pt_settings_get_cruise(windows);
    }
}

bk_err_t pt_ptz_session_calibrate(void)
{
    if (s_lock == NULL) {
        return BK_ERR_STATE;
    }
    if (!pt_ptz_session_enter(PT_PTZ_STATE_CALIB)) {
        LOGW("calibration rejected: busy (state=%d)\r\n", (int)s_state);
        return BK_ERR_BUSY;
    }

    if (rtos_lock_mutex(&s_lock) != BK_OK) {
        pt_ptz_session_leave(PT_PTZ_STATE_CALIB);
        return BK_ERR_STATE;
    }
    s_abort = false;
    s_job = PT_PTZ_JOB_CALIB;
    (void)rtos_unlock_mutex(&s_lock);
    pt_ptz_session_wake();
    LOGI("calibration accepted\r\n");
    return BK_OK;
}

bk_err_t pt_ptz_session_request_boot_calibration(void)
{
    if (s_lock == NULL) {
        return BK_ERR_STATE;
    }
    if (s_boot_cal_done || s_boot_cal_pending) {
        return BK_OK;
    }

    s_boot_cal_pending = true;
    pt_ptz_session_wake();
    LOGI("boot calibration requested\r\n");
    return BK_OK;
}

void pt_ptz_session_set_done_callback(pt_ptz_done_cb_t cb)
{
    s_done_cb = cb;
}

void pt_ptz_session_abort(void)
{
    s_abort = true;
    s_cruise_stop = true;
    s_cruise_active = false;
    (void)pt_motor_stop();
    pt_ptz_session_wake();
}

void pt_ptz_session_set_privacy_active(bool active)
{
    if (active) {
        pt_ptz_session_abort();
        return;
    }

    /* Clear abort only when truly idle; CALIB/PRESET/CRUISE jobs still winding
     * down clear it themselves in the worker, so an action meant to be
     * interrupted is not "released" back to completion. */
    if (s_state == PT_PTZ_STATE_IDLE) {
        s_abort = false;
    }
    s_cruise_stop = false;
    pt_ptz_session_wake();
}

pt_ptz_state_t pt_ptz_session_get_state(void)
{
    return s_state;
}

const char *pt_ptz_session_last_error(void)
{
    return s_last_error;
}

bool pt_ptz_session_can_follow(void)
{
    /* Privacy must keep the mechanism still even if a follow frame is still
     * in flight while the pipeline is being torn down. */
    return !pt_privacy_service_is_active() && s_state == PT_PTZ_STATE_IDLE;
}

bool pt_ptz_session_is_calibrating(void)
{
    /* A requested-but-not-started boot calibration counts as calibrating: the
     * position is not trustworthy yet and privacy must not abort the sweep. */
    return s_state == PT_PTZ_STATE_CALIB ||
           (s_boot_cal_pending && !s_boot_cal_done);
}

bool pt_ptz_session_is_cruising(void)
{
    return s_state == PT_PTZ_STATE_CRUISE && s_cruise_active;
}

bool pt_ptz_session_is_busy(void)
{
    return s_state == PT_PTZ_STATE_PRESET ||
           s_state == PT_PTZ_STATE_CRUISE ||
           s_state == PT_PTZ_STATE_CALIB;
}
