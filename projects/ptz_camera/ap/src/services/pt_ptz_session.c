#include "pt_ptz_session.h"

#include <stddef.h>
#include <sys/time.h>
#include <time.h>

#include <components/log.h>
#include <driver/aon_rtc.h>
#include <os/mem.h>
#include <os/os.h>

#include "pt_motor.h"
#include "pt_settings.h"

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

static void pt_ptz_session_do_calibration(void)
{
    pt_motor_pos_t saved;
    bk_err_t ret;

    if (pt_motor_get_pos(&saved) != BK_OK) {
        LOGE("calibration skipped: motor not ready\r\n");
        return;
    }

    LOGI("calibration start: saved pan=%d tilt=%d\r\n", saved.pan, saved.tilt);
    pt_motor_set_self_check_fast(true);
    ret = pt_motor_self_check();
    if (ret == BK_OK) {
        ret = pt_motor_wait_idle(PT_PTZ_CALIB_TIMEOUT_MS);
    }
    if (ret == BK_OK) {
        ret = pt_motor_go_pos(saved.pan, saved.tilt);
    }
    if (ret == BK_OK) {
        ret = pt_motor_wait_idle(PT_PTZ_CALIB_TIMEOUT_MS);
    }
    pt_motor_set_self_check_fast(false);

    if (ret != BK_OK) {
        LOGW("calibration finished with error: %d\r\n", ret);
    } else {
        LOGI("calibration done: pan=%d tilt=%d\r\n", saved.pan, saved.tilt);
    }
}

static void pt_ptz_session_do_goto_preset(uint8_t index)
{
    pt_preset_t preset;
    bk_err_t ret;

    if (pt_settings_get_preset(index, &preset) != BK_OK || preset.used == 0u) {
        LOGE("gotoPreset %u rejected: slot is empty\r\n", index);
        return;
    }

    ret = pt_motor_go_pos(preset.pan, preset.tilt);
    if (ret == BK_OK) {
        (void)pt_motor_wait_idle(PT_PTZ_MOVE_TIMEOUT_MS);
    }
    LOGI("gotoPreset %u: pan=%u tilt=%u ret=%d\r\n",
         index, preset.pan, preset.tilt, ret);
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
        rtos_delay_milliseconds(PT_PTZ_CRUISE_RETRY_MS);
        return;
    }

    s_cruise.preset_idx = next;
    (void)pt_motor_go_pos(preset.pan, preset.tilt);
    (void)pt_motor_wait_idle(PT_PTZ_MOVE_TIMEOUT_MS);
    rtos_delay_milliseconds(PT_PTZ_CRUISE_DWELL_MS);
}

static void pt_ptz_session_cruise_panorama(void)
{
    pt_motor_pos_t pos;
    int tilt;
    int target;

    if (pt_motor_get_pos(&pos) != BK_OK) {
        rtos_delay_milliseconds(PT_PTZ_CRUISE_RETRY_MS);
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
    (void)pt_motor_wait_idle(PT_PTZ_MOVE_TIMEOUT_MS);
    rtos_delay_milliseconds(PT_PTZ_CRUISE_DWELL_MS);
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
        rtos_delay_milliseconds(PT_PTZ_CRUISE_RETRY_MS);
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

    if (s_cruise_stop || pt_settings_get_u8(PT_SLOT_CRUISE_ENABLE) == 0u) {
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
            pt_ptz_session_do_calibration();
            pt_ptz_session_leave(PT_PTZ_STATE_CALIB);
        } else if (job == PT_PTZ_JOB_PRESET) {
            pt_ptz_session_do_goto_preset(index);
            pt_ptz_session_leave(PT_PTZ_STATE_PRESET);
        } else if (s_state == PT_PTZ_STATE_CRUISE) {
            if (s_cruise_stop) {
                (void)pt_motor_stop();
                s_cruise_active = false;
                pt_ptz_session_leave(PT_PTZ_STATE_CRUISE);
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

    /* A persisted cruise is resumed by the worker as soon as the RTC is valid
     * and the current time falls inside a configured window. */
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
        s_cruise_stop = false;
        pt_ptz_session_wake();
        LOGI("cruise started: mode=%u\r\n", mode);
    } else {
        /* The worker leaves CRUISE after the current step, so the motor is
         * never stopped from the RPC thread. */
        s_cruise_stop = true;
        LOGI("cruise stop requested\r\n");
    }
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
    s_job = PT_PTZ_JOB_CALIB;
    (void)rtos_unlock_mutex(&s_lock);
    pt_ptz_session_wake();
    LOGI("calibration accepted\r\n");
    return BK_OK;
}

bool pt_ptz_session_can_follow(void)
{
    return s_state == PT_PTZ_STATE_IDLE;
}

bool pt_ptz_session_is_calibrating(void)
{
    return s_state == PT_PTZ_STATE_CALIB;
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
