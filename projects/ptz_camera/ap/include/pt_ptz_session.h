#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <common/bk_err.h>

#include "pt_motor.h"
#include "pt_settings.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Single-owner arbitration for the PTZ mechanism.
 *
 * Only one of MANUAL / PRESET / CRUISE / CALIB may hold the motor at a time.
 * Every conflicting request is rejected with BK_ERR_BUSY instead of preempting
 * the current owner. Auto-follow is not a state: it keeps pulsing only while
 * pt_ptz_session_can_follow() returns true. */
typedef enum {
    PT_PTZ_STATE_IDLE = 0,
    PT_PTZ_STATE_MANUAL,
    PT_PTZ_STATE_PRESET,
    PT_PTZ_STATE_CRUISE,
    PT_PTZ_STATE_CALIB,
} pt_ptz_state_t;

#define PT_PTZ_CRUISE_MODE_PANORAMA  0
#define PT_PTZ_CRUISE_MODE_PRESET    1

typedef enum {
    PT_PTZ_RESULT_OK = 0,
    PT_PTZ_RESULT_TIMEOUT,
    PT_PTZ_RESULT_INTERRUPTED,
    PT_PTZ_RESULT_FAILED,
} pt_ptz_result_t;

typedef enum {
    PT_PTZ_JOB_DONE_CALIB = 0,
    PT_PTZ_JOB_DONE_PRESET,
    PT_PTZ_JOB_DONE_CRUISE_STOP,
} pt_ptz_done_job_t;

/* Worker completion for asynchronous commands. Called from the PTZ worker. */
typedef void (*pt_ptz_done_cb_t)(pt_ptz_done_job_t job, uint8_t index,
                                 pt_ptz_result_t result);

bk_err_t pt_ptz_session_init(void);

void pt_ptz_session_set_done_callback(pt_ptz_done_cb_t cb);
/* Stop the current job/cruise and send the motor idle immediately. */
void pt_ptz_session_abort(void);
/* Privacy gate: entering aborts and holds cruise, exiting re-enables it. */
void pt_ptz_session_set_privacy_active(bool active);
pt_ptz_state_t pt_ptz_session_get_state(void);
const char *pt_ptz_session_last_error(void);

/* Manual PTZ: IDLE -> MANUAL. Repeated calls while already MANUAL are accepted
 * so the APP can re-issue a move before the previous one finishes. */
bk_err_t pt_ptz_session_manual_begin(void);
void pt_ptz_session_manual_end(void);

/* Preset points: coordinates are read from / written to the device only. */
bk_err_t pt_ptz_session_preset_save(uint8_t index, pt_preset_t *saved);
bk_err_t pt_ptz_session_preset_delete(uint8_t index);
/* Asynchronous: returns once the jump is queued, the worker drives the motor. */
bk_err_t pt_ptz_session_preset_goto(uint8_t index);

/* Cruise configuration. Enabling is only accepted from IDLE after the one-shot
 * boot calibration completed; disabling is always accepted. It only stops the
 * motor when a cruise actually holds it, so calibration / preset moves are not
 * disturbed. */
bk_err_t pt_ptz_session_cruise_configure(bool enabled, uint8_t mode,
                                         const pt_cruise_t *windows);
void pt_ptz_session_cruise_get(bool *enabled, uint8_t *mode,
                               pt_cruise_t *windows);

/* Asynchronous: returns once queued. Rebuilds the zero point (same sequence as
 * the boot self-check) and returns to the pre-calibration position. */
bk_err_t pt_ptz_session_calibrate(void);

/* One-shot boot calibration: sweep to the zero point, then return to the fixed
 * center position. The request is served by the PTZ worker once the mechanism
 * is idle; cruise and cruise configuration stay disabled until it completes. */
bk_err_t pt_ptz_session_request_boot_calibration(void);

/* True only while IDLE and not in privacy: PRESET / CRUISE / CALIB suppress
 * follow pulses so an internal module cannot stop or fight the motor behind
 * the owner's back. */
bool pt_ptz_session_can_follow(void);
/* True while the calibration sequence is running or a boot calibration is
 * pending. */
bool pt_ptz_session_is_calibrating(void);
/* True only while cruise is inside an active time window and actually moving. */
bool pt_ptz_session_is_cruising(void);
/* True for PRESET / CRUISE / CALIB: switches that reconfigure the motor path
 * must answer BUSY instead of racing the owner. */
bool pt_ptz_session_is_busy(void);

#ifdef __cplusplus
}
#endif
