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

bk_err_t pt_ptz_session_init(void);

/* Manual PTZ: IDLE -> MANUAL. Repeated calls while already MANUAL are accepted
 * so the APP can re-issue a move before the previous one finishes. */
bk_err_t pt_ptz_session_manual_begin(void);
void pt_ptz_session_manual_end(void);

/* Preset points: coordinates are read from / written to the device only. */
bk_err_t pt_ptz_session_preset_save(uint8_t index, pt_preset_t *saved);
bk_err_t pt_ptz_session_preset_delete(uint8_t index);
/* Asynchronous: returns once the jump is queued, the worker drives the motor. */
bk_err_t pt_ptz_session_preset_goto(uint8_t index);

/* Cruise configuration. Enabling is only accepted from IDLE; disabling is
 * always accepted and takes effect after the current step. */
bk_err_t pt_ptz_session_cruise_configure(bool enabled, uint8_t mode,
                                         const pt_cruise_t *windows);
void pt_ptz_session_cruise_get(bool *enabled, uint8_t *mode,
                               pt_cruise_t *windows);

/* Asynchronous: returns once queued. Rebuilds the zero point (same sequence as
 * the boot self-check) and returns to the pre-calibration position. */
bk_err_t pt_ptz_session_calibrate(void);

/* True only while IDLE: PRESET / CRUISE / CALIB suppress follow pulses so an
 * internal module cannot stop or fight the motor behind the owner's back. */
bool pt_ptz_session_can_follow(void);
/* True only while the calibration sequence is running. */
bool pt_ptz_session_is_calibrating(void);
/* True only while cruise is inside an active time window and actually moving. */
bool pt_ptz_session_is_cruising(void);
/* True for PRESET / CRUISE / CALIB: switches that reconfigure the motor path
 * must answer BUSY instead of racing the owner. */
bool pt_ptz_session_is_busy(void);

#ifdef __cplusplus
}
#endif
