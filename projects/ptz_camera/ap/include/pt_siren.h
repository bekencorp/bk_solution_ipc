#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Siren policy layer.
 *
 * There are two kinds of siren sessions and both share the same 1.5 s PCM
 * fragment looped by prompt_tone:
 *   - manual: started by the APP through ipc.siren.setState;
 *   - local:  started by the alarm linkage, either motion or sound detection.
 * Both use the same configurable length, see pt_siren_get_duration.
 * Manual takes over a running local session.  A local trigger is ignored while
 * any session is already playing, so overlapping motion/sound events do not
 * extend or restart the window.  The running state is never persisted and never
 * reported by the device; the APP re-reads it with ipc.siren.getState when it
 * enters the page.
 */

/* Configurable siren length, stored in seconds in one settings slot. */
#define PT_SIREN_MIN_SEC   10U
#define PT_SIREN_MAX_SEC   240U

bk_err_t pt_siren_init(void);

/* Manual siren: true starts a session, false stops any running session
 * (manual or motion).
 * BK_ERR_BUSY when talk owns the speaker or the speaker cannot be acquired.
 * Repeated true is idempotent (no re-timing); a running motion session is
 * taken over and restarted with a fresh window. */
bk_err_t pt_siren_set(bool on);

/* Reports whether any siren session is playing, manual or motion. */
bk_err_t pt_siren_get(bool *on);

/* Motion linkage trigger, ignores the request while talk is active, while
 * alarmSound is off, or while another siren session is already playing. */
void pt_siren_on_motion(void);

/* Sound detection linkage trigger, same policy as pt_siren_on_motion: it also
 * honours the shared alarmSound switch. */
void pt_siren_on_sound(void);

/* alarmSound turned off: stops the local linkage session only, the manual one
 * keeps playing. */
void pt_siren_auto_stop(void);

/* Shared session length, used by both the manual and the motion session.
 * get returns the value actually in use (clamped to the valid range).
 * set returns BK_ERR_PARAM outside [PT_SIREN_MIN_SEC, PT_SIREN_MAX_SEC].
 * A change applies to the next session, a running one keeps its window.
 * The sound is one ~1.5 s fragment looped by prompt_tone and the loop always
 * ends on a fragment boundary, so a session may run up to one fragment plus
 * gap (~1.7 s) longer than the configured value instead of being cut off. */
bk_err_t pt_siren_get_duration(uint16_t *sec);
bk_err_t pt_siren_set_duration(uint16_t sec);

#ifdef __cplusplus
}
#endif
