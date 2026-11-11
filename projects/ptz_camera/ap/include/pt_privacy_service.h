#pragma once

#include <stdbool.h>

#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Image privacy mode. The persisted slot is the single source of truth; this
 * module serializes the runtime transition between the RPC/MQTT thread and the
 * state machine task.
 */

typedef enum {
    PT_PRIVACY_STATE_IDLE = 0,   /* settled, pipeline matches the setting */
    PT_PRIVACY_STATE_ENTERING,   /* target=on, pipeline tearing down */
    PT_PRIVACY_STATE_EXITING,    /* target=off, pipeline rebuilding */
    PT_PRIVACY_STATE_ERROR,      /* transition failed, pipeline state unknown */
} pt_privacy_state_t;

/* Create the transition primitives. Called once after pt_settings_init(). */
bk_err_t pt_privacy_service_init(void);

/* Current user setting, read from the persisted configuration. */
bool pt_privacy_service_is_enabled(void);

/*
 * Runtime gate: enabled or a transition is in progress or failed. Media paths
 * must use this, not is_enabled(), so that entering/exiting/error never expose
 * a partially torn-down pipeline.
 */
bool pt_privacy_service_is_active(void);

pt_privacy_state_t pt_privacy_service_get_state(void);
const char *pt_privacy_service_state_name(pt_privacy_state_t state);

/*
 * Persist the setting and, while the device is WORKING, run the pipeline
 * transition. Returns after the state machine reports completion; busy while
 * another transition is in progress. The setting is committed first and is not
 * rolled back when the runtime transition fails.
 */
bk_err_t pt_privacy_service_set(bool enabled);

/* Called by the state machine at the end of a transition. */
void pt_privacy_service_notify_result(bk_err_t result);

#ifdef __cplusplus
}
#endif
