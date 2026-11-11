#pragma once

#include <stdbool.h>

#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Image privacy mode. The persisted slot is the single source of truth; this
 * module only serializes the runtime transition between the RPC thread and the
 * state machine task.
 */

/* Create the transition primitives. Called once after pt_settings_init(). */
bk_err_t pt_privacy_service_init(void);

/* Current user setting, read from the persisted configuration. */
bool pt_privacy_service_is_enabled(void);

/*
 * Persist the setting and, while the device is WORKING, run the pipeline
 * transition. Returns after the state machine reports completion; busy while
 * another transition is in progress.
 */
bk_err_t pt_privacy_service_set(bool enabled);

/* Called by the state machine at the end of a transition. */
void pt_privacy_service_notify_result(bk_err_t result);

#ifdef __cplusplus
}
#endif
