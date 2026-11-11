#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <common/bk_err.h>

#include "cJSON.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Single source of truth for state fields: reads return the current value by
 * field name, config.set applies by field name. Only field names are cached,
 * never values. */
void pt_state_store_init(void);

uint32_t pt_state_store_revision(void);

/* Config commit: emits no state, revision +1. */
void pt_state_store_commit(void);

bool pt_state_store_is_config(const char *name);
/* Apply one config field (image.privacy is handled by the caller through the
 * async privacy service, not here). Returns BK_OK on success. */
bk_err_t pt_state_store_apply_config(const char *name, const cJSON *value);

/* Build a field object from names; NULL or an empty array returns all fields.
 * Unknown fields return NULL and report the field name via bad_field (may be
 * NULL). */
cJSON *pt_state_store_fields_json(const cJSON *names, const char **bad_field);

/* Read the current value of one field; unknown fields return NULL. Caller must
 * cJSON_Delete. */
cJSON *pt_state_store_field_json(const char *name);

/* Trigger a coalesced push after a field change (100 ms window). Fields not in
 * the push list are ignored. notify_field means a device-initiated change
 * (cause="device"); notify_command_field means a command-triggered change
 * (cause="command"). */
void pt_state_store_notify_field(const char *name);
void pt_state_store_notify_command_field(const char *name);

/* Push pending fields immediately; used at completion points that must send the
 * final state before the result. */
void pt_state_store_flush(void);

/* state.get snapshot reads and result enqueue must be serialized with state
 * pushes. */
void pt_state_store_lock_publish(void);
void pt_state_store_unlock_publish(void);

/* Register the state push callback; ownership of fields transfers to the
 * callback; cause is "command" or "device". */
typedef void (*pt_state_store_publish_cb_t)(cJSON *fields, uint32_t revision,
                                            const char *cause);
void pt_state_store_set_publish_cb(pt_state_store_publish_cb_t cb);

#ifdef __cplusplus
}
#endif
