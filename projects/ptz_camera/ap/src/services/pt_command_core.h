#pragma once

#include <stdbool.h>
#include <stddef.h>

#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

/* MQTT command core: parse ipc.* commands, execute serially, reply with a single
 * result, and push state. */
bk_err_t pt_command_core_init(void);

/* Called when MQTT receives a command topic; the payload is copied and posted to
 * the command queue. */
void pt_command_core_on_payload(const void *payload, size_t len);

/* MQTT link change: clear pending commands when the link drops. */
void pt_command_core_link_changed(bool connected);

#ifdef __cplusplus
}
#endif
