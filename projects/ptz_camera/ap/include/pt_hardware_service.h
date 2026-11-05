#pragma once

#include <stdbool.h>
#include <common/bk_err.h>
#include "pt_state_types.h"

#ifdef __cplusplus
extern "C" {
#endif

bk_err_t pt_hardware_service_init(void);
bk_err_t pt_hardware_service_deinit(void);
bk_err_t pt_hardware_service_handle(const pt_command_t *cmd);
bool pt_hardware_service_camera_is_on(void);
/* Re-apply the persisted flip switch to the sensor and the motor view. */
void pt_hardware_service_view_flip_reload(void);
/* Re-apply the persisted anti-flicker mode to the running ISP. No-op while the
 * camera is off; the value is applied again on the next turn-on. */
bk_err_t pt_hardware_service_anti_flicker_reload(void);

#ifdef __cplusplus
}
#endif
