#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <common/bk_err.h>
#include "pt_state_types.h"

#ifdef __cplusplus
extern "C" {
#endif

bk_err_t pt_monitor_service_init(void);
bk_err_t pt_monitor_service_deinit(void);
bk_err_t pt_monitor_service_handle(const pt_command_t *cmd);
bk_err_t pt_monitor_service_set_person_enabled(bool enabled);
bk_err_t pt_monitor_service_get_person_enabled(bool *enabled);
bk_err_t pt_monitor_service_set_alarm_sound_enabled(bool enabled);
bk_err_t pt_monitor_service_get_alarm_sound_enabled(bool *enabled);
bool pt_monitor_service_is_running(void);

#ifdef __cplusplus
}
#endif
