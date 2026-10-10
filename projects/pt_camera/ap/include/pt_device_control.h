#pragma once

#include <stdbool.h>
#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

bk_err_t pt_device_control_init(void);
bk_err_t pt_device_control_set_person_enabled(bool enabled);
bk_err_t pt_device_control_get_person_enabled(bool *enabled);
bk_err_t pt_device_control_set_smart_enabled(bool enabled);
bk_err_t pt_device_control_get_smart_enabled(bool *enabled);
bk_err_t pt_device_control_set_alarm_sound_enabled(bool enabled);
bk_err_t pt_device_control_get_alarm_sound_enabled(bool *enabled);

#ifdef __cplusplus
}
#endif
