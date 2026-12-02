#pragma once

#include <stdbool.h>
#include <common/bk_err.h>

#include "ipc_device_control.h"
#include "pt_sd_storage_service.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*pt_device_control_format_done_cb_t)(
    pt_sd_format_result_t result, void *user);

bk_err_t pt_device_control_init(void);
/* Shared by CTRL and MQTT; returns once the worker owns the format. */
ipc_device_ctrl_status_t pt_device_control_format_start(
    pt_device_control_format_done_cb_t cb, void *user);
/* Graceful reboot without a CTRL response; caller must answer first. */
ipc_device_ctrl_status_t pt_device_control_reboot_start(void);
/* Factory reset on the dedicated reboot worker: stops and finalizes recording
 * and audio, clears the saved profile, then reboots. Non-blocking; returns as
 * soon as the worker owns the request. */
ipc_device_ctrl_status_t pt_device_control_factory_reset_start(void);
/* APP unbind: same clear-and-reboot body as the long-press factory reset, but
 * the worker waits for the MQTT reply to drain before tearing the network
 * down. Non-blocking; returns as soon as the worker owns the request. */
ipc_device_ctrl_status_t pt_device_control_unbind_start(void);
bk_err_t pt_device_control_set_smart_enabled(bool enabled);
bk_err_t pt_device_control_get_smart_enabled(bool *enabled);
bk_err_t pt_device_control_set_alarm_sound_enabled(bool enabled);
bk_err_t pt_device_control_get_alarm_sound_enabled(bool *enabled);
bk_err_t pt_device_control_set_motion_enabled(bool enabled);
bk_err_t pt_device_control_get_motion_enabled(bool *enabled);

#ifdef __cplusplus
}
#endif
