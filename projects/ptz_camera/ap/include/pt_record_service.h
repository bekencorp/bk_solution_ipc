#pragma once

#include <stdbool.h>
#include <common/bk_err.h>
#include "ipc_device_control.h"

#ifdef __cplusplus
extern "C" {
#endif

bk_err_t pt_record_service_init(void);
bk_err_t pt_record_service_deinit(void);

void pt_record_service_set_working(bool working);
void pt_record_service_set_source_ready(bool ready);
void pt_record_service_set_wifi_ready(void);
void pt_record_service_set_motion(bool active);
void pt_record_service_request_reevaluate(void);
bk_err_t pt_record_service_reevaluate(void);
bk_err_t pt_record_service_stop(void);
bk_err_t pt_record_service_set_format_gate(bool enabled);

ipc_device_ctrl_status_t pt_record_service_get_mode(ipc_record_mode_t *mode);
ipc_device_ctrl_status_t pt_record_service_set_mode(
    ipc_record_mode_t mode, ipc_record_mode_t *final_mode);

/* Master record switch: off stops and finalizes, on restores the saved mode. */
ipc_device_ctrl_status_t pt_record_service_get_enable(bool *enabled);
ipc_device_ctrl_status_t pt_record_service_set_enable(bool enabled,
                                                      bool *final_enabled);
/* Same as set_enable, but disabling waits for the current clip to finalize. */
ipc_device_ctrl_status_t pt_record_service_set_enable_sync(bool enabled,
                                                           bool *final_enabled);

/*
 * Delete finalized clips asynchronously. utc_list holds utc_start values taken
 * from playback.queryRange; the day of each clip is derived from the timestamp.
 * Recording is not stopped. Returns OK once accepted; the work runs on pt_state.
 * BUSY while another delete request is pending or a requested clip is held by
 * playback. Future days are rejected.
 */
ipc_device_ctrl_status_t pt_record_service_delete_clips(const uint32_t *utc_list,
                                                         uint32_t count,
                                                         uint32_t *out_count);

/* True while a delete request is queued or its SD writes are running. */
bool pt_record_service_delete_active(void);

#ifdef __cplusplus
}
#endif
