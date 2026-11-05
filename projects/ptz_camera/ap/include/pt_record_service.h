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

#ifdef __cplusplus
}
#endif
