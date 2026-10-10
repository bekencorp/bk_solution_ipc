#pragma once

#include <stdbool.h>
#include <common/bk_err.h>
#include "pt_state_types.h"

#ifdef __cplusplus
extern "C" {
#endif

bk_err_t pt_qr_provision_service_init(void);
bk_err_t pt_qr_provision_service_deinit(void);
bk_err_t pt_qr_provision_service_handle(const pt_command_t *cmd);
bool pt_qr_provision_service_is_running(void);

#ifdef __cplusplus
}
#endif
