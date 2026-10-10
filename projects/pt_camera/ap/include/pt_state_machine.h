#pragma once

#include <common/bk_err.h>
#include "pt_state_types.h"

#ifdef __cplusplus
extern "C" {
#endif

bk_err_t pt_state_machine_init(void);
bk_err_t pt_state_machine_start(void);
bk_err_t pt_state_machine_deinit(void);

bk_err_t pt_state_machine_post_event(pt_event_id_t id,
                                     int result,
                                     void *data,
                                     uint32_t data_len);
bk_err_t pt_state_machine_post_simple_event(pt_event_id_t id);
bk_err_t pt_state_machine_set_state(pt_state_t state);

pt_state_t pt_state_machine_get_state(void);
const char *pt_state_machine_state_name(pt_state_t state);
const char *pt_state_machine_event_name(pt_event_id_t event);

#ifdef __cplusplus
}
#endif
