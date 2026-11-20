#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PT_SOUND_SENS_LOW  (0U)
#define PT_SOUND_SENS_HIGH (1U)

bk_err_t pt_sound_service_init(void);
void pt_sound_service_deinit(void);

bk_err_t pt_sound_service_get_enabled(bool *enabled);
bk_err_t pt_sound_service_set_enabled(bool enabled, bool *final_enabled);

bk_err_t pt_sound_service_get_sensitivity(uint8_t *level);
bk_err_t pt_sound_service_set_sensitivity(uint8_t level, uint8_t *final_level);

#ifdef __cplusplus
}
#endif
