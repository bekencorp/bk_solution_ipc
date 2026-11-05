#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <common/bk_err.h>
#include "pt_settings.h"
#include "pt_state_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PT_LIGHT_MODE_DAY = 0,
    PT_LIGHT_MODE_NIGHT_IR,
    PT_LIGHT_MODE_SMART_WHITE,
    PT_LIGHT_MODE_MAX,
    PT_LIGHT_MODE_UNKNOWN = PT_LIGHT_MODE_MAX,
} pt_light_mode_t;

typedef struct {
    bool initialized;
    bool isp_ready;
    bool smart_enabled;
    bool is_dark;       /* latched day/night detection result */
    bool ir_led_on;
    bool white_led_on;
    int8_t ircut_night; /* -1 unknown, 0 day path, 1 night path */
    pt_night_vision_t night_vision;
    pt_light_mode_t applied_mode;
} pt_light_status_t;

typedef void (*pt_light_transition_cb_t)(bool begin, void *user_data);

void pt_light_service_set_transition_callback(pt_light_transition_cb_t callback,
                                              void *user_data);
bk_err_t pt_light_service_init(void);
bk_err_t pt_light_service_deinit(void);
bk_err_t pt_light_service_handle(const pt_command_t *cmd);

bk_err_t pt_light_service_set_mode(pt_light_mode_t mode);
pt_light_mode_t pt_light_service_get_mode(void);
bk_err_t pt_light_service_set_smart_enabled(bool enabled);
bk_err_t pt_light_service_get_smart_enabled(bool *enabled);
/* Night vision override: auto = luminance driven (default), on = force IR,
 * off = force color/day path. Persisted in PT_SLOT_NIGHT_VISION. */
bk_err_t pt_light_service_set_night_vision(pt_night_vision_t mode);
bk_err_t pt_light_service_get_night_vision(pt_night_vision_t *mode);
bk_err_t pt_light_service_get_status(pt_light_status_t *status);
bk_err_t pt_light_service_get_luminance(uint32_t *luminance);

const char *pt_light_service_mode_name(pt_light_mode_t mode);

#ifdef __cplusplus
}
#endif
