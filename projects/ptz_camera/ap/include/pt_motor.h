#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PT_MOTOR_MAX_PAN_STEP   4050
#define PT_MOTOR_MAX_TILT_STEP  1100
#define PT_MOTOR_DEFAULT_PAN_STEP   (PT_MOTOR_MAX_PAN_STEP / 2)
#define PT_MOTOR_DEFAULT_TILT_STEP  (PT_MOTOR_MAX_TILT_STEP / 2)

typedef enum {
    PT_MOTOR_DIR_UP = 0,
    PT_MOTOR_DIR_RIGHT_UP,
    PT_MOTOR_DIR_RIGHT,
    PT_MOTOR_DIR_RIGHT_DOWN,
    PT_MOTOR_DIR_DOWN,
    PT_MOTOR_DIR_LEFT_DOWN,
    PT_MOTOR_DIR_LEFT,
    PT_MOTOR_DIR_LEFT_UP,
} pt_motor_dir_t;

/* Image orientation: off, 180-degree flip or left-right mirror. */
typedef enum {
    PT_VIEW_MODE_OFF = 0,
    PT_VIEW_MODE_FLIP_180 = 1,
    PT_VIEW_MODE_MIRROR = 2,
} pt_view_mode_t;

typedef struct {
    int pan;
    int tilt;
    int pan_goal;
    int tilt_goal;
    uint8_t pan_running;
    uint8_t tilt_running;
} pt_motor_pos_t;

typedef void (*pt_motor_idle_cb_t)(void *user_data);

bk_err_t pt_motor_init(void);
bk_err_t pt_motor_deinit(void);
bk_err_t pt_motor_move(pt_motor_dir_t dir);
bk_err_t pt_motor_move_steps(pt_motor_dir_t dir, uint32_t steps);
/* View-orientation helpers: callers pass screen directions, the physical
 * motor direction is remapped according to the image orientation. */
pt_view_mode_t pt_view_mode_from_u8(uint8_t value);
void pt_motor_set_view_mode(pt_view_mode_t mode);
pt_motor_dir_t pt_motor_view_dir(pt_motor_dir_t dir);
bk_err_t pt_motor_view_move_steps(pt_motor_dir_t dir, uint32_t steps);
bk_err_t pt_motor_go_pos(int pan, int tilt);
bk_err_t pt_motor_self_check(void);
bk_err_t pt_motor_stop(void);
bk_err_t pt_motor_get_pos(pt_motor_pos_t *pos);
bk_err_t pt_motor_wait_idle(uint32_t timeout_ms);
void pt_motor_set_self_check_fast(bool enabled);
void pt_motor_register_idle_callback(pt_motor_idle_cb_t callback,
                                     void *user_data);

#ifdef __cplusplus
}
#endif
