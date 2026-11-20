#include "pt_motor.h"

#include <stdbool.h>
#include <string.h>

#include <common/bk_include.h>
#include <components/log.h>
#include <driver/gpio.h>
#include <driver/gpio_types.h>
#include <os/os.h>

#define TAG "pt_motor"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define PT_MOTOR_TICK_MS       2
/* div=1 -> 2ms/step (500 steps/s), aligned with the customer T9 project's
 * measured ~2.3ms/step (435 steps/s). The previous div=3 (6ms/step) yielded
 * only 38% of T9's travel per pulse, making follow sluggish.
 * Self-check keeps div=2 (4ms/step) for fast homing. */
#define PT_MOTOR_PAN_DIV       1
#define PT_MOTOR_TILT_DIV      1
#define PT_MOTOR_SELF_CHECK_DIV 2

/* Same pin map as the Tuya PTZ reference:
 * tilt = IN1..IN4 / low nibble, pan = IN5..IN8 / high nibble.
 * pt_camera usr_gpio_cfg.h leaves GPIO32..39 as plain GPIO.
 */
static const gpio_id_t s_tilt_pins[4] = {GPIO_36, GPIO_37, GPIO_38, GPIO_39};
static const gpio_id_t s_pan_pins[4] = {GPIO_32, GPIO_33, GPIO_34, GPIO_35};
static const uint8_t s_half_steps[8] = {0x01, 0x03, 0x02, 0x06, 0x04, 0x0C, 0x08, 0x09};

typedef struct {
    beken_thread_t thread;
    volatile bool thread_running;
    volatile bool stop_thread;
    volatile bool inited;
    volatile uint8_t pan_running;
    volatile uint8_t tilt_running;
    volatile uint8_t pan_dir;
    volatile uint8_t tilt_dir;
    volatile bool self_check_fast;
    volatile bool completion_armed;
    volatile uint32_t command_generation;
    /* Timed pulse stop (T9-style follow pulse: start directional move,
     * stop on deadline) */
    volatile bool pulse_active;
    volatile uint32_t pulse_deadline_ms;
    int pan_start;
    int tilt_start;
    int pan;
    int tilt;
    int pan_goal;
    int tilt_goal;
    uint8_t pan_step_idx;
    uint8_t tilt_step_idx;
    /* GPIO write dedup: only write when value changes to avoid
     * unnecessary transition glitches */
    uint8_t last_pan_val;
    uint8_t last_tilt_val;
} pt_motor_ctx_t;

static pt_motor_ctx_t s_motor;
static pt_motor_idle_cb_t s_idle_callback;
static void *s_idle_user_data;
static volatile pt_view_mode_t s_view_mode;

static int pt_motor_clamp(int value, int min, int max)
{
    if (value < min) {
        return min;
    }
    if (value > max) {
        return max;
    }
    return value;
}

static void pt_motor_gpio_write_nibble(const gpio_id_t pins[4], uint8_t value)
{
    for (int i = 0; i < 4; i++) {
        if (value & (1u << i)) {
            bk_gpio_set_output_high(pins[i]);
        } else {
            bk_gpio_set_output_low(pins[i]);
        }
    }
}

static void pt_motor_output(uint8_t pan_val, uint8_t tilt_val)
{
    /* GPIO dedup: only write on change to avoid transition glitches
     * (aligned with T9 bk_motor.c practice) */
    if (pan_val != s_motor.last_pan_val) {
        pt_motor_gpio_write_nibble(s_pan_pins, pan_val);
        s_motor.last_pan_val = pan_val;
    }
    if (tilt_val != s_motor.last_tilt_val) {
        pt_motor_gpio_write_nibble(s_tilt_pins, tilt_val);
        s_motor.last_tilt_val = tilt_val;
    }
}

static void pt_motor_shutdown_outputs(void)
{
    pt_motor_output(0, 0);
}

static void pt_motor_step_index(uint8_t *idx, uint8_t forward)
{
    if (forward) {
        *idx = (uint8_t)((*idx + 1) & 0x07);
    } else {
        *idx = (uint8_t)((*idx + 7) & 0x07);
    }
}

static void pt_motor_worker(void *arg)
{
    (void)arg;
    uint32_t pan_tick = 0;
    uint32_t tilt_tick = 0;

    s_motor.thread_running = true;
    while (!s_motor.stop_thread) {
        bool was_running = s_motor.pan_running || s_motor.tilt_running;
        uint32_t generation = s_motor.command_generation;
        uint32_t pan_div = s_motor.self_check_fast ?
            PT_MOTOR_SELF_CHECK_DIV : PT_MOTOR_PAN_DIV;
        uint32_t tilt_div = s_motor.self_check_fast ?
            PT_MOTOR_SELF_CHECK_DIV : PT_MOTOR_TILT_DIV;
        uint8_t pan_val = 0;
        uint8_t tilt_val = 0;
        bool pulse_timeout = false;

        /* Timed pulse deadline check (T9-style follow pulse):
         * stop on expiry instead of counting to a step target */
        if (s_motor.pulse_active) {
            uint32_t now = rtos_get_time();
            if ((int32_t)(now - s_motor.pulse_deadline_ms) >= 0) {
                s_motor.pulse_active = false;
                pulse_timeout = true;
            }
        }

        if (s_motor.pan_running && !pulse_timeout &&
            (s_motor.pan != s_motor.pan_goal || s_motor.pulse_active)) {
            if (++pan_tick >= pan_div) {
                pan_tick = 0;
                if (s_motor.pan_dir) {
                    s_motor.pan++;
                } else {
                    s_motor.pan--;
                }
                s_motor.pan = pt_motor_clamp(s_motor.pan, 0, PT_MOTOR_MAX_PAN_STEP);
                pt_motor_step_index(&s_motor.pan_step_idx, s_motor.pan_dir);
            }
            pan_val = s_half_steps[s_motor.pan_step_idx];
        } else {
            s_motor.pan_running = 0;
        }

        if (s_motor.tilt_running && !pulse_timeout &&
            (s_motor.tilt != s_motor.tilt_goal || s_motor.pulse_active)) {
            if (++tilt_tick >= tilt_div) {
                tilt_tick = 0;
                if (s_motor.tilt_dir) {
                    s_motor.tilt++;
                } else {
                    s_motor.tilt--;
                }
                s_motor.tilt = pt_motor_clamp(s_motor.tilt, 0, PT_MOTOR_MAX_TILT_STEP);
                pt_motor_step_index(&s_motor.tilt_step_idx, s_motor.tilt_dir);
            }
            tilt_val = s_half_steps[s_motor.tilt_step_idx];
        } else {
            s_motor.tilt_running = 0;
        }

        /* Output the current phase value while running; power off coils
         * when stopped (dedup already suppresses redundant writes) */
        if (s_motor.pan_running || s_motor.tilt_running) {
            pt_motor_output(pan_val, tilt_val);
        } else {
            pt_motor_shutdown_outputs();
        }

        if (!s_motor.pan_running && !s_motor.tilt_running) {
            if (was_running && s_motor.completion_armed &&
                generation == s_motor.command_generation &&
                s_idle_callback != NULL) {
                s_motor.completion_armed = false;
                s_idle_callback(s_idle_user_data);
            }
        }
        rtos_delay_milliseconds(PT_MOTOR_TICK_MS);
    }

    pt_motor_shutdown_outputs();
    s_motor.thread_running = false;
    s_motor.thread = NULL;
    rtos_delete_thread(NULL);
}

static bk_err_t pt_motor_gpio_init(void)
{
    for (int i = 0; i < 4; i++) {
        bk_gpio_set_capacity(s_tilt_pins[i], 3);
        BK_RETURN_ON_ERR(bk_gpio_enable_output(s_tilt_pins[i]));
        BK_RETURN_ON_ERR(bk_gpio_set_output_low(s_tilt_pins[i]));
        bk_gpio_set_capacity(s_pan_pins[i], 3);
        BK_RETURN_ON_ERR(bk_gpio_enable_output(s_pan_pins[i]));
        BK_RETURN_ON_ERR(bk_gpio_set_output_low(s_pan_pins[i]));
    }
    return BK_OK;
}

bk_err_t pt_motor_init(void)
{
    if (s_motor.inited) {
        return BK_OK;
    }

    memset(&s_motor, 0, sizeof(s_motor));
    BK_RETURN_ON_ERR(pt_motor_gpio_init());
    s_motor.pan = PT_MOTOR_DEFAULT_PAN_STEP;
    s_motor.tilt = PT_MOTOR_DEFAULT_TILT_STEP;
    s_motor.pan_goal = s_motor.pan;
    s_motor.tilt_goal = s_motor.tilt;

    bk_err_t ret = rtos_create_thread(&s_motor.thread,
                                      BEKEN_DEFAULT_WORKER_PRIORITY,
                                      "pt_motor",
                                      (beken_thread_function_t)pt_motor_worker,
                                      2048,
                                      NULL);
    if (ret != BK_OK) {
        pt_motor_shutdown_outputs();
        return ret;
    }

    s_motor.inited = true;
    LOGI("init ok, pan=%d tilt=%d\r\n", s_motor.pan, s_motor.tilt);
    return BK_OK;
}

bk_err_t pt_motor_deinit(void)
{
    if (!s_motor.inited) {
        return BK_OK;
    }

    s_motor.stop_thread = true;
    for (int i = 0; i < 20 && s_motor.thread_running; i++) {
        rtos_delay_milliseconds(50);
    }
    pt_motor_shutdown_outputs();
    s_motor.inited = false;
    return BK_OK;
}

bk_err_t pt_motor_stop(void)
{
    if (!s_motor.inited) {
        return BK_ERR_STATE;
    }

    s_motor.command_generation++;
    s_motor.completion_armed = false;
    s_motor.pulse_active = false;
    s_motor.pan_running = 0;
    s_motor.tilt_running = 0;
    s_motor.pan_goal = s_motor.pan;
    s_motor.tilt_goal = s_motor.tilt;
    pt_motor_shutdown_outputs();
    return BK_OK;
}

bk_err_t pt_motor_go_pos(int pan, int tilt)
{
    if (!s_motor.inited) {
        return BK_ERR_STATE;
    }

    pan = pt_motor_clamp(pan, 0, PT_MOTOR_MAX_PAN_STEP);
    tilt = pt_motor_clamp(tilt, 0, PT_MOTOR_MAX_TILT_STEP);

    s_motor.command_generation++;
    s_motor.completion_armed = false;
    s_motor.pan_goal = pan;
    s_motor.tilt_goal = tilt;
    if (s_motor.pan != s_motor.pan_goal) {
        s_motor.pan_dir = s_motor.pan_goal > s_motor.pan;
        s_motor.pan_running = 1;
    }
    if (s_motor.tilt != s_motor.tilt_goal) {
        s_motor.tilt_dir = s_motor.tilt_goal > s_motor.tilt;
        s_motor.tilt_running = 1;
    }
    s_motor.completion_armed =
        s_motor.pan_running || s_motor.tilt_running;

    return BK_OK;
}

bk_err_t pt_motor_move(pt_motor_dir_t dir)
{
    int pan = s_motor.pan;
    int tilt = s_motor.tilt;

    if (!s_motor.inited) {
        return BK_ERR_STATE;
    }

    switch (dir) {
    case PT_MOTOR_DIR_UP:
        tilt = PT_MOTOR_MAX_TILT_STEP;
        break;
    case PT_MOTOR_DIR_RIGHT_UP:
        pan = PT_MOTOR_MAX_PAN_STEP;
        tilt = PT_MOTOR_MAX_TILT_STEP;
        break;
    case PT_MOTOR_DIR_RIGHT:
        pan = PT_MOTOR_MAX_PAN_STEP;
        break;
    case PT_MOTOR_DIR_RIGHT_DOWN:
        pan = PT_MOTOR_MAX_PAN_STEP;
        tilt = 0;
        break;
    case PT_MOTOR_DIR_DOWN:
        tilt = 0;
        break;
    case PT_MOTOR_DIR_LEFT_DOWN:
        pan = 0;
        tilt = 0;
        break;
    case PT_MOTOR_DIR_LEFT:
        pan = 0;
        break;
    case PT_MOTOR_DIR_LEFT_UP:
        pan = 0;
        tilt = PT_MOTOR_MAX_TILT_STEP;
        break;
    default:
        return BK_ERR_PARAM;
    }

    return pt_motor_go_pos(pan, tilt);
}

/* T9-style timed follow pulse: start a directional move (goal set to the
 * direction limit) and stop on a timer deadline. The motor runs at a
 * constant rate for the whole pulse so step spacing stays uniform,
 * avoiding the abrupt final stop of step-target driven moves.
 * Position integration still happens in the worker, so pan/tilt reflect
 * the actual travel after the pulse ends. */
bk_err_t pt_motor_move_steps(pt_motor_dir_t dir, uint32_t steps)
{
    int pan_target;
    int tilt_target;
    uint32_t pulse_ms;

    if (!s_motor.inited) {
        return BK_ERR_STATE;
    }
    if (steps == 0u) {
        return BK_ERR_PARAM;
    }

    /* Convert steps to pulse duration (2ms/step) and set the
     * direction goal to the limit position */
    pulse_ms = steps * PT_MOTOR_TICK_MS;

    switch (dir) {
    case PT_MOTOR_DIR_UP:
        pan_target = s_motor.pan;
        tilt_target = PT_MOTOR_MAX_TILT_STEP;
        s_motor.tilt_dir = 1;
        s_motor.tilt_running = 1;
        s_motor.tilt_goal = tilt_target;
        break;
    case PT_MOTOR_DIR_RIGHT_UP:
        pan_target = PT_MOTOR_MAX_PAN_STEP;
        tilt_target = PT_MOTOR_MAX_TILT_STEP;
        s_motor.pan_dir = 1;
        s_motor.pan_running = 1;
        s_motor.pan_goal = pan_target;
        s_motor.tilt_dir = 1;
        s_motor.tilt_running = 1;
        s_motor.tilt_goal = tilt_target;
        break;
    case PT_MOTOR_DIR_RIGHT:
        pan_target = PT_MOTOR_MAX_PAN_STEP;
        tilt_target = s_motor.tilt;
        s_motor.pan_dir = 1;
        s_motor.pan_running = 1;
        s_motor.pan_goal = pan_target;
        break;
    case PT_MOTOR_DIR_RIGHT_DOWN:
        pan_target = PT_MOTOR_MAX_PAN_STEP;
        tilt_target = 0;
        s_motor.pan_dir = 1;
        s_motor.pan_running = 1;
        s_motor.pan_goal = pan_target;
        s_motor.tilt_dir = 0;
        s_motor.tilt_running = 1;
        s_motor.tilt_goal = tilt_target;
        break;
    case PT_MOTOR_DIR_DOWN:
        pan_target = s_motor.pan;
        tilt_target = 0;
        s_motor.tilt_dir = 0;
        s_motor.tilt_running = 1;
        s_motor.tilt_goal = tilt_target;
        break;
    case PT_MOTOR_DIR_LEFT_DOWN:
        pan_target = 0;
        tilt_target = 0;
        s_motor.pan_dir = 0;
        s_motor.pan_running = 1;
        s_motor.pan_goal = pan_target;
        s_motor.tilt_dir = 0;
        s_motor.tilt_running = 1;
        s_motor.tilt_goal = tilt_target;
        break;
    case PT_MOTOR_DIR_LEFT:
        pan_target = 0;
        tilt_target = s_motor.tilt;
        s_motor.pan_dir = 0;
        s_motor.pan_running = 1;
        s_motor.pan_goal = pan_target;
        break;
    case PT_MOTOR_DIR_LEFT_UP:
        pan_target = 0;
        tilt_target = PT_MOTOR_MAX_TILT_STEP;
        s_motor.pan_dir = 0;
        s_motor.pan_running = 1;
        s_motor.pan_goal = pan_target;
        s_motor.tilt_dir = 1;
        s_motor.tilt_running = 1;
        s_motor.tilt_goal = tilt_target;
        break;
    default:
        return BK_ERR_PARAM;
    }

    /* Start the timed pulse: the worker stops it on the deadline,
     * independent of reaching the step goal */
    s_motor.command_generation++;
    s_motor.completion_armed = false;
    s_motor.pulse_active = true;
    s_motor.pulse_deadline_ms = rtos_get_time() + pulse_ms;

    return BK_OK;
}

pt_view_mode_t pt_view_mode_from_u8(uint8_t value)
{
    if (value > (uint8_t)PT_VIEW_MODE_MIRROR) {
        return PT_VIEW_MODE_OFF;
    }
    return (pt_view_mode_t)value;
}

void pt_motor_set_view_mode(pt_view_mode_t mode)
{
    s_view_mode = mode;
    LOGI("view mode -> %u\r\n", (unsigned int)mode);
}

pt_motor_dir_t pt_motor_view_dir(pt_motor_dir_t dir)
{
    uint32_t index = (uint32_t)dir;

    /* 180 degrees: opposite direction. The default view is already the
     * mirrored frame, so it swaps the horizontal axis; mirror mode is the
     * unmirrored frame and keeps the direction unchanged. */
    switch (s_view_mode) {
    case PT_VIEW_MODE_FLIP_180:
        return (pt_motor_dir_t)((index + 4u) % 8u);
    case PT_VIEW_MODE_OFF:
        return (pt_motor_dir_t)((8u - index) % 8u);
    default:
        return dir;
    }
}

bk_err_t pt_motor_view_move_steps(pt_motor_dir_t dir, uint32_t steps)
{
    return pt_motor_move_steps(pt_motor_view_dir(dir), steps);
}

bk_err_t pt_motor_self_check(void)
{
    if (!s_motor.inited) {
        return BK_ERR_STATE;
    }

    s_motor.pan = PT_MOTOR_MAX_PAN_STEP;
    s_motor.tilt = PT_MOTOR_MAX_TILT_STEP;
    return pt_motor_go_pos(0, 0);
}

bk_err_t pt_motor_get_pos(pt_motor_pos_t *pos)
{
    if (pos == NULL) {
        return BK_ERR_PARAM;
    }
    if (!s_motor.inited) {
        return BK_ERR_STATE;
    }

    pos->pan = s_motor.pan;
    pos->tilt = s_motor.tilt;
    pos->pan_goal = s_motor.pan_goal;
    pos->tilt_goal = s_motor.tilt_goal;
    pos->pan_running = s_motor.pan_running;
    pos->tilt_running = s_motor.tilt_running;
    return BK_OK;
}

bk_err_t pt_motor_wait_idle(uint32_t timeout_ms)
{
    uint32_t waited_ms = 0;

    if (!s_motor.inited) {
        return BK_ERR_STATE;
    }

    while (s_motor.pan_running || s_motor.tilt_running) {
        if (waited_ms >= timeout_ms) {
            return BK_ERR_TIMEOUT;
        }
        rtos_delay_milliseconds(20);
        waited_ms += 20;
    }

    return BK_OK;
}

void pt_motor_set_self_check_fast(bool enabled)
{
    s_motor.self_check_fast = enabled;
    LOGI("self-check speed -> %s\r\n",
         enabled ? "fast (4ms/step)" : "normal (2ms/step)");
}

void pt_motor_register_idle_callback(pt_motor_idle_cb_t callback,
                                     void *user_data)
{
    s_idle_callback = callback;
    s_idle_user_data = user_data;
}
