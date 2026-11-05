#include "pt_light_service.h"

#include <stdbool.h>
#include <stdint.h>

#include <components/media_types.h>
#include <components/bk_camera_sensor.h>
#include <components/bk_isp_camera.h>
#include <components/log.h>
#include <driver/gpio.h>
#include <driver/isp_types.h>
#include <modules/private/veri_isp/mpi_isp.h>
#include <modules/private/veri_isp/mpi_isp_gamma_out.h>
#include <os/mem.h>
#include <os/os.h>

#include "app_camera.h"
#include "pt_settings.h"

#define TAG "pt_light"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define PT_LIGHT_IRCUT_NIGHT_GPIO GPIO_47
#define PT_LIGHT_IRCUT_DAY_GPIO   GPIO_48
#define PT_LIGHT_IR_LED_GPIO      GPIO_49
#define PT_LIGHT_WHITE_LED_GPIO   GPIO_50

#define PT_LIGHT_IRCUT_PULSE_MS   300U
#define PT_LIGHT_IR_SETTLE_MS     100U
#define PT_LIGHT_SAMPLE_MS        1000U
#define PT_LIGHT_STOP_WAIT_MS     2500U
#define PT_LIGHT_TASK_STACK       (1024U * 4U)

/* Day/night thresholds in the same domain as the ISP exposure luminance
 * (higher = brighter). Aligned with the Tuya reference implementation:
 * night < 100, indoor daylight > 1000, real daylight around 75000. */
#define PT_LIGHT_DAY_TO_NIGHT_LUMA 1200U
#define PT_LIGHT_NIGHT_TO_DAY_LUMA 6000U
/* The white fill light raises the measured luminance on its own, so the night
 * to day threshold is lifted by this much while it is on (Tuya
 * DN_COLOR_WHITE_LUMA_COMP). */
#define PT_LIGHT_WHITE_LUMA_COMP   1000U
#define PT_LIGHT_CONFIRM_COUNT     6U
/* IR-cut chatter lockout: when the IR-cut flips this many times inside the
 * window the day/night judgement is frozen for the lock duration, so a scene
 * the photometer keeps misjudging cannot drive the filter forever (Tuya
 * DN_IRC_CHATTER_*). */
#define PT_LIGHT_CHATTER_FLIPS      5U
#define PT_LIGHT_CHATTER_WINDOW_MS  60000U
#define PT_LIGHT_CHATTER_LOCKOUT_MS 180000U
/* White LED stays on this long after motion cleared (Tuya smart hold). */
#define PT_LIGHT_SMART_HOLD_MS     30000U
/* Keep motion detection gated this long after a light switch (Tuya
 * DN_SCENE_SETTLE_MS) so AE re-convergence is not reported as motion. */
#define PT_LIGHT_SETTLE_MS         3000U

typedef struct {
    bool initialized;
    volatile bool running;
    bool motion_active;
    bool is_dark;
    bool ir_led_on;
    bool white_led_on;
    int8_t ircut_night;
    pt_light_mode_t applied_mode;
    uint32_t day_count;
    uint32_t night_count;
    uint32_t white_hold_until_ms;
    bool transition_active;
    uint32_t transition_end_ms;
    /* IR-cut chatter guard, see PT_LIGHT_CHATTER_* */
    uint32_t ircut_flip_ms[PT_LIGHT_CHATTER_FLIPS];
    uint32_t ircut_flip_total;
    bool chatter_lockout;
    uint32_t chatter_lockout_start_ms;
    beken_mutex_t lock;
    beken_thread_t thread;
    beken_semaphore_t wake_sem;
    beken_semaphore_t exit_sem;

    void *isp_handle;
    bk_isp_camera_ctlr_handle_t camera_handle;
    bool day_gamma_valid;
    ISP_GAMMA_OUT_ATTR_S day_gamma;
} pt_light_service_ctx_t;

static pt_light_service_ctx_t s_light;
/* Runtime preferences: retained across service restarts, reset on device reboot. */
static bool s_smart_enabled;
static pt_night_vision_t s_night_vision = PT_NIGHT_VISION_AUTO;
static pt_light_transition_cb_t s_transition_callback;
static void *s_transition_user_data;

static const uint16_t s_night_gamma_y[ISP_GAMMA_OUT_NODE_NUM] = {
    31, 57, 79, 101, 122, 142, 161, 181, 199, 218,
    236, 253, 271, 288, 305, 322, 339, 355, 372, 388,
    404, 420, 436, 452, 467, 483, 498, 514, 529, 544,
    559, 574, 589, 604, 619, 633, 648, 663, 677, 692,
    706, 720, 735, 749, 763, 777, 791, 805, 819, 833,
    847, 861, 875, 888, 902, 916, 929, 943, 956, 970,
    983, 997, 1010, 1023,
};

void pt_light_service_set_transition_callback(
    pt_light_transition_cb_t callback,
    void *user_data)
{
    s_transition_callback = callback;
    s_transition_user_data = user_data;
}

const char *pt_light_service_mode_name(pt_light_mode_t mode)
{
    switch (mode) {
    case PT_LIGHT_MODE_DAY:
        return "day";
    case PT_LIGHT_MODE_NIGHT_IR:
        return "night-ir";
    case PT_LIGHT_MODE_SMART_WHITE:
        return "smart-white";
    default:
        return "unknown";
    }
}

/* Wrap-safe millisecond deadline check. */
static bool pt_light_time_reached(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

/* White LED hold: on while motion is active, then PT_LIGHT_SMART_HOLD_MS after
 * motion cleared. */
static bool pt_light_white_hold_active_locked(uint32_t now)
{
    if (s_light.motion_active) {
        return true;
    }
    return s_light.white_hold_until_ms != 0 &&
           !pt_light_time_reached(now, s_light.white_hold_until_ms);
}

/* Single decision point (Tuya style). Caller must hold s_light.lock.
 * Priority: night-vision forced modes first, then automatic day/night with
 * white-light hold. Manual white (lightControl on) would rank above all once
 * that capability is enabled. */
static pt_light_mode_t pt_light_decide_locked(uint32_t now)
{
    if (s_night_vision == PT_NIGHT_VISION_ON) {
        return PT_LIGHT_MODE_NIGHT_IR;
    }
    if (s_night_vision == PT_NIGHT_VISION_OFF) {
        /* Tuya dual-light COLOR scene: color path with white fill at night.
         * The fill is a precondition for usable color imaging, so it is not
         * gated by the smart-light switch here. */
        return s_light.is_dark ? PT_LIGHT_MODE_SMART_WHITE : PT_LIGHT_MODE_DAY;
    }
    if (!s_light.is_dark) {
        return PT_LIGHT_MODE_DAY;
    }
    if (s_smart_enabled && pt_light_white_hold_active_locked(now)) {
        return PT_LIGHT_MODE_SMART_WHITE;
    }
    return PT_LIGHT_MODE_NIGHT_IR;
}

/* White LED driver, defined with the other GPIO helpers below. */
static bk_err_t pt_light_set_white_led(bool on);

/* Evaluate the decision and apply it only when it differs from the current
 * runtime mode. */
static bk_err_t pt_light_service_apply_decision(void)
{
    pt_light_mode_t target;
    pt_light_mode_t current;

    if (!s_light.initialized || s_light.lock == NULL) {
        return BK_ERR_STATE;
    }
    if (rtos_lock_mutex(&s_light.lock) != BK_OK) {
        return BK_FAIL;
    }
    target = pt_light_decide_locked(rtos_get_time());
    current = s_light.applied_mode;
    /* Chatter lock, same split as the Tuya reference: only the IR-cut is
     * frozen, the white LED keeps following the decision. Freezing the whole
     * mode switch would take the fill light away for the entire lock. */
    if (s_light.chatter_lockout) {
        bool want_white = target == PT_LIGHT_MODE_SMART_WHITE;

        if (want_white != s_light.white_led_on &&
            pt_light_set_white_led(want_white) != BK_OK) {
            LOGW("apply white %u failed\r\n", (unsigned int)want_white);
        }
        if ((target == PT_LIGHT_MODE_NIGHT_IR) !=
            (current == PT_LIGHT_MODE_NIGHT_IR)) {
            target = current;
        }
    } else if (current == PT_LIGHT_MODE_NIGHT_IR && s_light.white_led_on) {
        /* The night path never owns the fill light. This is the only place the
         * lock can leave it on (the lock may light it while frozen). */
        (void)pt_light_set_white_led(false);
    }
    (void)rtos_unlock_mutex(&s_light.lock);

    if (target == current) {
        return BK_OK;
    }
    return pt_light_service_set_mode(target);
}

/* Drop the chatter history and release the lock. Called on an explicit user
 * change so the new preference takes effect immediately. Caller must hold
 * s_light.lock. */
static void pt_light_chatter_reset_locked(void)
{
    s_light.chatter_lockout = false;
    s_light.chatter_lockout_start_ms = 0;
    s_light.ircut_flip_total = 0;
    os_memset(s_light.ircut_flip_ms, 0, sizeof(s_light.ircut_flip_ms));
}

/* Record one real IR-cut flip and freeze the day/night judgement when the flips
 * come too fast. Caller must hold s_light.lock (every IR-cut write happens
 * inside the apply path). */
static void pt_light_note_ircut_flip_locked(void)
{
    uint32_t now = rtos_get_time();
    uint32_t slot = s_light.ircut_flip_total % PT_LIGHT_CHATTER_FLIPS;
    uint32_t oldest;

    s_light.ircut_flip_ms[slot] = now;
    s_light.ircut_flip_total++;

    if (s_light.ircut_flip_total < PT_LIGHT_CHATTER_FLIPS) {
        return;
    }

    /* After the increment the next slot holds the oldest flip of the window */
    oldest = s_light.ircut_flip_ms[
        s_light.ircut_flip_total % PT_LIGHT_CHATTER_FLIPS];
    if ((uint32_t)(now - oldest) < PT_LIGHT_CHATTER_WINDOW_MS) {
        s_light.chatter_lockout = true;
        s_light.chatter_lockout_start_ms = now;
        LOGW("ircut chattered: %u flips in %u ms, freeze judgement %u ms\r\n",
             (unsigned int)PT_LIGHT_CHATTER_FLIPS,
             (unsigned int)(now - oldest),
             (unsigned int)PT_LIGHT_CHATTER_LOCKOUT_MS);
    }
}

static bk_err_t pt_light_gpio_write(gpio_id_t gpio, bool high)
{
    return high ? bk_gpio_set_output_high(gpio)
                : bk_gpio_set_output_low(gpio);
}

static bk_err_t pt_light_set_ir_led(bool on)
{
    bk_err_t ret = pt_light_gpio_write(PT_LIGHT_IR_LED_GPIO, on);

    if (ret == BK_OK) {
        s_light.ir_led_on = on;
    }
    return ret;
}

static bk_err_t pt_light_set_white_led(bool on)
{
    bk_err_t ret = pt_light_gpio_write(PT_LIGHT_WHITE_LED_GPIO, on);

    if (ret == BK_OK) {
        s_light.white_led_on = on;
    }
    return ret;
}

static bk_err_t pt_light_ircut_set(bool night)
{
    gpio_id_t target = night ? PT_LIGHT_IRCUT_NIGHT_GPIO
                             : PT_LIGHT_IRCUT_DAY_GPIO;
    bool first_apply = s_light.ircut_night < 0;
    bk_err_t ret;

    if (s_light.ircut_night == (int8_t)night) {
        return BK_OK;
    }

    ret = bk_gpio_set_output_low(PT_LIGHT_IRCUT_NIGHT_GPIO);
    if (ret != BK_OK) {
        return ret;
    }
    ret = bk_gpio_set_output_low(PT_LIGHT_IRCUT_DAY_GPIO);
    if (ret != BK_OK) {
        return ret;
    }
    ret = bk_gpio_set_output_high(target);
    if (ret != BK_OK) {
        return ret;
    }

    rtos_delay_milliseconds(PT_LIGHT_IRCUT_PULSE_MS);
    ret = bk_gpio_set_output_low(target);
    if (ret == BK_OK) {
        s_light.ircut_night = (int8_t)night;
        /* The initial placement is not chatter (same rule as the Tuya
         * reference, which skips recording while applied_ircut == -1) */
        if (!first_apply) {
            pt_light_note_ircut_flip_locked();
        }
    }
    return ret;
}

static bk_err_t pt_light_get_isp_handles(
    bk_isp_camera_ctlr_handle_t *camera,
    bk_camera_sensor_handle_t *sensor,
    isp_control_t **isp)
{
    bk_isp_camera_ctlr_handle_t current_camera =
        app_isp_camera_ctlr_handle_get();
    bk_camera_sensor_handle_t current_sensor =
        app_isp_camera_sensor_handle_get();
    isp_control_t *current_isp = (isp_control_t *)app_isp_handle_get();

    if (current_camera == NULL || current_sensor == NULL ||
        current_isp == NULL) {
        return BK_ERR_STATE;
    }

    if (s_light.camera_handle != current_camera ||
        s_light.isp_handle != current_isp) {
        s_light.camera_handle = current_camera;
        s_light.isp_handle = current_isp;
        s_light.day_gamma_valid = false;
        s_light.applied_mode = PT_LIGHT_MODE_UNKNOWN;
        LOGI("ISP instance changed, invalidate cached image state\r\n");
    }

    *camera = current_camera;
    *sensor = current_sensor;
    *isp = current_isp;
    return BK_OK;
}

static bk_err_t pt_light_set_cproc(
    bk_isp_camera_ctlr_handle_t camera,
    bk_camera_sensor_handle_t sensor,
    bool night)
{
    bk_isp_cproc_attr_t cproc = {0};
    avdk_err_t ret;

    if (night) {
        ret = bk_isp_camera_ctlr_ioctl(camera, BK_CAM_IOCTL_GET_CPROC,
                                       &cproc);
        if (ret != AVDK_ERR_OK) {
            return BK_FAIL;
        }
        cproc.enable = 1;
        cproc.op_type = 1;
        cproc.manual.saturation = 0;
    } else {
        ret = bk_camera_sensor_ioctl(
            sensor, BK_CAMERA_SENSOR_IOCTL_GET_DEFAULT_CPROC, &cproc);
        if (ret != AVDK_ERR_OK) {
            return BK_FAIL;
        }
    }

    ret = bk_isp_camera_ctlr_ioctl(camera, BK_CAM_IOCTL_SET_CPROC, &cproc);
    return ret == AVDK_ERR_OK ? BK_OK : BK_FAIL;
}

static bk_err_t pt_light_set_gamma(isp_control_t *isp, bool night)
{
    ISP_GAMMA_OUT_ATTR_S gamma = {0};
    int ret;

    if (night) {
        if (!s_light.day_gamma_valid) {
            ret = VSI_MPI_ISP_GetGammaOutAttr(isp->port,
                                              &s_light.day_gamma);
            if (ret != 0) {
                LOGE("backup day gamma failed: %d\r\n", ret);
                return BK_FAIL;
            }
            s_light.day_gamma_valid = true;
        }

        os_memcpy(&gamma, &s_light.day_gamma, sizeof(gamma));
        os_memcpy(gamma.curve.redY, s_night_gamma_y,
                  sizeof(s_night_gamma_y));
        os_memcpy(gamma.curve.greenY, s_night_gamma_y,
                  sizeof(s_night_gamma_y));
        os_memcpy(gamma.curve.blueY, s_night_gamma_y,
                  sizeof(s_night_gamma_y));
        ret = VSI_MPI_ISP_SetGammaOutAttr(isp->port, &gamma);
    } else if (s_light.day_gamma_valid) {
        ret = VSI_MPI_ISP_SetGammaOutAttr(isp->port, &s_light.day_gamma);
    } else {
        ret = VSI_MPI_ISP_GetGammaOutAttr(isp->port, &s_light.day_gamma);
        if (ret == 0) {
            s_light.day_gamma_valid = true;
        }
    }

    if (ret != 0) {
        LOGE("%s gamma failed: %d\r\n", night ? "set night" : "restore day",
             ret);
        return BK_FAIL;
    }
    return BK_OK;
}

static bk_err_t pt_light_set_isp_mode(
    bk_isp_camera_ctlr_handle_t camera,
    bk_camera_sensor_handle_t sensor,
    isp_control_t *isp,
    bool night)
{
    bk_err_t ret = pt_light_set_cproc(camera, sensor, night);

    if (ret != BK_OK) {
        LOGE("set %s CPROC failed: %d\r\n", night ? "night" : "day", ret);
        return ret;
    }
    ret = pt_light_set_gamma(isp, night);
    if (ret != BK_OK && night) {
        (void)pt_light_set_cproc(camera, sensor, false);
        if (s_light.day_gamma_valid) {
            (void)pt_light_set_gamma(isp, false);
        }
    }
    return ret;
}

static bk_err_t pt_light_apply_day_like(
    pt_light_mode_t mode,
    bk_isp_camera_ctlr_handle_t camera,
    bk_camera_sensor_handle_t sensor,
    isp_control_t *isp)
{
    bk_err_t ret;

    ret = pt_light_set_ir_led(false);
    if (ret != BK_OK) {
        return ret;
    }
    ret = pt_light_set_white_led(false);
    if (ret != BK_OK) {
        return ret;
    }
    ret = pt_light_ircut_set(false);
    if (ret != BK_OK) {
        return ret;
    }
    ret = pt_light_set_isp_mode(camera, sensor, isp, false);
    if (ret != BK_OK) {
        return ret;
    }
    if (mode == PT_LIGHT_MODE_SMART_WHITE) {
        ret = pt_light_set_white_led(true);
    }
    return ret;
}

static bk_err_t pt_light_apply_night(
    bk_isp_camera_ctlr_handle_t camera,
    bk_camera_sensor_handle_t sensor,
    isp_control_t *isp)
{
    bk_err_t ret;

    ret = pt_light_set_white_led(false);
    if (ret != BK_OK) {
        return ret;
    }
    ret = pt_light_set_isp_mode(camera, sensor, isp, true);
    if (ret != BK_OK) {
        return ret;
    }

    rtos_delay_milliseconds(PT_LIGHT_IR_SETTLE_MS);
    ret = pt_light_set_ir_led(true);
    if (ret != BK_OK) {
        (void)pt_light_set_isp_mode(camera, sensor, isp, false);
        return ret;
    }
    ret = pt_light_ircut_set(true);
    if (ret != BK_OK) {
        (void)pt_light_set_ir_led(false);
        (void)pt_light_set_isp_mode(camera, sensor, isp, false);
    }
    return ret;
}

static void pt_light_service_task(beken_thread_arg_t arg)
{
    (void)arg;

    while (s_light.running) {
        uint32_t now = rtos_get_time();
        uint32_t luminance = 0;
        pt_light_mode_t mode = pt_light_service_get_mode();
        /* Forced color keeps sampling, otherwise the white fill could never
         * follow the ambient light. Forced IR does not need it. Automatic mode
         * never samples while the white LED is on: its own light would be
         * measured as daylight. */
        bool sampling = (s_night_vision == PT_NIGHT_VISION_OFF) ||
                        (s_night_vision == PT_NIGHT_VISION_AUTO &&
                         (mode == PT_LIGHT_MODE_DAY ||
                          mode == PT_LIGHT_MODE_NIGHT_IR));
        bool end_transition = false;

        /* Release the chatter lock once it has been held long enough. While it
         * is held the photometer is not trusted at all: a close-up IR reflector
         * reads brighter than real daylight, so the sample cannot be told apart
         * from a genuine dawn. */
        if (s_light.chatter_lockout &&
            rtos_lock_mutex(&s_light.lock) == BK_OK) {
            bool released = false;

            if (s_light.chatter_lockout &&
                (uint32_t)(now - s_light.chatter_lockout_start_ms) >=
                    PT_LIGHT_CHATTER_LOCKOUT_MS) {
                pt_light_chatter_reset_locked();
                released = true;
            }
            (void)rtos_unlock_mutex(&s_light.lock);

            if (released) {
                LOGI("ircut chatter lockout released\r\n");
            }
        }

        if (sampling && !s_light.chatter_lockout &&
            pt_light_service_get_luminance(&luminance) == BK_OK) {
            LOGI("luminance=%u mode=%s dark=%u\r\n",
                 (unsigned int)luminance,
                 pt_light_service_mode_name(mode),
                 (unsigned int)s_light.is_dark);

            if (mode == PT_LIGHT_MODE_DAY) {
                s_light.day_count = 0;
                if (luminance < PT_LIGHT_DAY_TO_NIGHT_LUMA) {
                    if (++s_light.night_count >= PT_LIGHT_CONFIRM_COUNT) {
                        s_light.night_count = 0;
                        s_light.is_dark = true;
                    }
                } else {
                    s_light.night_count = 0;
                }
            } else {
                uint32_t night_to_day = PT_LIGHT_NIGHT_TO_DAY_LUMA;

                s_light.night_count = 0;
                /* The fill light lifts the measured luminance by itself, so the
                 * threshold has to move with it. */
                if (s_night_vision == PT_NIGHT_VISION_OFF &&
                    s_light.white_led_on) {
                    night_to_day += PT_LIGHT_WHITE_LUMA_COMP;
                }
                if (luminance > night_to_day) {
                    if (++s_light.day_count >= PT_LIGHT_CONFIRM_COUNT) {
                        s_light.day_count = 0;
                        s_light.is_dark = false;
                    }
                } else {
                    s_light.day_count = 0;
                }
            }
        }

        /* Single decision point: also releases the white-light hold and
         * applies forced night vision without waiting for a sample. */
        (void)pt_light_service_apply_decision();

        if (rtos_lock_mutex(&s_light.lock) == BK_OK) {
            /* AE needs a moment to settle after a light switch, keep the
             * motion detector gated until then. */
            end_transition = s_light.transition_active &&
                pt_light_time_reached(now, s_light.transition_end_ms);
            if (end_transition) {
                s_light.transition_active = false;
            }
            (void)rtos_unlock_mutex(&s_light.lock);
        }
        if (end_transition && s_transition_callback != NULL) {
            s_transition_callback(false, s_transition_user_data);
        }

        if (s_light.wake_sem != NULL) {
            (void)rtos_get_semaphore(&s_light.wake_sem,
                                     PT_LIGHT_SAMPLE_MS);
        } else {
            rtos_delay_milliseconds(PT_LIGHT_SAMPLE_MS);
        }
    }

    s_light.thread = NULL;
    if (s_light.exit_sem != NULL) {
        (void)rtos_set_semaphore(&s_light.exit_sem);
    }
    rtos_delete_thread(NULL);
}

bk_err_t pt_light_service_init(void)
{
    static const gpio_id_t pins[] = {
        PT_LIGHT_IRCUT_NIGHT_GPIO,
        PT_LIGHT_IRCUT_DAY_GPIO,
        PT_LIGHT_IR_LED_GPIO,
        PT_LIGHT_WHITE_LED_GPIO,
    };
    bk_err_t ret;
    uint8_t night_vision;

    if (s_light.initialized) {
        return BK_OK;
    }

    os_memset(&s_light, 0, sizeof(s_light));
    s_light.ircut_night = -1;
    s_light.applied_mode = PT_LIGHT_MODE_UNKNOWN;

    /* Runtime preferences are restored from the persisted config. An unknown
     * night vision value (for example flash written by an older firmware) falls
     * back to automatic. */
    s_smart_enabled = pt_settings_get_u8(PT_SLOT_SMART_LIGHT) != 0;
    night_vision = pt_settings_get_u8(PT_SLOT_NIGHT_VISION);
    s_night_vision = night_vision <= PT_NIGHT_VISION_OFF ?
        (pt_night_vision_t)night_vision : PT_NIGHT_VISION_AUTO;
    s_light.is_dark = s_night_vision == PT_NIGHT_VISION_ON;

    ret = rtos_init_mutex(&s_light.lock);
    if (ret != BK_OK) {
        return ret;
    }
    ret = rtos_init_semaphore(&s_light.wake_sem, 1);
    if (ret != BK_OK) {
        goto fail;
    }
    ret = rtos_init_semaphore(&s_light.exit_sem, 1);
    if (ret != BK_OK) {
        goto fail;
    }

    for (uint32_t i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
        ret = bk_gpio_enable_output(pins[i]);
        if (ret != BK_OK) {
            goto fail;
        }
        ret = bk_gpio_set_output_low(pins[i]);
        if (ret != BK_OK) {
            goto fail;
        }
    }

    s_light.initialized = true;
    /* Forced IR starts directly in the night path, everything else starts in
     * the day path and converges through luminance sampling. */
    ret = pt_light_service_set_mode(
        s_night_vision == PT_NIGHT_VISION_ON ? PT_LIGHT_MODE_NIGHT_IR :
                                               PT_LIGHT_MODE_DAY);
    if (ret != BK_OK) {
        LOGE("establish initial light mode failed: %d\r\n", ret);
        goto fail;
    }

    s_light.running = true;
    ret = rtos_create_thread(&s_light.thread,
                             BEKEN_DEFAULT_WORKER_PRIORITY,
                             "pt_light",
                             (beken_thread_function_t)pt_light_service_task,
                             PT_LIGHT_TASK_STACK,
                             NULL);
    if (ret != BK_OK) {
        s_light.running = false;
        s_light.thread = NULL;
        goto fail;
    }

    LOGI("light service started, night vision=%u\r\n",
         (unsigned int)s_night_vision);
    return BK_OK;

fail:
    s_light.running = false;
    for (uint32_t i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
        (void)bk_gpio_set_output_low(pins[i]);
    }
    if (s_light.exit_sem != NULL) {
        (void)rtos_deinit_semaphore(&s_light.exit_sem);
    }
    if (s_light.wake_sem != NULL) {
        (void)rtos_deinit_semaphore(&s_light.wake_sem);
    }
    if (s_light.lock != NULL) {
        (void)rtos_deinit_mutex(&s_light.lock);
    }
    os_memset(&s_light, 0, sizeof(s_light));
    return ret;
}

bk_err_t pt_light_service_deinit(void)
{
    bool end_transition = false;

    if (!s_light.initialized) {
        return BK_OK;
    }

    s_light.running = false;
    if (s_light.wake_sem != NULL) {
        (void)rtos_set_semaphore(&s_light.wake_sem);
    }
    if (s_light.thread != NULL && s_light.exit_sem != NULL) {
        if (rtos_get_semaphore(&s_light.exit_sem,
                               PT_LIGHT_STOP_WAIT_MS) != BK_OK) {
            LOGW("light task stop timeout\r\n");
        }
    }

    (void)rtos_lock_mutex(&s_light.lock);
    (void)bk_gpio_set_output_low(PT_LIGHT_IRCUT_NIGHT_GPIO);
    (void)bk_gpio_set_output_low(PT_LIGHT_IRCUT_DAY_GPIO);
    (void)bk_gpio_set_output_low(PT_LIGHT_IR_LED_GPIO);
    (void)bk_gpio_set_output_low(PT_LIGHT_WHITE_LED_GPIO);
    /* The task is gone, so a pending settle window would never be closed */
    end_transition = s_light.transition_active;
    s_light.transition_active = false;
    s_light.initialized = false;
    (void)rtos_unlock_mutex(&s_light.lock);
    if (s_light.exit_sem != NULL) {
        (void)rtos_deinit_semaphore(&s_light.exit_sem);
    }
    if (s_light.wake_sem != NULL) {
        (void)rtos_deinit_semaphore(&s_light.wake_sem);
    }
    (void)rtos_deinit_mutex(&s_light.lock);
    os_memset(&s_light, 0, sizeof(s_light));
    if (end_transition && s_transition_callback != NULL) {
        s_transition_callback(false, s_transition_user_data);
    }
    LOGI("light service stopped\r\n");
    return BK_OK;
}

bk_err_t pt_light_service_set_mode(pt_light_mode_t mode)
{
    bk_isp_camera_ctlr_handle_t camera;
    bk_camera_sensor_handle_t sensor;
    isp_control_t *isp;
    bk_err_t ret;
    bool begin_transition = false;

    if (mode >= PT_LIGHT_MODE_MAX) {
        return BK_ERR_PARAM;
    }
    if (!s_light.initialized || s_light.lock == NULL) {
        return BK_ERR_STATE;
    }

    ret = rtos_lock_mutex(&s_light.lock);
    if (ret != BK_OK) {
        return ret;
    }

    ret = pt_light_get_isp_handles(&camera, &sensor, &isp);
    if (ret == BK_OK) {
        if (s_light.applied_mode == mode) {
            (void)rtos_unlock_mutex(&s_light.lock);
            return BK_OK;
        }
        s_light.day_count = 0;
        s_light.night_count = 0;
        ret = mode == PT_LIGHT_MODE_NIGHT_IR ?
            pt_light_apply_night(camera, sensor, isp) :
            pt_light_apply_day_like(mode, camera, sensor, isp);
        if (ret == BK_OK) {
            s_light.applied_mode = mode;
            /* Scene change makes AE re-converge, which the frame differencer
             * reports as motion. Gate it and close the window later. Without a
             * listener there is nothing to gate, so no window is opened. */
            if (s_transition_callback != NULL) {
                s_light.transition_end_ms =
                    rtos_get_time() + PT_LIGHT_SETTLE_MS;
                if (!s_light.transition_active) {
                    s_light.transition_active = true;
                    begin_transition = true;
                }
            }
        }
    }

    (void)rtos_unlock_mutex(&s_light.lock);

    /* Notify outside the lock, the callback only queues a command */
    if (ret == BK_OK) {
        LOGI("mode -> %s\r\n", pt_light_service_mode_name(mode));
        if (begin_transition && s_transition_callback != NULL) {
            s_transition_callback(true, s_transition_user_data);
        }
    } else {
        LOGW("apply %s failed: %d\r\n",
             pt_light_service_mode_name(mode), ret);
    }
    return ret;
}

pt_light_mode_t pt_light_service_get_mode(void)
{
    pt_light_mode_t mode;

    if (!s_light.initialized || s_light.lock == NULL) {
        return PT_LIGHT_MODE_UNKNOWN;
    }
    if (rtos_lock_mutex(&s_light.lock) != BK_OK) {
        return PT_LIGHT_MODE_UNKNOWN;
    }
    mode = s_light.applied_mode;
    (void)rtos_unlock_mutex(&s_light.lock);
    return mode;
}

bk_err_t pt_light_service_set_smart_enabled(bool enabled)
{
    bk_err_t ret;

    if (!s_light.initialized || s_light.lock == NULL) {
        return BK_ERR_STATE;
    }

    ret = rtos_lock_mutex(&s_light.lock);
    if (ret != BK_OK) {
        return ret;
    }
    if (s_smart_enabled == enabled) {
        (void)rtos_unlock_mutex(&s_light.lock);
        return BK_OK;
    }
    s_smart_enabled = enabled;
    if (!enabled) {
        /* Disabling drops any pending hold, the white LED goes off now */
        s_light.white_hold_until_ms = 0;
    }
    /* An explicit preference change must take effect right away */
    pt_light_chatter_reset_locked();
    (void)rtos_unlock_mutex(&s_light.lock);
    (void)pt_settings_set_u8(PT_SLOT_SMART_LIGHT, enabled ? 1 : 0);

    LOGI("SMART -> %s\r\n", enabled ? "enabled" : "disabled");
    if (s_light.wake_sem != NULL) {
        (void)rtos_set_semaphore(&s_light.wake_sem);
    }
    return pt_light_service_apply_decision();
}

bk_err_t pt_light_service_get_smart_enabled(bool *enabled)
{
    if (enabled == NULL) {
        return BK_ERR_PARAM;
    }
    if (!s_light.initialized || s_light.lock == NULL) {
        return BK_ERR_STATE;
    }
    if (rtos_lock_mutex(&s_light.lock) != BK_OK) {
        return BK_FAIL;
    }
    *enabled = s_smart_enabled;
    (void)rtos_unlock_mutex(&s_light.lock);
    return BK_OK;
}

bk_err_t pt_light_service_set_night_vision(pt_night_vision_t mode)
{
    bk_err_t ret;

    if (mode != PT_NIGHT_VISION_AUTO &&
        mode != PT_NIGHT_VISION_ON &&
        mode != PT_NIGHT_VISION_OFF) {
        return BK_ERR_PARAM;
    }
    if (!s_light.initialized || s_light.lock == NULL) {
        return BK_ERR_STATE;
    }

    ret = rtos_lock_mutex(&s_light.lock);
    if (ret != BK_OK) {
        return ret;
    }
    if (s_night_vision == mode) {
        (void)rtos_unlock_mutex(&s_light.lock);
        return BK_OK;
    }
    s_night_vision = mode;
    /* Keep the darkness latch consistent with what is on screen right now, so
     * leaving a forced mode does not flip the picture on the next decision.
     * Automatic mode then re-converges through luminance sampling. */
    s_light.is_dark = s_light.applied_mode == PT_LIGHT_MODE_NIGHT_IR ||
                      s_light.applied_mode == PT_LIGHT_MODE_SMART_WHITE;
    s_light.day_count = 0;
    s_light.night_count = 0;
    /* An explicit preference change must take effect right away */
    pt_light_chatter_reset_locked();
    if (mode != PT_NIGHT_VISION_AUTO) {
        /* A forced mode starts clean, no white hold carried over (same as the
         * Tuya dual-light night vision setter) */
        s_light.white_hold_until_ms = 0;
    }
    (void)rtos_unlock_mutex(&s_light.lock);

    (void)pt_settings_set_u8(PT_SLOT_NIGHT_VISION, (uint8_t)mode);

    LOGI("night vision -> %s\r\n",
         mode == PT_NIGHT_VISION_AUTO ? "auto" :
         mode == PT_NIGHT_VISION_ON ? "on" : "off");
    if (s_light.wake_sem != NULL) {
        (void)rtos_set_semaphore(&s_light.wake_sem);
    }
    return pt_light_service_apply_decision();
}

bk_err_t pt_light_service_get_night_vision(pt_night_vision_t *mode)
{
    if (mode == NULL) {
        return BK_ERR_PARAM;
    }
    if (!s_light.initialized || s_light.lock == NULL) {
        return BK_ERR_STATE;
    }
    if (rtos_lock_mutex(&s_light.lock) != BK_OK) {
        return BK_FAIL;
    }
    *mode = s_night_vision;
    (void)rtos_unlock_mutex(&s_light.lock);
    return BK_OK;
}

bk_err_t pt_light_service_get_status(pt_light_status_t *status)
{
    if (status == NULL) {
        return BK_ERR_PARAM;
    }

    os_memset(status, 0, sizeof(*status));
    if (!s_light.initialized || s_light.lock == NULL) {
        status->applied_mode = PT_LIGHT_MODE_UNKNOWN;
        status->ircut_night = -1;
        return BK_ERR_STATE;
    }
    if (rtos_lock_mutex(&s_light.lock) != BK_OK) {
        return BK_FAIL;
    }

    status->initialized = s_light.initialized;
    status->isp_ready = app_isp_camera_ctlr_handle_get() != NULL &&
                        app_isp_camera_sensor_handle_get() != NULL &&
                        app_isp_handle_get() != NULL;
    status->smart_enabled = s_smart_enabled;
    status->is_dark = s_light.is_dark;
    status->night_vision = s_night_vision;
    status->ir_led_on = s_light.ir_led_on;
    status->white_led_on = s_light.white_led_on;
    status->ircut_night = s_light.ircut_night;
    status->applied_mode = s_light.applied_mode;

    (void)rtos_unlock_mutex(&s_light.lock);
    return BK_OK;
}

bk_err_t pt_light_service_get_luminance(uint32_t *luminance)
{
    bk_isp_camera_ctlr_handle_t camera;
    avdk_err_t ret;

    if (luminance == NULL) {
        return BK_ERR_PARAM;
    }
    camera = app_isp_camera_ctlr_handle_get();
    if (camera == NULL) {
        return BK_ERR_STATE;
    }

    *luminance = 0;
    ret = bk_isp_camera_ctlr_ioctl(
        camera, BK_CAM_IOCTL_GET_EXPOSURE_LUMINANCE, luminance);
    return ret == AVDK_ERR_OK ? BK_OK : BK_FAIL;
}

static bk_err_t pt_light_service_set_motion(bool active)
{
    uint32_t now = rtos_get_time();
    bk_err_t ret;

    if (!s_light.initialized || s_light.lock == NULL) {
        return BK_ERR_STATE;
    }

    ret = rtos_lock_mutex(&s_light.lock);
    if (ret != BK_OK) {
        return ret;
    }
    s_light.motion_active = active;
    if (active) {
        /* Continuous motion keeps the white LED on without a deadline; the
         * monitor only reports the edge, not every frame */
        s_light.white_hold_until_ms = 0;
    } else {
        /* Tuya DN_SMART_HOLD_MS: stay lit a while after motion cleared */
        s_light.white_hold_until_ms = now + PT_LIGHT_SMART_HOLD_MS;
    }
    (void)rtos_unlock_mutex(&s_light.lock);

    LOGI("motion -> %s\r\n", active ? "active" : "clear");
    if (s_light.wake_sem != NULL) {
        (void)rtos_set_semaphore(&s_light.wake_sem);
    }
    return pt_light_service_apply_decision();
}

bk_err_t pt_light_service_handle(const pt_command_t *cmd)
{
    if (cmd == NULL || cmd->target != PT_SERVICE_LIGHT) {
        return BK_ERR_PARAM;
    }

    switch (cmd->id) {
    case PT_CMD_LIGHT_START:
        return pt_light_service_init();
    case PT_CMD_LIGHT_STOP:
        return pt_light_service_deinit();
    case PT_CMD_LIGHT_SET_MOTION:
        return pt_light_service_set_motion(cmd->value != 0U);
    default:
        return BK_ERR_PARAM;
    }
}
