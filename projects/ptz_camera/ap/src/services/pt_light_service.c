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

#define PT_LIGHT_DAY_TO_NIGHT_LUMA 1000U
#define PT_LIGHT_NIGHT_TO_DAY_LUMA 2000U
#define PT_LIGHT_CONFIRM_COUNT     6U

typedef struct {
    bool initialized;
    volatile bool running;
    bool motion_active;
    bool ir_led_on;
    bool white_led_on;
    int8_t ircut_night;
    pt_light_mode_t applied_mode;
    uint32_t day_count;
    uint32_t night_count;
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
/* Runtime preference: retained across service restarts, reset on device reboot. */
static bool s_smart_enabled;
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
        uint32_t luminance = 0;
        pt_light_mode_t mode = pt_light_service_get_mode();
        bool motion_active;
        bool smart_enabled;

        if (rtos_lock_mutex(&s_light.lock) == BK_OK) {
            motion_active = s_light.motion_active;
            smart_enabled = s_smart_enabled;
            (void)rtos_unlock_mutex(&s_light.lock);
        } else {
            motion_active = false;
            smart_enabled = false;
        }

        if (mode == PT_LIGHT_MODE_SMART_WHITE) {
            if (!smart_enabled || !motion_active) {
                s_light.day_count = 0;
                s_light.night_count = 0;
                (void)pt_light_service_set_mode(PT_LIGHT_MODE_NIGHT_IR);
            }
        } else if (pt_light_service_get_luminance(&luminance) == BK_OK) {
            LOGI("luminance=%u mode=%s motion=%u\r\n",
                 (unsigned int)luminance,
                 pt_light_service_mode_name(mode),
                 (unsigned int)motion_active);

            if (mode == PT_LIGHT_MODE_DAY) {
                s_light.day_count = 0;
                if (luminance < PT_LIGHT_DAY_TO_NIGHT_LUMA) {
                    if (++s_light.night_count >= PT_LIGHT_CONFIRM_COUNT) {
                        s_light.night_count = 0;
                        if (pt_light_service_set_mode(
                                PT_LIGHT_MODE_NIGHT_IR) == BK_OK &&
                            smart_enabled && motion_active) {
                            (void)pt_light_service_set_mode(
                                PT_LIGHT_MODE_SMART_WHITE);
                        }
                    }
                } else {
                    s_light.night_count = 0;
                }
            } else if (mode == PT_LIGHT_MODE_NIGHT_IR) {
                s_light.night_count = 0;
                if (smart_enabled && motion_active) {
                    s_light.day_count = 0;
                    (void)pt_light_service_set_mode(
                        PT_LIGHT_MODE_SMART_WHITE);
                } else if (luminance > PT_LIGHT_NIGHT_TO_DAY_LUMA) {
                    if (++s_light.day_count >= PT_LIGHT_CONFIRM_COUNT) {
                        s_light.day_count = 0;
                        (void)pt_light_service_set_mode(PT_LIGHT_MODE_DAY);
                    }
                } else {
                    s_light.day_count = 0;
                }
            }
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

    if (s_light.initialized) {
        return BK_OK;
    }

    os_memset(&s_light, 0, sizeof(s_light));
    s_light.ircut_night = -1;
    s_light.applied_mode = PT_LIGHT_MODE_UNKNOWN;
    /* Smart white-light switch is restored from the persisted config, default off;
     * the runtime state still starts from day mode */
    s_smart_enabled = pt_settings_get_u8(PT_SLOT_SMART_LIGHT) != 0;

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
    ret = pt_light_service_set_mode(PT_LIGHT_MODE_DAY);
    if (ret != BK_OK) {
        LOGE("establish initial day mode failed: %d\r\n", ret);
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

    LOGI("automatic light service started in day mode\r\n");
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
    LOGI("automatic light service stopped\r\n");
    return BK_OK;
}

bk_err_t pt_light_service_set_mode(pt_light_mode_t mode)
{
    bk_isp_camera_ctlr_handle_t camera;
    bk_camera_sensor_handle_t sensor;
    isp_control_t *isp;
    bk_err_t ret;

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
        if (s_transition_callback != NULL) {
            s_transition_callback(true, s_transition_user_data);
        }
        ret = mode == PT_LIGHT_MODE_NIGHT_IR ?
            pt_light_apply_night(camera, sensor, isp) :
            pt_light_apply_day_like(mode, camera, sensor, isp);
        if (s_transition_callback != NULL) {
            s_transition_callback(false, s_transition_user_data);
        }
    }

    if (ret == BK_OK) {
        s_light.applied_mode = mode;
        LOGI("mode -> %s\r\n", pt_light_service_mode_name(mode));
    } else {
        LOGW("apply %s failed: %d\r\n",
             pt_light_service_mode_name(mode), ret);
    }

    (void)rtos_unlock_mutex(&s_light.lock);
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
    pt_light_mode_t mode;
    bool motion_active;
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
    mode = s_light.applied_mode;
    motion_active = s_light.motion_active;
    (void)rtos_unlock_mutex(&s_light.lock);
    (void)pt_settings_set_u8(PT_SLOT_SMART_LIGHT, enabled ? 1 : 0);

    LOGI("SMART -> %s\r\n", enabled ? "enabled" : "disabled");
    if (!enabled && mode == PT_LIGHT_MODE_SMART_WHITE) {
        return pt_light_service_set_mode(PT_LIGHT_MODE_NIGHT_IR);
    }
    if (enabled && motion_active && mode == PT_LIGHT_MODE_NIGHT_IR) {
        return pt_light_service_set_mode(PT_LIGHT_MODE_SMART_WHITE);
    }
    if (s_light.wake_sem != NULL) {
        (void)rtos_set_semaphore(&s_light.wake_sem);
    }
    return BK_OK;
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
    pt_light_mode_t mode;
    bool smart_enabled;
    bk_err_t ret;

    if (!s_light.initialized || s_light.lock == NULL) {
        return BK_ERR_STATE;
    }

    ret = rtos_lock_mutex(&s_light.lock);
    if (ret != BK_OK) {
        return ret;
    }
    s_light.motion_active = active;
    mode = s_light.applied_mode;
    smart_enabled = s_smart_enabled;
    (void)rtos_unlock_mutex(&s_light.lock);

    LOGI("motion -> %s\r\n", active ? "active" : "clear");
    if (s_light.wake_sem != NULL) {
        (void)rtos_set_semaphore(&s_light.wake_sem);
    }

    if (smart_enabled && active && mode == PT_LIGHT_MODE_NIGHT_IR) {
        return pt_light_service_set_mode(PT_LIGHT_MODE_SMART_WHITE);
    }
    if (!active && mode == PT_LIGHT_MODE_SMART_WHITE) {
        return pt_light_service_set_mode(PT_LIGHT_MODE_NIGHT_IR);
    }
    return BK_OK;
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
