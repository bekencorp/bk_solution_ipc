#include "pt_hardware_service.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <common/avdk_pixel_types.h>
#include <components/bk_isp_camera.h>
#include <components/log.h>
#include <components/system.h>
#include <driver/gpio.h>
#include <driver/isp_types.h>
#include <modules/private/veri_isp/mpi_isp.h>
#include <modules/veri_isp/mpi_isp_ae.h>
#include <os/mem.h>
#include <os/os.h>

#include "app_camera.h"
#include "device_cloud.h"
#include "prompt_tone.h"
#if defined(CONFIG_INTEGRATION_DOORBELL)
#include "audio_frame_pump.h"
#include "doorbell_comm.h"
#endif
#if defined(CONFIG_BK_WIFI_BACKUP) && (CONFIG_BK_WIFI_BACKUP)
#include "bk_wifi_backup.h"
#endif
#include "pt_motor.h"
#include "pt_ptz_session.h"
#include "pt_settings.h"
#include "pt_state_machine.h"

#define TAG "pt_hw"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define PT_HARDWARE_MOTOR_SELF_CHECK_TIMEOUT_MS (30000)
#define PT_HARDWARE_PROMPT_TONE_TIMEOUT_MS       (5000)
#define PT_HARDWARE_WORKING_SP_WIDTH            (320u)
#define PT_HARDWARE_WORKING_SP_HEIGHT           (180u)
#define PT_HARDWARE_QR_SP_WIDTH                 (640u)
#define PT_HARDWARE_QR_SP_HEIGHT                (360u)
#define PT_HARDWARE_RESET_KEY_GPIO              GPIO_29
#define PT_HARDWARE_RESET_KEY_DEBOUNCE_MS       (30u)
#define PT_HARDWARE_RESET_KEY_POLL_MS           (30u)
#define PT_HARDWARE_RESET_KEY_LONG_PRESS_MS     (5000u)
#define PT_HARDWARE_RESET_KEY_TASK_STACK        (2048u)
#define PT_HARDWARE_RESET_KEY_STOP_WAIT_MS      (1000u)

/* Sensor mounting baseline; a user flip inverts both axes (180 degrees). */
#define PT_HARDWARE_BASE_HMIRROR                1
#define PT_HARDWARE_BASE_VFLIP                  0

typedef struct {
    bool initialized;
    bool camera_on;
    bool motor_ready;
    volatile bool reset_key_running;
    bool reset_key_irq_registered;
    beken_thread_t reset_key_thread;
    beken_semaphore_t reset_key_sem;
    beken_semaphore_t reset_key_exit_sem;
    pt_camera_profile_t camera_profile;
} pt_hardware_service_ctx_t;

static pt_hardware_service_ctx_t s_hardware_service;

static void pt_hardware_service_reset_key_isr(gpio_id_t gpio_id)
{
    (void)gpio_id;

    if (s_hardware_service.reset_key_running &&
        s_hardware_service.reset_key_sem != NULL) {
        (void)rtos_set_semaphore(&s_hardware_service.reset_key_sem);
    }
}

static void pt_hardware_service_reset_key_task(void *arg)
{
    (void)arg;

    while (s_hardware_service.reset_key_running) {
        uint32_t press_start;

        if (rtos_get_semaphore(&s_hardware_service.reset_key_sem,
                               BEKEN_WAIT_FOREVER) != BK_OK) {
            continue;
        }
        if (!s_hardware_service.reset_key_running) {
            break;
        }

        press_start = rtos_get_time();
        rtos_delay_milliseconds(PT_HARDWARE_RESET_KEY_DEBOUNCE_MS);
        if (bk_gpio_get_input(PT_HARDWARE_RESET_KEY_GPIO)) {
            continue;
        }

        LOGI("reset key pressed\r\n");
        while (s_hardware_service.reset_key_running &&
               !bk_gpio_get_input(PT_HARDWARE_RESET_KEY_GPIO)) {
            if ((uint32_t)(rtos_get_time() - press_start) >=
                PT_HARDWARE_RESET_KEY_LONG_PRESS_MS) {
                bk_err_t ret;

                LOGW("reset key long press, clear saved profile\r\n");
                ret = device_cloud_clear_saved_profile();
                if (ret != BK_OK) {
                    LOGE("clear saved profile failed: %d\r\n", ret);
                    break;
                }

#if defined(CONFIG_BK_WIFI_BACKUP) && (CONFIG_BK_WIFI_BACKUP)
                /* A factory reset must not leave the previous owner's backup
                 * Wi-Fi credentials behind. The env entry is also deleted by
                 * device_cloud_clear_saved_profile() as a safety net. */
                ret = bk_wifi_backup_clear();
                if (ret != BK_OK) {
                    LOGE("clear backup Wi-Fi list failed: %d\r\n", ret);
                }
#endif

                LOGI("saved profile cleared, reboot\r\n");
                bk_reboot();
                break;
            }
            rtos_delay_milliseconds(PT_HARDWARE_RESET_KEY_POLL_MS);
        }
    }

    if (s_hardware_service.reset_key_exit_sem != NULL) {
        (void)rtos_set_semaphore(&s_hardware_service.reset_key_exit_sem);
    }
    s_hardware_service.reset_key_thread = NULL;
    rtos_delete_thread(NULL);
}

static void pt_hardware_service_reset_key_deinit(void)
{
    s_hardware_service.reset_key_running = false;
    (void)bk_gpio_disable_interrupt(PT_HARDWARE_RESET_KEY_GPIO);
    if (s_hardware_service.reset_key_irq_registered) {
        (void)bk_gpio_unregister_isr(PT_HARDWARE_RESET_KEY_GPIO);
        s_hardware_service.reset_key_irq_registered = false;
    }

    if (s_hardware_service.reset_key_sem != NULL) {
        (void)rtos_set_semaphore(&s_hardware_service.reset_key_sem);
    }
    if (s_hardware_service.reset_key_thread != NULL &&
        s_hardware_service.reset_key_exit_sem != NULL &&
        rtos_get_semaphore(&s_hardware_service.reset_key_exit_sem,
                           PT_HARDWARE_RESET_KEY_STOP_WAIT_MS) != BK_OK) {
        LOGW("reset key task stop timeout\r\n");
    }

    if (s_hardware_service.reset_key_exit_sem != NULL) {
        (void)rtos_deinit_semaphore(
            &s_hardware_service.reset_key_exit_sem);
    }
    if (s_hardware_service.reset_key_sem != NULL) {
        (void)rtos_deinit_semaphore(&s_hardware_service.reset_key_sem);
    }
    s_hardware_service.reset_key_thread = NULL;
}

static bk_err_t pt_hardware_service_reset_key_init(void)
{
    bk_err_t ret;

    ret = rtos_init_semaphore(&s_hardware_service.reset_key_sem, 1);
    if (ret != BK_OK) {
        goto fail;
    }
    ret = rtos_init_semaphore(&s_hardware_service.reset_key_exit_sem, 1);
    if (ret != BK_OK) {
        goto fail;
    }
    ret = bk_gpio_enable_input(PT_HARDWARE_RESET_KEY_GPIO);
    if (ret != BK_OK) {
        goto fail;
    }

    s_hardware_service.reset_key_running = true;
    ret = rtos_create_thread(
        &s_hardware_service.reset_key_thread,
        BEKEN_DEFAULT_WORKER_PRIORITY,
        "pt_reset_key",
        (beken_thread_function_t)pt_hardware_service_reset_key_task,
        PT_HARDWARE_RESET_KEY_TASK_STACK,
        NULL);
    if (ret != BK_OK) {
        s_hardware_service.reset_key_thread = NULL;
        goto fail;
    }

    ret = bk_gpio_register_isr(PT_HARDWARE_RESET_KEY_GPIO,
                               pt_hardware_service_reset_key_isr);
    if (ret != BK_OK) {
        goto fail;
    }
    s_hardware_service.reset_key_irq_registered = true;

    ret = bk_gpio_set_interrupt_type(PT_HARDWARE_RESET_KEY_GPIO,
                                     GPIO_INT_TYPE_FALLING_EDGE);
    if (ret != BK_OK) {
        goto fail;
    }
    (void)bk_gpio_clear_interrupt(PT_HARDWARE_RESET_KEY_GPIO);
    ret = bk_gpio_enable_interrupt(PT_HARDWARE_RESET_KEY_GPIO);
    if (ret != BK_OK) {
        goto fail;
    }

    LOGI("reset key ready, gpio=%u active=LOW long_press=%ums\r\n",
         (unsigned int)PT_HARDWARE_RESET_KEY_GPIO,
         (unsigned int)PT_HARDWARE_RESET_KEY_LONG_PRESS_MS);
    return BK_OK;

fail:
    pt_hardware_service_reset_key_deinit();
    return ret;
}

static void pt_hardware_service_config_camera_sp_nv12(uint16_t width,
                                                      uint16_t height)
{
    camera_board_config_t *config = app_camera_board_config_get();

    if (config == NULL) {
        return;
    }

    config->isp.sp_enable = true;
    config->isp.sp_flexa = false;
    config->isp.sp_width = width;
    config->isp.sp_height = height;
    config->isp.sp_format = BK_PIXEL_FORMAT_NV12;
}

/* Image orientation plus motor view semantics. The user mode offsets the
 * mounting baseline; QR provisioning always previews the baseline. */
static void pt_hardware_service_view_flip_apply(bool use_user_cfg)
{
    pt_view_mode_t mode = use_user_cfg
        ? pt_view_mode_from_u8(pt_settings_get_u8(PT_SLOT_FLIP_ENABLE))
        : PT_VIEW_MODE_OFF;
    bool hmirror = (PT_HARDWARE_BASE_HMIRROR != 0) ^ (mode != PT_VIEW_MODE_OFF);
    bool vflip = (PT_HARDWARE_BASE_VFLIP != 0) ^ (mode == PT_VIEW_MODE_FLIP_180);
    avdk_err_t ret;

    ret = app_camera_set_mirror_flip(hmirror, vflip);
    pt_motor_set_view_mode(mode);
    LOGI("view mode=%u hmirror=%u vflip=%u ret=%d\r\n",
         (unsigned int)mode, (unsigned int)hmirror,
         (unsigned int)vflip, ret);
}

void pt_hardware_service_view_flip_reload(void)
{
    pt_hardware_service_view_flip_apply(
        !(s_hardware_service.camera_on &&
          s_hardware_service.camera_profile == PT_CAMERA_PROFILE_QR_PROVISION));
}

/* AE flicker frequency from the persisted enum, 0 means disable. */
static uint32_t pt_hardware_service_anti_flicker_freq(uint8_t mode)
{
    if (mode == PT_ANTI_FLICKER_50HZ) {
        return 50;
    }
    if (mode == PT_ANTI_FLICKER_60HZ) {
        return 60;
    }
    return 0;
}

/* Only the anti-flicker field is changed; the remaining exposure attributes
 * keep the calibration values. */
bk_err_t pt_hardware_service_anti_flicker_reload(void)
{
    isp_control_t *isp = (isp_control_t *)app_isp_handle_get();
    ISP_EXPOSURE_ATTR_S *exp;
    uint32_t freq;
    int ret;

    if (isp == NULL) {
        /* Camera off: keep the value and apply it on the next turn-on. */
        return BK_OK;
    }

    /* A few hundred bytes, not on the caller stack (ctrl channel thread). */
    exp = (ISP_EXPOSURE_ATTR_S *)os_malloc(sizeof(*exp));
    if (exp == NULL) {
        return BK_ERR_NO_MEM;
    }

    ret = VSI_MPI_ISP_GetExposureAttr(isp->port, exp);
    if (ret != 0) {
        LOGE("anti-flicker read exposure failed: %d\r\n", ret);
        os_free(exp);
        return BK_FAIL;
    }

    freq = pt_hardware_service_anti_flicker_freq(
        pt_settings_get_u8(PT_SLOT_ANTI_FLICKER));
    exp->autoAttr.antiflicker.enable = freq != 0 ? 1 : 0;
    if (freq != 0) {
        exp->autoAttr.antiflicker.flickerFreq = freq;
    }
    ret = VSI_MPI_ISP_SetExposureAttr(isp->port, exp);
    os_free(exp);
    /* Same as bk_isp_set_exposure_attr(): not streaming yet means the value
     * only lands on commit. */
    if (ret == 0 && !VSI_MPI_ISP_SnsStreamStatus(isp->port)) {
        ret = VSI_MPI_ISP_CommitExposureAttr(isp->port);
    }
    LOGI("anti-flicker freq=%u ret=%d\r\n", (unsigned int)freq, ret);
    return ret == 0 ? BK_OK : BK_FAIL;
}

static bk_err_t pt_hardware_service_camera_turn_on_full(void)
{
    camera_board_config_t *config = app_camera_board_config_get();
    bk_isp_camera_ctlr_handle_t handle;
    int ret;

    if (config == NULL) {
        LOGE("camera board config is NULL\r\n");
        return BK_ERR_STATE;
    }

    pt_hardware_service_config_camera_sp_nv12(PT_HARDWARE_WORKING_SP_WIDTH,
                                              PT_HARDWARE_WORKING_SP_HEIGHT);

    if (app_isp_handle_get() == NULL) {
        ret = app_isp_mipi_camera_turn_on(config);
        if (ret != BK_OK) {
            LOGE("open MIPI camera MP channel failed: %d\r\n", ret);
            return ret;
        }
    }

    handle = app_isp_camera_ctlr_handle_get();
    if (handle == NULL) {
        LOGE("camera controller handle is NULL\r\n");
        return BK_ERR_STATE;
    }

    if (bk_isp_camera_channel_state_get(handle, APP_ISP_MP_CHN_ID) !=
        ISP_CHANNEL_STATE_TURN_ON) {
        LOGE("ISP MP channel is not on\r\n");
        return BK_ERR_STATE;
    }

    if (bk_isp_camera_channel_state_get(handle, APP_ISP_SP_CHN_ID) !=
        ISP_CHANNEL_STATE_TURN_ON) {
        ret = app_isp_camera_sp_channel_turn_on(config);
        if (ret != BK_OK) {
            LOGE("open ISP SP channel failed: %d\r\n", ret);
            return ret;
        }
    }

    s_hardware_service.camera_on = true;
    LOGI("camera turn on, MP/SP ready\r\n");
    return BK_OK;
}

static bk_err_t pt_hardware_service_camera_turn_on_sp_only(void)
{
    camera_board_config_t *config = app_camera_board_config_get();
    bk_isp_camera_ctlr_handle_t handle;
    int ret;

    if (config == NULL) {
        LOGE("camera board config is NULL\r\n");
        return BK_ERR_STATE;
    }

    pt_hardware_service_config_camera_sp_nv12(PT_HARDWARE_QR_SP_WIDTH,
                                              PT_HARDWARE_QR_SP_HEIGHT);

    if (app_isp_handle_get() == NULL) {
        ret = app_isp_mipi_camera_sp_turn_on(config);
        if (ret != BK_OK) {
            LOGE("open SP-only MIPI camera failed: %d\r\n", ret);
            return ret;
        }
    } else {
        handle = app_isp_camera_ctlr_handle_get();
        if (handle == NULL) {
            LOGE("camera controller handle is NULL\r\n");
            return BK_ERR_STATE;
        }
        if (bk_isp_camera_channel_state_get(handle, APP_ISP_MP_CHN_ID) ==
            ISP_CHANNEL_STATE_TURN_ON) {
            LOGE("camera MP channel is already on\r\n");
            return BK_ERR_BUSY;
        }
        if (bk_isp_camera_channel_state_get(handle, APP_ISP_SP_CHN_ID) !=
                ISP_CHANNEL_STATE_TURN_ON) {
            ret = app_isp_camera_sp_channel_turn_on(config);
            if (ret != BK_OK) {
                LOGE("open ISP SP channel failed: %d\r\n", ret);
                return ret;
            }
        }
    }

    s_hardware_service.camera_on = true;
    LOGI("camera turn on, SP-only ready\r\n");
    return BK_OK;
}

static bk_err_t pt_hardware_service_camera_turn_on(
    pt_camera_profile_t profile)
{
    bk_err_t ret;

    if (profile >= PT_CAMERA_PROFILE_MAX) {
        return BK_ERR_PARAM;
    }

    if (s_hardware_service.camera_on &&
        s_hardware_service.camera_profile == profile) {
        return BK_OK;
    }
    if (s_hardware_service.camera_on) {
        return BK_ERR_BUSY;
    }

    /* Settle mirror/flip before the sensor starts, the ISP caches it. */
    pt_hardware_service_view_flip_apply(
        profile != PT_CAMERA_PROFILE_QR_PROVISION);

    if (profile == PT_CAMERA_PROFILE_QR_PROVISION) {
        ret = pt_hardware_service_camera_turn_on_sp_only();
    } else {
        ret = pt_hardware_service_camera_turn_on_full();
    }

    if (ret == BK_OK) {
        s_hardware_service.camera_profile = profile;
        /* QR provisioning keeps the calibration baseline, like mirror/flip. */
        if (profile != PT_CAMERA_PROFILE_QR_PROVISION) {
            (void)pt_hardware_service_anti_flicker_reload();
        }
#if defined(CONFIG_INTEGRATION_DOORBELL) && CONFIG_DOORBELL_AUDIO_SHARED_CAPTURE
        /*
         * Always-on capture starts together with the camera: during BOOTING
         * the ADC gets no DMA interrupt, so it only streams correctly after
         * the system reaches WORKING and the clocks and power are stable.
         */
        if (audio_frame_pump_start() != BK_OK) {
            LOGW("audio capture start failed\r\n");
        }
#endif
    }
    return ret;
}

static bk_err_t pt_hardware_service_camera_turn_off(void)
{
    int ret = BK_OK;

#if defined(CONFIG_INTEGRATION_DOORBELL)
    /* Capture must never outlive the sensor (privacy mode relies on this). */
    (void)audio_frame_pump_stop();
#endif

    if (app_isp_handle_get() != NULL) {
        ret = app_isp_camera_turn_off();
        if (ret != BK_OK) {
            LOGE("camera turn off failed: %d\r\n", ret);
            return ret;
        }
    }

    s_hardware_service.camera_on = false;
    s_hardware_service.camera_profile = PT_CAMERA_PROFILE_WORKING;
    LOGI("camera turn off\r\n");
    return BK_OK;
}

static bk_err_t pt_hardware_service_motor_self_check(void)
{
    bk_err_t ret;

    if (!s_hardware_service.motor_ready && pt_motor_init() != BK_OK) {
        return BK_FAIL;
    }
    s_hardware_service.motor_ready = true;

    ret = prompt_tone_play(PROMPT_TONE_TONE1);
    if (ret == BK_OK) {
        ret = prompt_tone_wait_idle(PT_HARDWARE_PROMPT_TONE_TIMEOUT_MS);
        if (ret != BK_OK) {
            LOGW("wait self-check prompt tone failed: %d\r\n", ret);
        }
    } else {
        LOGW("play self-check prompt tone failed: %d\r\n", ret);
    }

    pt_motor_set_self_check_fast(true);
    ret = pt_motor_self_check();
    if (ret == BK_OK) {
        ret = pt_motor_wait_idle(PT_HARDWARE_MOTOR_SELF_CHECK_TIMEOUT_MS);
    }
    if (ret == BK_OK) {
        ret = pt_motor_go_pos(PT_MOTOR_DEFAULT_PAN_STEP,
                              PT_MOTOR_DEFAULT_TILT_STEP);
    }
    if (ret == BK_OK) {
        ret = pt_motor_wait_idle(PT_HARDWARE_MOTOR_SELF_CHECK_TIMEOUT_MS);
    }
    pt_motor_set_self_check_fast(false);
    return ret;
}

static bk_err_t pt_hardware_service_boot_init(const pt_command_t *cmd)
{
    pt_register_info_t *info =
        cmd ? (pt_register_info_t *)cmd->data : NULL;
    bk_err_t ret;

    if (info == NULL || cmd->data_len < sizeof(*info)) {
        return BK_ERR_PARAM;
    }
    os_memset(info, 0, sizeof(*info));

    if (pt_motor_init() == BK_OK) {
        s_hardware_service.motor_ready = true;
    }

    ret = pt_hardware_service_motor_self_check();

    /* Start the PTZ arbitration layer only after the zero point has been
     * rebuilt, so a persisted cruise can never fight the boot self-check. */
    (void)pt_ptz_session_init();

#if defined(CONFIG_INTEGRATION_DOORBELL)
    /*
     * Bring up the doorbell subsystem (including BLE provisioning
     * advertising) only after the self check completes, so the phone cannot
     * finish provisioning while the self check is still running.
     */
    doorbell_core_init();
#endif

    if (ret != BK_OK) {
        LOGE("motor self check failed: %d\r\n", ret);
        return ret;
    }

    /*
     * Report the real persisted registration state so a provisioned device
     * follows the saved-profile boot path instead of always starting
     * UNPROVISIONED. device_cloud_init() has already run in
     * pt_state_machine_init(), so reading the profile here is safe.
     */
    info->status = device_cloud_is_registered()
        ? PT_REGISTER_STATUS_REGISTERED
        : PT_REGISTER_STATUS_UNREGISTERED;
    return BK_OK;
}

bk_err_t pt_hardware_service_init(void)
{
    bk_err_t ret;

    if (s_hardware_service.initialized) {
        return BK_OK;
    }

    ret = pt_hardware_service_reset_key_init();
    if (ret != BK_OK) {
        LOGE("reset key init failed: %d\r\n", ret);
        return ret;
    }

    s_hardware_service.initialized = true;
    LOGI("init\r\n");
    return BK_OK;
}

bk_err_t pt_hardware_service_deinit(void)
{
    pt_hardware_service_reset_key_deinit();
    (void)pt_motor_deinit();
    s_hardware_service.initialized = false;
    s_hardware_service.camera_on = false;
    s_hardware_service.motor_ready = false;
    s_hardware_service.camera_profile = PT_CAMERA_PROFILE_WORKING;
    return BK_OK;
}

bk_err_t pt_hardware_service_handle(const pt_command_t *cmd)
{
    if (!s_hardware_service.initialized) {
        return BK_ERR_STATE;
    }
    if (cmd == NULL || cmd->target != PT_SERVICE_HARDWARE) {
        return BK_ERR_PARAM;
    }

    switch (cmd->id) {
    case PT_CMD_HARDWARE_BOOT_INIT:
        return pt_hardware_service_boot_init(cmd);

    case PT_CMD_HARDWARE_CAMERA_TURN_ON:
        return pt_hardware_service_camera_turn_on(
            (pt_camera_profile_t)cmd->value);

    case PT_CMD_HARDWARE_CAMERA_TURN_OFF:
        return pt_hardware_service_camera_turn_off();

    default:
        LOGW("unhandled cmd=%d\r\n", cmd->id);
        break;
    }

    return BK_OK;
}

bool pt_hardware_service_camera_is_on(void)
{
    return s_hardware_service.initialized && app_isp_handle_get() != NULL;
}
