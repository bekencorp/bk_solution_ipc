#include "bk_private/bk_init.h"
#include <components/system.h>
#include <components/log.h>
#include <os/os.h>
#include <components/shell_task.h>
#include <components/bk_frame_buffer.h>
#include <stdint.h>
#include <driver/gpio.h>
#include <driver/gpio_types.h>
#include "gpio_driver.h"
#include "media_service.h"
#include "app_camera.h"
#include "devices_mgmt.h"
#include "avdk_monitor.h"
#ifdef CONFIG_INTEGRATION_DOORBELL
#include "doorbell_comm.h"
#include "bk_smart_config.h"
#endif
#include "doorbell_ipc_msg.h"
#include "doorbell_keepalive.h"
#include "aov_ap_state_machine.h"
#include "aov_ap_motion.h"
#include "aov_ap_snapshot.h"
#include "aov_ap_qr_provision.h"
#include "aov_ap_wifi.h"

extern void aov_ap_cli_init(void);

void app_camera_board_sensor_avdd_set(bool on)
{
    /* F37C sensor module: PCIS_EN (GPIO P27) controls the 2.8V AVDD LDO. */
    bk_gpio_enable_output(GPIO_27);
    if (on) {
        bk_gpio_set_output_high(GPIO_27);
    } else {
        bk_gpio_set_output_low(GPIO_27);
    }
}

static int aov_ap_stop_all(void *user_data)
{
    int ret = aov_ap_snapshot_stop(user_data);
    int motion_ret = aov_ap_motion_stop(user_data);

    return (ret != BK_OK) ? ret : motion_ret;
}

static const aov_ap_backend_ops_t s_aov_backend_ops = {
    .qr_provision_start = aov_ap_qr_provision_start,
    .qr_provision_stop = aov_ap_qr_provision_stop,
    .capture_gray = aov_ap_motion_capture_gray,
    .motion_detect = aov_ap_motion_detect,
    .capture_snapshot = aov_ap_snapshot_capture,
    .stop_all = aov_ap_stop_all,
};

int main(void)
{
    bk_init();
    BK_LOG_ON_ERR(aov_ap_wifi_init());
    aov_ap_state_machine_init(&s_aov_backend_ops);
    aov_ap_job_t aov_job = aov_ap_state_machine_get_pending_job();
    bool need_doorbell_stack =
        (aov_job == AOV_AP_JOB_NORMAL_BOOT) ||
        (aov_job == AOV_AP_JOB_QR_PROVISION) ||
        (aov_job == AOV_AP_JOB_LIVE_STREAM);

    media_service_init();

    BK_LOGI(NULL, "AP main running...\r\n");

    camera_board_config_t camera_board = {0};

    camera_board.mipi.enable = true;
    /* F37C sensor module wiring, aligned with the f37c_fusion reference
     * project: I2C1 SCL=60/SDA=64, RESET=40, PWDN=65, XCLK=59. */
    camera_board.mipi.pin_scl = GPIO_60;
    camera_board.mipi.pin_sda = GPIO_64;
    camera_board.mipi.i2c_id = 1;
    camera_board.mipi.pin_reset = GPIO_40;
    camera_board.mipi.pin_pwdn = GPIO_65;
    camera_board.mipi.pin_xclk = GPIO_59;
    camera_board.mipi.sensor_max_width = 1920;
    camera_board.mipi.sensor_max_height = 1080;
    camera_board.mipi.sensor_fps = 30;
    camera_board.mipi.hmirror = 0;
    camera_board.mipi.vflip = 0;
    camera_board.isp.mp_enable = true;
    camera_board.isp.mp_flexa = true;
    camera_board.isp.mp_width = 1920;
    camera_board.isp.mp_height = 1080;
    camera_board.isp.mp_format = BK_PIXEL_FORMAT_NV12;
    camera_board.isp.sp_enable = false;
    camera_board.isp.sp_flexa = false;

    bk_frame_buffer_init();

    /* Board config for Multimedia config */
    app_camera_board_config_set(&camera_board);

    /* Debug config for Multimedia */
    avdk_monitor_init();
    avdk_monitor_start();

    devices_mgmt_init();

#if (defined(CONFIG_INTEGRATION_DOORBELL))
    if (need_doorbell_stack)
    {
        bk_smart_config_init();
        doorbell_core_init();

#if (CONFIG_ASR_SERVICE_WITH_MIC)
        if (aov_job == AOV_AP_JOB_NORMAL_BOOT ||
            aov_job == AOV_AP_JOB_LIVE_STREAM)
        {
            extern int doorbell_asr_turn_on(void);
            doorbell_asr_turn_on();
        }
#endif

        doorbell_ipc_wakeup_env_init();
        if (aov_job == AOV_AP_JOB_NORMAL_BOOT ||
            aov_job == AOV_AP_JOB_LIVE_STREAM)
        {
            doorbell_keepalive_handle_wakeup_reason();
        }
    }

#endif

#if CONFIG_VOICE_SERVICE_TEST
    int cli_voice_init(void);
    cli_voice_init();
#endif

    //doorbell_keepalive_cli_init();
    aov_ap_cli_init();
    aov_ap_state_machine_start();

    return 0;
}
