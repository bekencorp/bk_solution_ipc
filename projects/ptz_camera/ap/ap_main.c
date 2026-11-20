#include "bk_private/bk_init.h"
#include <components/system.h>
#include <components/log.h>
#include <os/os.h>
#include <components/shell_task.h>
#include <components/bk_frame_buffer.h>
#include <stdint.h>
#include <driver/gpio.h>
#include <driver/gpio_types.h>
#include "sys_driver.h"
#include "gpio_driver.h"
#include "media_service.h"
#include "app_camera.h"
#include "devices_mgmt.h"
#include "avdk_monitor.h"
#ifdef CONFIG_INTEGRATION_DOORBELL
#include "doorbell_comm.h"
#include "doorbell_jsonrpc.h"
#include "bk_smart_config.h"
#endif
#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
#include "doorbell_ipc_msg.h"
#include "doorbell_keepalive.h"
#endif
#include "pt_device_control.h"
#include "pt_command_core.h"
#include "pt_state_machine.h"
#include "audio_output.h"
#include "prompt_tone.h"
#include "device_cloud.h"
#if defined(CONFIG_BK_WIFI_BACKUP) && (CONFIG_BK_WIFI_BACKUP)
#include "bk_wifi_backup.h"
#endif
#if CONFIG_PTZ_CAMERA_3DNR_SUPPORT
#include "pt_3dnr_bringup.h"
#endif

extern int cli_pt_state_init(void);
extern int cli_pt_isp_luma_init(void);
extern int cli_pt_siren_init(void);

#if defined(CONFIG_BK_WIFI_BACKUP) && (CONFIG_BK_WIFI_BACKUP)
/*
 * Persist the network the backup module just switched to, so the next boot and
 * the next reconnect use the reachable AP instead of the failed primary one.
 * The backup list itself is stored separately by bk_wifi_backup.
 */
static void pt_wifi_backup_on_switch_success(const char *ssid,
                                             const char *pwd,
                                             void *user)
{
    (void)user;

    if (ssid == NULL || pwd == NULL || ssid[0] == '\0') {
        return;
    }

    if (device_cloud_wifi_apply_switched_network(ssid, pwd) != BK_OK) {
        BK_LOGW(NULL, "persist switched network %s failed\r\n", ssid);
    }
}
#endif

static void pt_psram_qos_config(void)
{
    sys_drv_set_psram_isp_qos(3);
    sys_drv_set_psram_h26e_qos(3);
    sys_drv_set_psram_dma1_qos(3);
    sys_drv_set_psram_npu0_qos(0);
    sys_drv_set_psram_npu1_qos(0);
}

int main(void)
{
    bk_init();
    pt_psram_qos_config();
    media_service_init();

    BK_LOGI(NULL, "AP main running...\r\n");

    camera_board_config_t camera_board = {0};

    camera_board.mipi.enable = true;
    camera_board.mipi.pin_scl = GPIO_64;
    camera_board.mipi.pin_sda = GPIO_65;
    camera_board.mipi.i2c_id = 1;
    camera_board.mipi.pin_reset = GPIO_60;
    camera_board.mipi.pin_pwdn = -1;
    camera_board.mipi.pin_xclk = GPIO_59;
    camera_board.mipi.sensor_max_width = 1920;
    camera_board.mipi.sensor_max_height = 1080;
    camera_board.mipi.sensor_fps = 18;
    camera_board.isp.mp_enable = true;
    camera_board.isp.mp_flexa = true;
    camera_board.isp.mp_width = 1920;
    camera_board.isp.mp_height = 1080;
    camera_board.isp.mp_format = BK_PIXEL_FORMAT_NV12;
    camera_board.isp.sp_enable = false;
    camera_board.isp.sp_flexa = false;
    /* Sensor mounting baseline; the user flip switch is applied on top. */
    camera_board.mipi.hmirror = 0;
    camera_board.mipi.vflip = 0;

    bk_frame_buffer_init();

    /* Board config for Multimedia config */
    app_camera_board_config_set(&camera_board);

    if (audio_output_init() != BK_OK) {
        BK_LOGE(NULL, "audio output init failed\r\n");
    }
    if (pt_state_machine_init() != BK_OK) {
        BK_LOGE(NULL, "pt state machine init failed\r\n");
    }
    if (pt_device_control_init() != BK_OK) {
        BK_LOGE(NULL, "pt device control init failed\r\n");
    }
    if (pt_command_core_init() != BK_OK) {
        BK_LOGE(NULL, "pt command core init failed\r\n");
    }

    /* Debug config for Multimedia */
    avdk_monitor_init();
    avdk_monitor_start();

    devices_mgmt_init();

#if (defined(CONFIG_INTEGRATION_DOORBELL))
    gpio_dev_unmap(GPIO_55);
    bk_gpio_enable_output(GPIO_55);
    bk_gpio_set_output_low(GPIO_55);

    bk_smart_config_init();
    /* doorbell_core_init() is deferred until after the self-test completes (see
     * pt_hardware_service_boot_init), so the BLE provisioning broadcast is not
     * started during the self-test. */

#if defined(CONFIG_BK_WIFI_BACKUP) && (CONFIG_BK_WIFI_BACKUP)
    /* Load the encrypted backup list, start the auto-switch worker and register
     * the wifi_bk CLI. Wi-Fi connects later through the cloud flow, so this only
     * needs to observe STA events from here on. */
    if (bk_wifi_backup_init() != BK_OK) {
        BK_LOGW(NULL, "wifi backup init failed\r\n");
    } else if (bk_wifi_backup_set_switch_success_cb(
                   pt_wifi_backup_on_switch_success, NULL) != BK_OK) {
        BK_LOGW(NULL, "register wifi backup switch callback failed\r\n");
    }
#endif

#if CONFIG_ASR_SERVICE_WITH_MIC
    extern int doorbell_asr_turn_on(void);
    // doorbell_asr_turn_on();
#endif

#endif

#if CONFIG_VOICE_SERVICE_TEST
    int cli_voice_init(void);
    cli_voice_init();
#endif
    if (prompt_tone_init() != BK_OK) {
        BK_LOGE(NULL, "prompt tone init failed\r\n");
    }
    cli_pt_state_init();
    cli_pt_isp_luma_init();
    cli_pt_siren_init();
#if CONFIG_PTZ_CAMERA_3DNR_SUPPORT
    pt_3dnr_cli_init();
#endif

#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
    doorbell_ipc_wakeup_env_init();
    doorbell_keepalive_handle_wakeup_reason();
#endif
    //doorbell_keepalive_cli_init();

    if (pt_state_machine_start() != BK_OK) {
        BK_LOGE(NULL, "pt state machine start failed\r\n");
    } else {
        (void)pt_state_machine_post_simple_event(PT_EVT_BOOT_COMPLETED);
    }

    return 0;
}
