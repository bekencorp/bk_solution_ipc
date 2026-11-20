#include "pt_state_machine.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "device_cloud.h"
#include <components/bk_frame_buffer.h>
#include <components/log.h>
#include <os/mem.h>
#include <os/os.h>
#include <os/str.h>

#include "prompt_tone.h"
#include "audio_output.h"
#include "doorbell_audio_device.h"
#include "pt_download_service.h"
#include "pt_hardware_service.h"
#include "pt_light_service.h"
#include "pt_monitor_service.h"
#include "pt_playback_service.h"
#include "pt_person_follow.h"
#include "pt_privacy_service.h"
#include "pt_ptz_session.h"
#include "pt_qr_provision_service.h"
#include "pt_record_service.h"
#include "pt_settings.h"
#include "pt_sound_service.h"
#include "pt_state_store.h"
#include "pt_state_types.h"
#include "doorbell_devices.h"
#if CONFIG_PTZ_CAMERA_3DNR_SUPPORT
#include "pt_3dnr_bringup.h"
#endif

#define TAG "pt_state"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define PT_STATE_MACHINE_QUEUE_DEPTH 16
#define PT_STATE_MACHINE_TASK_STACK  (1024 * 8)

typedef struct {
    bool initialized;
    bool started;
    beken_thread_t thread;
    beken_queue_t queue;
    pt_state_t state;
} pt_state_machine_ctx_t;

static pt_state_machine_ctx_t s_pt_state_machine;

static const char *const s_state_names[PT_STATE_MAX] = {
    [PT_STATE_BOOTING] = "BOOTING",
    [PT_STATE_UNPROVISIONED] = "UNPROVISIONED",
    [PT_STATE_WORKING] = "WORKING",
    [PT_STATE_ERROR] = "ERROR",
};

static const char *const s_event_names[PT_EVT_MAX] = {
    [PT_EVT_BOOT_COMPLETED] = "BOOT_COMPLETED",
    [PT_EVT_REGISTER_STATUS] = "REGISTER_STATUS",
    [PT_EVT_PROVISION_START] = "PROVISION_START",
    [PT_EVT_PROVISION_CONFIG_READY] = "PROVISION_CONFIG_READY",
    [PT_EVT_PROVISION_FAILED] = "PROVISION_FAILED",
    [PT_EVT_WIFI_READY] = "WIFI_READY",
    [PT_EVT_WIFI_LOST] = "WIFI_LOST",
    [PT_EVT_WIFI_CONNECT_FAILED] = "WIFI_CONNECT_FAILED",
    [PT_EVT_CLOUD_CONNECTED] = "CLOUD_CONNECTED",
    [PT_EVT_CLOUD_CONNECT_FAILED] = "CLOUD_CONNECT_FAILED",
    [PT_EVT_CLOUD_DISCONNECTED] = "CLOUD_DISCONNECTED",
    [PT_EVT_CLOUD_PROVISION_BINDING_RESULT] =
        "CLOUD_PROVISION_BINDING_RESULT",
    [PT_EVT_MONITOR_MOTION_DETECTED] = "MONITOR_MOTION_DETECTED",
    [PT_EVT_MONITOR_MOTION_CLEARED] = "MONITOR_MOTION_CLEARED",
    [PT_EVT_RECORD_REEVALUATE] = "RECORD_REEVALUATE",
    [PT_EVT_SERVICE_ERROR] = "SERVICE_ERROR",
    [PT_EVT_PRIVACY_ENTER] = "PRIVACY_ENTER",
    [PT_EVT_PRIVACY_EXIT] = "PRIVACY_EXIT",
    [PT_EVT_EXIT] = "EXIT",
};

const char *pt_state_machine_state_name(pt_state_t state)
{
    if (state >= PT_STATE_MAX || s_state_names[state] == NULL) {
        return "UNKNOWN";
    }
    return s_state_names[state];
}

const char *pt_state_machine_event_name(pt_event_id_t event)
{
    if (event >= PT_EVT_MAX || s_event_names[event] == NULL) {
        return "UNKNOWN";
    }
    return s_event_names[event];
}

static bool pt_state_machine_event_data_is_external(pt_event_id_t id)
{
    (void)id;
    return false;
}

bk_err_t pt_state_machine_set_state(pt_state_t next)
{
    pt_state_t previous = s_pt_state_machine.state;

    if (!s_pt_state_machine.initialized) {
        return BK_ERR_STATE;
    }
    if (next >= PT_STATE_MAX) {
        return BK_ERR_PARAM;
    }
    if (previous == next) {
        return BK_OK;
    }

    s_pt_state_machine.state = next;
    LOGI("state: %s -> %s\r\n",
         pt_state_machine_state_name(previous),
         pt_state_machine_state_name(next));
    return BK_OK;
}

static bk_err_t pt_state_machine_dispatch_command(const pt_command_t *cmd)
{
    if (cmd == NULL || cmd->target >= PT_SERVICE_MAX || cmd->id >= PT_CMD_MAX) {
        return BK_ERR_PARAM;
    }

    switch (cmd->target) {
    case PT_SERVICE_HARDWARE:
        return pt_hardware_service_handle(cmd);

    case PT_SERVICE_MONITOR:
        return pt_monitor_service_handle(cmd);

    case PT_SERVICE_QR_PROVISION:
        return pt_qr_provision_service_handle(cmd);

    case PT_SERVICE_LIGHT:
        return pt_light_service_handle(cmd);

    default:
        return BK_ERR_PARAM;
    }
}

static bk_err_t pt_state_machine_fill_device_cloud_config(
    const pt_provision_config_t *config,
    device_cloud_provision_config_t *cloud_config)
{
    if (config == NULL || cloud_config == NULL) {
        return BK_ERR_PARAM;
    }

    os_memset(cloud_config, 0, sizeof(*cloud_config));
    cloud_config->provision_version = config->provision_version;
    os_strncpy(cloud_config->provision_code,
               config->provision_code,
               sizeof(cloud_config->provision_code) - 1);
    os_strncpy(cloud_config->provision_url,
               config->provision_url,
               sizeof(cloud_config->provision_url) - 1);
    os_strncpy(cloud_config->wifi.ssid,
               config->wifi_ssid,
               sizeof(cloud_config->wifi.ssid) - 1);
    os_strncpy(cloud_config->wifi.password,
               config->wifi_password,
               sizeof(cloud_config->wifi.password) - 1);

    return BK_OK;
}

static bk_err_t pt_state_machine_start_provisioning_flow(
    const pt_provision_config_t *config)
{
    device_cloud_provision_config_t *cloud_config;
    bk_err_t ret;

    cloud_config = (device_cloud_provision_config_t *)bk_frame_buffer_malloc(
        MEM_SLAB_HEAP_UNCODED, sizeof(*cloud_config));
    if (cloud_config == NULL) {
        return BK_ERR_NO_MEM;
    }

    ret = pt_state_machine_fill_device_cloud_config(config, cloud_config);
    if (ret != BK_OK) {
        bk_frame_buffer_free(cloud_config);
        return ret;
    }

    ret = device_cloud_start_provisioning_flow(cloud_config);
    if (ret != BK_OK) {
        LOGE("start provisioning flow failed: %d\r\n", ret);
    }
    os_memset(cloud_config, 0, sizeof(*cloud_config));
    bk_frame_buffer_free(cloud_config);
    return ret;
}

static bk_err_t pt_state_machine_start_cloud_connect(void)
{
    bk_err_t ret = device_cloud_connect_online();

    if (ret != BK_OK) {
        LOGE("start cloud connect failed: %d\r\n", ret);
    }
    return ret;
}

static bk_err_t pt_state_machine_handle_cloud_binding_result(
    const pt_event_t *event)
{
    bk_err_t ret;

    (void)event;

    ret = device_cloud_handle_binding_result();

    if (ret != BK_OK) {
        LOGE("handle cloud binding result failed: %d\r\n", ret);
    }
    return ret;
}

static bk_err_t pt_state_machine_turn_on_camera(pt_camera_profile_t profile)
{
    pt_command_t camera_cmd = {
        .target = PT_SERVICE_HARDWARE,
        .id = PT_CMD_HARDWARE_CAMERA_TURN_ON,
        .value = (uintptr_t)profile,
    };
    bk_err_t ret = pt_state_machine_dispatch_command(&camera_cmd);

    if (ret != BK_OK) {
        LOGE("turn on camera profile=%u failed: %d\r\n",
             (unsigned int)profile, ret);
    }
    return ret;
}

static bk_err_t pt_state_machine_turn_off_camera(void)
{
    pt_command_t camera_cmd = {
        .target = PT_SERVICE_HARDWARE,
        .id = PT_CMD_HARDWARE_CAMERA_TURN_OFF,
    };
    bk_err_t ret = pt_state_machine_dispatch_command(&camera_cmd);

    if (ret != BK_OK) {
        LOGE("turn off camera failed: %d\r\n", ret);
    }
    return ret;
}

static bk_err_t pt_state_machine_start_qr_provision(void)
{
    pt_command_t qr_cmd = {
        .target = PT_SERVICE_QR_PROVISION,
        .id = PT_CMD_QR_PROVISION_START,
    };
    bk_err_t ret;

    if (pt_state_machine_turn_off_camera() != BK_OK) {
        pt_state_machine_set_state(PT_STATE_ERROR);
        return BK_FAIL;
    }

    ret = pt_state_machine_turn_on_camera(PT_CAMERA_PROFILE_QR_PROVISION);
    if (ret != BK_OK) {
        pt_state_machine_set_state(PT_STATE_ERROR);
        return ret;
    }

    ret = pt_state_machine_dispatch_command(&qr_cmd);

    if (ret != BK_OK) {
        LOGE("start QR provision failed: %d\r\n", ret);
        (void)pt_state_machine_turn_off_camera();
        pt_state_machine_set_state(PT_STATE_ERROR);
    }
    return ret;
}

static void pt_state_machine_stop_qr_provision(void)
{
    pt_command_t qr_cmd = {
        .target = PT_SERVICE_QR_PROVISION,
        .id = PT_CMD_QR_PROVISION_STOP,
    };

    (void)pt_state_machine_dispatch_command(&qr_cmd);
}

static void pt_state_machine_start_monitoring(void);

static bk_err_t pt_state_machine_light_command(pt_command_id_t id,
                                                uintptr_t value)
{
    pt_command_t light_cmd = {
        .target = PT_SERVICE_LIGHT,
        .id = id,
        .value = value,
    };

    return pt_state_machine_dispatch_command(&light_cmd);
}

static void pt_state_machine_light_transition_cb(bool begin, void *user_data)
{
    pt_command_t monitor_cmd = {
        .target = PT_SERVICE_MONITOR,
        .id = begin ? PT_CMD_MONITOR_IMAGE_CHANGE_BEGIN :
                      PT_CMD_MONITOR_IMAGE_CHANGE_END,
    };
    bk_err_t ret;

    (void)user_data;
    ret = pt_state_machine_dispatch_command(&monitor_cmd);
    if (ret != BK_OK) {
        LOGW("notify monitor image change begin=%u failed: %d\r\n",
             (unsigned int)begin, ret);
    }
}

static void pt_state_machine_enter_working(void)
{
#if CONFIG_PTZ_CAMERA_3DNR_SUPPORT
    /* Select the pipeline from the configuration persisted at registration
     * before enabling ISP, avoiding building the wrong pipeline first */
    pt_3dnr_load_from_env();
#endif
    pt_state_machine_stop_qr_provision();
    if (pt_state_machine_turn_off_camera() != BK_OK) {
        pt_state_machine_set_state(PT_STATE_ERROR);
        return;
    }
    pt_state_machine_set_state(PT_STATE_WORKING);
    pt_state_machine_start_monitoring();
}

static void pt_state_machine_start_monitoring(void)
{
    pt_command_t monitor_cmd = {
        .target = PT_SERVICE_MONITOR,
        .id = PT_CMD_MONITOR_START,
    };

    if (pt_privacy_service_is_enabled()) {
        /* Privacy is on: keep the sensor, encoder and microphone off. */
        pt_state_machine_set_state(PT_STATE_WORKING);
        LOGI("privacy mode on, capture pipeline stays off\r\n");
        return;
    }

    if (pt_state_machine_turn_on_camera(PT_CAMERA_PROFILE_WORKING) != BK_OK) {
        pt_state_machine_set_state(PT_STATE_ERROR);
        return;
    }

    if (smart_ipc_h264_attach() != BK_OK) {
        LOGE("attach H264 source failed\r\n");
        (void)pt_state_machine_turn_off_camera();
        pt_state_machine_set_state(PT_STATE_ERROR);
        return;
    }
    pt_record_service_set_source_ready(true);
    pt_record_service_set_working(true);

    if (pt_state_machine_light_command(PT_CMD_LIGHT_START, 0) != BK_OK) {
        LOGE("start light service failed\r\n");
        pt_record_service_set_working(false);
        pt_record_service_set_source_ready(false);
        (void)smart_ipc_h264_detach();
        (void)pt_state_machine_turn_off_camera();
        pt_state_machine_set_state(PT_STATE_ERROR);
        return;
    }

    pt_light_service_set_transition_callback(
        pt_state_machine_light_transition_cb, NULL);

    if (pt_state_machine_dispatch_command(&monitor_cmd) != BK_OK) {
        pt_light_service_set_transition_callback(NULL, NULL);
        (void)pt_state_machine_light_command(PT_CMD_LIGHT_STOP, 0);
        pt_record_service_set_working(false);
        pt_record_service_set_source_ready(false);
        (void)smart_ipc_h264_detach();
        (void)pt_state_machine_turn_off_camera();
        pt_state_machine_set_state(PT_STATE_ERROR);
        return;
    }

    pt_state_machine_set_state(PT_STATE_WORKING);
    pt_record_service_request_reevaluate();
}

static void pt_state_machine_stop_monitoring(void)
{
    pt_command_t monitor_cmd = {
        .target = PT_SERVICE_MONITOR,
        .id = PT_CMD_MONITOR_STOP,
    };

    (void)pt_state_machine_dispatch_command(&monitor_cmd);
    (void)pt_state_machine_light_command(PT_CMD_LIGHT_STOP, 0);
    pt_light_service_set_transition_callback(NULL, NULL);
    pt_record_service_set_working(false);
    pt_record_service_set_source_ready(false);
    /* The live uplink shares the H264 source; stop it before detaching. */
    (void)doorbell_video_transfer_turn_off();
    (void)smart_ipc_h264_detach();
    (void)pt_state_machine_turn_off_camera();
}

static void pt_state_machine_enter_privacy(void)
{
    /* Download is independent of the camera pipeline; stop it even when the
     * state machine is not in WORKING (for example, camera already idle). */
    pt_download_service_stop();

    if (s_pt_state_machine.state != PT_STATE_WORKING) {
        pt_privacy_service_notify_result(BK_OK);
        return;
    }

    /* The siren is independent of the capture pipeline but must stop too. */
    (void)audio_output_stop_all(3000U);

    /* Privacy owns the media resources: stop playback and talkback, and make
     * any in-flight PTZ operation unwind before the pipeline goes away. */
    (void)pt_playback_service_stop();
    (void)doorbell_audio_turn_off();
    pt_ptz_session_set_privacy_active(true);

    /* Finalize the in-flight clip while the source is still alive. */
    pt_record_service_set_working(false);
    pt_record_service_set_source_ready(false);

    /* Stops monitor, light, recording, the video uplink, H264 and the camera;
     * turning the camera off also stops the microphone pump. */
    pt_state_machine_stop_monitoring();

    LOGI("privacy mode entered\r\n");
    pt_privacy_service_notify_result(BK_OK);
}

static void pt_state_machine_exit_privacy(void)
{
    bk_err_t ret = BK_OK;

    if (s_pt_state_machine.state != PT_STATE_WORKING) {
        pt_privacy_service_notify_result(BK_OK);
        return;
    }

    pt_state_machine_start_monitoring();
    if (s_pt_state_machine.state != PT_STATE_WORKING) {
        /* The setting stays off; a reboot retries the normal path. */
        ret = BK_FAIL;
    } else {
        pt_ptz_session_set_privacy_active(false);
        pt_person_follow_set_enabled(
            pt_settings_get_u8(PT_SLOT_FOLLOW_ENABLE) != 0);
        LOGI("privacy mode exited\r\n");
    }
    pt_privacy_service_notify_result(ret);
}

static void pt_state_machine_release_event_payload(pt_event_t *event)
{
    uint32_t wipe_len;

    if (event == NULL || event->data == NULL) {
        return;
    }

    wipe_len = event->data_len;
    if (wipe_len > 0) {
        os_memset(event->data, 0, wipe_len);
    }
    os_free(event->data);
    event->data = NULL;
    event->data_len = 0;
}

static void pt_state_machine_free_event(pt_event_t *event)
{
    if (event == NULL) {
        return;
    }

    pt_state_machine_release_event_payload(event);
    os_memset(event, 0, sizeof(*event));
    os_free(event);
}

static bool pt_state_machine_handle_common_event(const pt_event_t *event)
{
    if (event == NULL) {
        return true;
    }

    switch (event->id) {
    case PT_EVT_SERVICE_ERROR:
        if (s_pt_state_machine.state == PT_STATE_WORKING) {
            pt_state_machine_stop_monitoring();
        }
        pt_state_machine_set_state(PT_STATE_ERROR);
        return true;

    case PT_EVT_PRIVACY_ENTER:
        pt_state_machine_enter_privacy();
        return true;

    case PT_EVT_PRIVACY_EXIT:
        pt_state_machine_exit_privacy();
        return true;

    default:
        break;
    }

    return false;
}

static bk_err_t pt_state_machine_start_saved_runtime_flow(void)
{
    bk_err_t ret = device_cloud_start_from_saved_profile();

    if (ret != BK_OK) {
        LOGE("start saved runtime flow failed: %d\r\n", ret);
    }
    return ret;
}

static void pt_state_machine_apply_register_info(
    const pt_register_info_t *info)
{
    bk_err_t ret;

    if (info == NULL) {
        pt_state_machine_set_state(PT_STATE_ERROR);
        return;
    }

    if (info->status == PT_REGISTER_STATUS_REGISTERED) {
        ret = pt_state_machine_start_saved_runtime_flow();

        if (ret != BK_OK) {
            pt_state_machine_set_state(PT_STATE_ERROR);
            return;
        }
        pt_state_machine_enter_working();
        return;
    }

    if (info->status == PT_REGISTER_STATUS_UNREGISTERED) {
        pt_state_machine_set_state(PT_STATE_UNPROVISIONED);
        LOGI("TODO BLE provisioning start\r\n");
        (void)pt_state_machine_start_qr_provision();
        return;
    }

    LOGE("invalid register status=%d\r\n", info->status);
    pt_state_machine_set_state(PT_STATE_ERROR);
}

static void pt_state_machine_handle_boot_completed(void)
{
    pt_register_info_t *info;
    pt_command_t hardware_cmd = {
        .target = PT_SERVICE_HARDWARE,
        .id = PT_CMD_HARDWARE_BOOT_INIT,
    };

    info = (pt_register_info_t *)os_malloc(sizeof(*info));
    if (info == NULL) {
        pt_state_machine_set_state(PT_STATE_ERROR);
        return;
    }
    os_memset(info, 0, sizeof(*info));
    hardware_cmd.data = info;
    hardware_cmd.data_len = sizeof(*info);

    if (pt_state_machine_dispatch_command(&hardware_cmd) != BK_OK) {
        os_memset(info, 0, sizeof(*info));
        os_free(info);
        pt_state_machine_set_state(PT_STATE_ERROR);
        return;
    }

    if (device_cloud_is_registered()) {
        info->status = PT_REGISTER_STATUS_REGISTERED;
        os_memset(&info->config, 0, sizeof(info->config));
    }

    pt_state_machine_apply_register_info(info);
    os_memset(info, 0, sizeof(*info));
    os_free(info);
}

static void pt_state_machine_handle_register_status_event(
    const pt_event_t *event)
{
    const pt_register_info_t *info =
        event ? (const pt_register_info_t *)event->data : NULL;

    if (event == NULL || event->result != BK_OK) {
        pt_state_machine_set_state(PT_STATE_ERROR);
        return;
    }
    if (info == NULL || event->data_len < sizeof(*info)) {
        LOGE("register status event missing info\r\n");
        pt_state_machine_set_state(PT_STATE_ERROR);
        return;
    }

    pt_state_machine_apply_register_info(info);
}

static void pt_state_machine_handle_booting(const pt_event_t *event)
{
    switch (event->id) {
    case PT_EVT_BOOT_COMPLETED:
        pt_state_machine_handle_boot_completed();
        break;

    case PT_EVT_REGISTER_STATUS:
        pt_state_machine_handle_register_status_event(event);
        break;

    default:
        LOGW("ignore %s in BOOTING\r\n",
             pt_state_machine_event_name(event->id));
        break;
    }
}

static void pt_state_machine_handle_unprovisioned(const pt_event_t *event)
{
    switch (event->id) {
    case PT_EVT_PROVISION_START:
        LOGI("TODO BLE provisioning start\r\n");
        (void)pt_state_machine_start_qr_provision();
        break;

    case PT_EVT_PROVISION_CONFIG_READY:
        if (event->data != NULL &&
            event->data_len >= sizeof(pt_provision_config_t)) {
            const pt_provision_config_t *config =
                (const pt_provision_config_t *)event->data;

            if (pt_state_machine_start_provisioning_flow(config) != BK_OK) {
                break;
            }
        } else {
            LOGW("provision config is empty, wait for valid config\r\n");
            break;
        }
        break;

    case PT_EVT_WIFI_READY:
        LOGI("WiFi ready\r\n");
        pt_record_service_set_wifi_ready();
        break;

    case PT_EVT_WIFI_CONNECT_FAILED:
        LOGW("WiFi connect failed, stay in UNPROVISIONED\r\n");
        break;

    case PT_EVT_CLOUD_PROVISION_BINDING_RESULT:
        (void)pt_state_machine_handle_cloud_binding_result(event);
        break;

    case PT_EVT_CLOUD_CONNECTED:
        pt_state_machine_enter_working();
        if (s_pt_state_machine.state == PT_STATE_WORKING) {
            /* First cloud connection after provisioning: rebuild the PTZ zero
             * point in the background and return to the center position. */
            (void)pt_ptz_session_request_boot_calibration();
        }
        break;

    case PT_EVT_CLOUD_CONNECT_FAILED:
    case PT_EVT_CLOUD_DISCONNECTED:
        LOGW("cloud connect failed, stay in UNPROVISIONED\r\n");
        break;

    case PT_EVT_PROVISION_FAILED:
        LOGW("provision failed, stay in UNPROVISIONED\r\n");
        break;

    default:
        LOGW("ignore %s in UNPROVISIONED\r\n",
             pt_state_machine_event_name(event->id));
        break;
    }
}

static void pt_state_machine_handle_working(const pt_event_t *event)
{
    switch (event->id) {
    case PT_EVT_WIFI_LOST:
        (void)device_cloud_start_from_saved_profile();
        break;

    case PT_EVT_WIFI_READY:
        LOGI("WiFi ready while WORKING\r\n");
        pt_record_service_set_wifi_ready();
        break;

    case PT_EVT_WIFI_CONNECT_FAILED:
        LOGW("TODO WiFi reconnect backoff while WORKING\r\n");
        break;

    case PT_EVT_CLOUD_CONNECTED:
        LOGI("TODO sync pending alarms\r\n");
        /* Already in WORKING (saved-profile boot): the first MQTT ONLINE is the
         * signal to run the one-shot PTZ calibration. */
        (void)pt_ptz_session_request_boot_calibration();
        break;

    case PT_EVT_CLOUD_CONNECT_FAILED:
        LOGW("TODO cloud reconnect backoff while WORKING\r\n");
        break;

    case PT_EVT_CLOUD_DISCONNECTED:
        (void)pt_state_machine_start_cloud_connect();
        break;

    case PT_EVT_MONITOR_MOTION_DETECTED:
        (void)pt_state_machine_light_command(PT_CMD_LIGHT_SET_MOTION, 1);
        pt_record_service_set_motion(true);
        break;

    case PT_EVT_MONITOR_MOTION_CLEARED:
        (void)pt_state_machine_light_command(PT_CMD_LIGHT_SET_MOTION, 0);
        pt_record_service_set_motion(false);
        break;

    case PT_EVT_RECORD_REEVALUATE:
        if (pt_record_service_reevaluate() != BK_OK) {
            LOGW("record reevaluate did not start/continue recording\r\n");
        }
        break;

    default:
        LOGW("ignore %s in WORKING\r\n",
             pt_state_machine_event_name(event->id));
        break;
    }
}

static void pt_state_machine_handle_error(const pt_event_t *event)
{
    switch (event->id) {
    case PT_EVT_PROVISION_START:
        pt_state_machine_set_state(PT_STATE_UNPROVISIONED);
        LOGI("TODO BLE provisioning start\r\n");
        (void)pt_state_machine_start_qr_provision();
        break;

    case PT_EVT_REGISTER_STATUS:
        pt_state_machine_handle_register_status_event(event);
        break;

    default:
        LOGW("ignore %s in ERROR\r\n",
             pt_state_machine_event_name(event->id));
        break;
    }
}

static void pt_state_machine_handle_event(pt_event_t *event)
{
    if (event == NULL) {
        return;
    }

    LOGI("event: %s state=%s result=%d\r\n",
         pt_state_machine_event_name(event->id),
         pt_state_machine_state_name(s_pt_state_machine.state),
         event->result);

    if (pt_state_machine_handle_common_event(event)) {
        return;
    }

    switch (s_pt_state_machine.state) {
    case PT_STATE_BOOTING:
        pt_state_machine_handle_booting(event);
        break;

    case PT_STATE_UNPROVISIONED:
        pt_state_machine_handle_unprovisioned(event);
        break;

    case PT_STATE_WORKING:
        pt_state_machine_handle_working(event);
        break;

    case PT_STATE_ERROR:
        pt_state_machine_handle_error(event);
        break;

    default:
        LOGW("invalid state=%d for event=%d\r\n",
             s_pt_state_machine.state, event->id);
        break;
    }
}

static void pt_state_machine_task(void *arg)
{
    (void)arg;
    pt_event_t *event;

    while (true) {
        event = NULL;
        if (rtos_pop_from_queue(&s_pt_state_machine.queue,
                                &event,
                                BEKEN_WAIT_FOREVER) != BK_OK) {
            continue;
        }

        if (event == NULL) {
            continue;
        }
        if (event->id == PT_EVT_EXIT) {
            pt_state_machine_free_event(event);
            break;
        }
        pt_state_machine_handle_event(event);
        pt_state_machine_free_event(event);
    }

    s_pt_state_machine.started = false;
    s_pt_state_machine.thread = NULL;
    rtos_delete_thread(NULL);
}

static void pt_state_machine_play_prompt(prompt_tone_id_t tone)
{
    bk_err_t ret = prompt_tone_play(tone);

    if (ret != BK_OK) {
        LOGW("play prompt tone %s failed: %d\r\n",
             prompt_tone_name(tone), ret);
    }
}

static void pt_state_machine_cloud_event_cb(device_cloud_event_t event,
                                            const device_cloud_event_data_t *data,
                                            void *user_data)
{
    pt_event_id_t state_event = PT_EVT_MAX;
    int result = data ? data->result : BK_OK;

    (void)user_data;

    switch (event) {
    case DEVICE_CLOUD_EVENT_BINDING_RESULT:
        state_event = PT_EVT_CLOUD_PROVISION_BINDING_RESULT;
        break;

    case DEVICE_CLOUD_EVENT_WIFI_READY:
        pt_state_machine_play_prompt(PROMPT_TONE_BEEP);
        state_event = PT_EVT_WIFI_READY;
        break;

    case DEVICE_CLOUD_EVENT_WIFI_LOST:
        state_event = PT_EVT_WIFI_LOST;
        break;

    case DEVICE_CLOUD_EVENT_WIFI_CONNECT_FAILED:
        state_event = PT_EVT_WIFI_CONNECT_FAILED;
        break;

    case DEVICE_CLOUD_EVENT_ONLINE:
        pt_state_machine_play_prompt(PROMPT_TONE_TONE2);
        state_event = PT_EVT_CLOUD_CONNECTED;
        break;

    case DEVICE_CLOUD_EVENT_DISCONNECTED:
        state_event = PT_EVT_CLOUD_DISCONNECTED;
        break;

    case DEVICE_CLOUD_EVENT_ERROR:
        state_event = PT_EVT_CLOUD_CONNECT_FAILED;
        break;

    default:
        return;
    }

    if (pt_state_machine_post_event(state_event, result, NULL, 0) != BK_OK) {
        LOGW("post device_cloud event %s failed\r\n",
             pt_state_machine_event_name(state_event));
    }
}

bk_err_t pt_state_machine_init(void)
{
    bk_err_t ret;

    if (s_pt_state_machine.initialized) {
        return BK_OK;
    }

    os_memset(&s_pt_state_machine, 0, sizeof(s_pt_state_machine));
    s_pt_state_machine.state = PT_STATE_BOOTING;

    ret = rtos_init_queue(&s_pt_state_machine.queue,
                          "pt_state_queue",
                          sizeof(pt_event_t *),
                          PT_STATE_MACHINE_QUEUE_DEPTH);
    if (ret != BK_OK) {
        LOGE("init queue failed: %d\r\n", ret);
        return ret;
    }

    /* Load the config before cloud and hardware init, so both can already read
     * the user settings when they start up */
    (void)pt_settings_init();
    (void)audio_output_set_volume(pt_settings_get_u8(PT_SLOT_SPEAKER_VOLUME));
    pt_state_store_init();

    ret = pt_privacy_service_init();
    if (ret != BK_OK) {
        LOGE("privacy init failed: %d\r\n", ret);
        goto fail_queue;
    }

    ret = device_cloud_init();
    if (ret != BK_OK) {
        LOGE("cloud init failed: %d\r\n", ret);
        goto fail_queue;
    }
    (void)device_cloud_register_event_cb(pt_state_machine_cloud_event_cb,
                                         NULL);

    ret = pt_hardware_service_init();
    if (ret != BK_OK) {
        LOGE("hardware init failed: %d\r\n", ret);
        goto fail_cloud;
    }

    ret = pt_monitor_service_init();
    if (ret != BK_OK) {
        LOGE("monitor init failed: %d\r\n", ret);
        goto fail_hardware;
    }

    ret = pt_sound_service_init();
    if (ret != BK_OK) {
        LOGE("sound service init failed: %d\r\n", ret);
        goto fail_monitor;
    }

    ret = pt_qr_provision_service_init();
    if (ret != BK_OK) {
        LOGE("qr provision init failed: %d\r\n", ret);
        goto fail_sound;
    }

    ret = pt_record_service_init();
    if (ret != BK_OK) {
        LOGE("record service init failed: %d\r\n", ret);
        goto fail_qr;
    }

    s_pt_state_machine.initialized = true;
    return BK_OK;

fail_qr:
    (void)pt_qr_provision_service_deinit();
fail_sound:
    pt_sound_service_deinit();
fail_monitor:
    (void)pt_monitor_service_deinit();
fail_hardware:
    (void)pt_hardware_service_deinit();
fail_cloud:
    (void)device_cloud_register_event_cb(NULL, NULL);
    (void)device_cloud_deinit();
fail_queue:
    if (s_pt_state_machine.queue != NULL) {
        (void)rtos_deinit_queue(&s_pt_state_machine.queue);
    }
    os_memset(&s_pt_state_machine, 0, sizeof(s_pt_state_machine));
    s_pt_state_machine.state = PT_STATE_BOOTING;
    return ret;
}

bk_err_t pt_state_machine_start(void)
{
    bk_err_t ret;

    if (!s_pt_state_machine.initialized) {
        return BK_ERR_STATE;
    }
    if (s_pt_state_machine.started) {
        return BK_OK;
    }

    ret = rtos_create_thread(&s_pt_state_machine.thread,
                             BEKEN_DEFAULT_WORKER_PRIORITY,
                             "pt_state",
                             (beken_thread_function_t)pt_state_machine_task,
                             PT_STATE_MACHINE_TASK_STACK,
                             NULL);
    if (ret != BK_OK) {
        s_pt_state_machine.thread = NULL;
        LOGE("create task failed: %d\r\n", ret);
        return ret;
    }

    s_pt_state_machine.started = true;
    return BK_OK;
}

bk_err_t pt_state_machine_deinit(void)
{
    if (!s_pt_state_machine.initialized) {
        return BK_OK;
    }

    if (s_pt_state_machine.started) {
        (void)pt_state_machine_post_simple_event(PT_EVT_EXIT);
        for (int i = 0; i < 20 && s_pt_state_machine.started; i++) {
            rtos_delay_milliseconds(50);
        }
    }

    if (s_pt_state_machine.state == PT_STATE_WORKING ||
        smart_ipc_h264_is_ready()) {
        pt_state_machine_stop_monitoring();
    }
    (void)pt_record_service_deinit();
    (void)pt_monitor_service_deinit();
    (void)pt_qr_provision_service_deinit();
    pt_sound_service_deinit();
    pt_light_service_set_transition_callback(NULL, NULL);
    (void)pt_light_service_deinit();
    (void)pt_hardware_service_deinit();
    (void)device_cloud_deinit();
    if (s_pt_state_machine.queue) {
        (void)rtos_deinit_queue(&s_pt_state_machine.queue);
    }

    os_memset(&s_pt_state_machine, 0, sizeof(s_pt_state_machine));
    s_pt_state_machine.state = PT_STATE_BOOTING;
    return BK_OK;
}

bk_err_t pt_state_machine_post_event(pt_event_id_t id,
                                     int result,
                                     void *data,
                                     uint32_t data_len)
{
    pt_event_t *event;
    bool data_external;
    bk_err_t ret;

    if (!s_pt_state_machine.initialized || s_pt_state_machine.queue == NULL) {
        return BK_ERR_STATE;
    }
    if (id >= PT_EVT_MAX) {
        return BK_ERR_PARAM;
    }
    if ((data == NULL && data_len != 0) ||
        (data != NULL && data_len == 0)) {
        return BK_ERR_PARAM;
    }
    if (data != NULL && data_len == UINT32_MAX) {
        return BK_ERR_PARAM;
    }

    event = (pt_event_t *)os_malloc(sizeof(*event));
    if (event == NULL) {
        return BK_ERR_NO_MEM;
    }
    os_memset(event, 0, sizeof(*event));
    event->id = id;
    event->result = result;

    data_external = pt_state_machine_event_data_is_external(id);
    if (data != NULL) {
        event->data_len = data_len;
        if (data_external) {
            event->data = data;
        } else {
            event->data = os_malloc(data_len + 1);
            if (event->data == NULL) {
                os_free(event);
                return BK_ERR_NO_MEM;
            }
            os_memset(event->data, 0, data_len + 1);
            os_memcpy(event->data, data, data_len);
        }
    }

    ret = rtos_push_to_queue(&s_pt_state_machine.queue,
                             (void *)&event,
                             BEKEN_NO_WAIT);
    if (ret != BK_OK) {
        if (event->data != NULL && !data_external) {
            os_memset(event->data, 0, event->data_len);
            os_free(event->data);
        }
        os_free(event);
    }
    return ret;
}

bk_err_t pt_state_machine_post_simple_event(pt_event_id_t id)
{
    return pt_state_machine_post_event(id, BK_OK, NULL, 0);
}

pt_state_t pt_state_machine_get_state(void)
{
    return s_pt_state_machine.state;
}
