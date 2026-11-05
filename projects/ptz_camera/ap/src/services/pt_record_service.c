#include "pt_record_service.h"

#include <string.h>
#include <sys/time.h>

#include <components/log.h>
#include <driver/aon_rtc.h>
#include <os/mem.h>
#include <os/os.h>

#include "app_camera.h"
#include "bk_video_recorder_ctlr.h"
#include "h264_stream_hub.h"
#include "pt_sd_storage_service.h"
#include "pt_state_machine.h"
#include "pt_state_types.h"

#define TAG "pt_record"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define PT_RECORD_FPS                  20U
#define PT_RECORD_PRE_ROLL_MS          2000ULL
#define PT_RECORD_SEGMENT_MS           (600U * 1000U)
#define PT_RECORD_RTC_RETRY_MS         10000U
#define PT_RECORD_MIN_VALID_UTC        1704067200LL

typedef struct {
    bool initialized;
    bool working;
    bool source_ready;
    bool wifi_ready_seen;
    bool time_ready_latched;
    bool motion_active;
    bool recording;
    bool mode_changed;
    volatile bool segment_due;
    ipc_record_mode_t mode;
    ipc_record_mode_t active_mode;
    uint64_t motion_start_aon_ms;
    uint64_t record_start_aon_ms;
    uint64_t utc_start;
    uint32_t event_group_id;
    char part_path[PT_RECORD_MAX_PATH];
    char final_path[PT_RECORD_MAX_PATH];
    beken_mutex_t lock;
    beken2_timer_t rtc_timer;
    beken2_timer_t segment_timer;
    bool rtc_timer_initialized;
    bool segment_timer_initialized;
    h264_stream_hub_reader_t reader;
    h264_stream_hub_frame_t acquired;
    bk_video_recorder_handle_t recorder;
} pt_record_ctx_t;

static pt_record_ctx_t s_record;

avdk_err_t bk_video_recorder_new(bk_video_recorder_handle_t *handle,
                                 bk_video_recorder_config_t *config);
avdk_err_t bk_video_recorder_open(bk_video_recorder_handle_t handler);
avdk_err_t bk_video_recorder_start(bk_video_recorder_handle_t handler,
                                   char *file_path,
                                   uint32_t record_type);
avdk_err_t bk_video_recorder_stop(bk_video_recorder_handle_t handler);
avdk_err_t bk_video_recorder_close(bk_video_recorder_handle_t handler);
avdk_err_t bk_video_recorder_delete(bk_video_recorder_handle_t handler);

static void pt_record_post_reevaluate(void)
{
    (void)pt_state_machine_post_simple_event(PT_EVT_RECORD_REEVALUATE);
}

static bool pt_record_rtc_is_valid(void)
{
    struct timeval tv = {0};
    int64_t utc;

    if (bk_rtc_gettimeofday(&tv, NULL) != BK_OK) {
        return false;
    }
    utc = (int64_t)tv.tv_sec -
          (int64_t)CONFIG_RTC_NTP_TIMEZONE * 3600LL;
    return utc >= PT_RECORD_MIN_VALID_UTC;
}

static void pt_record_rtc_timer_cb(void *larg, void *rarg)
{
    (void)larg;
    (void)rarg;
    pt_record_post_reevaluate();
}

static void pt_record_segment_timer_cb(void *larg, void *rarg)
{
    (void)larg;
    (void)rarg;
    s_record.segment_due = true;
    pt_record_post_reevaluate();
}

static void pt_record_start_rtc_timer_locked(void)
{
    bk_err_t ret;

    if (s_record.time_ready_latched ||
        (s_record.rtc_timer_initialized &&
         rtos_is_oneshot_timer_running(&s_record.rtc_timer))) {
        return;
    }
    if (s_record.rtc_timer_initialized) {
        ret = rtos_oneshot_reload_timer_ex(
            &s_record.rtc_timer, PT_RECORD_RTC_RETRY_MS,
            pt_record_rtc_timer_cb, NULL, NULL);
    } else {
        ret = rtos_init_oneshot_timer(
            &s_record.rtc_timer, PT_RECORD_RTC_RETRY_MS,
            pt_record_rtc_timer_cb, NULL, NULL);
        if (ret == BK_OK) {
            s_record.rtc_timer_initialized = true;
            ret = rtos_start_oneshot_timer(&s_record.rtc_timer);
        }
    }
    if (ret != BK_OK) {
        LOGW("start RTC retry timer failed: %d\n", ret);
    }
}

static bk_err_t pt_record_start_segment_timer_locked(void)
{
    bk_err_t ret;

    if (s_record.segment_timer_initialized) {
        ret = rtos_oneshot_reload_timer_ex(
            &s_record.segment_timer, PT_RECORD_SEGMENT_MS,
            pt_record_segment_timer_cb, NULL, NULL);
    } else {
        ret = rtos_init_oneshot_timer(
            &s_record.segment_timer, PT_RECORD_SEGMENT_MS,
            pt_record_segment_timer_cb, NULL, NULL);
        if (ret == BK_OK) {
            s_record.segment_timer_initialized = true;
            ret = rtos_start_oneshot_timer(&s_record.segment_timer);
        }
    }
    return ret;
}

static int pt_record_get_frame_cb(void *user_data,
                                  video_recorder_frame_data_t *frame_data)
{
    bk_err_t ret;

    (void)user_data;
    if (frame_data == NULL || s_record.reader == NULL) {
        return -1;
    }
    ret = h264_stream_hub_reader_acquire(
        s_record.reader, &s_record.acquired, 50U);
    if (ret == H264_STREAM_HUB_ERR_OVERRUN) {
        /* 慢消费者可能挤占 Hub 容量，使本 Reader 出现序号空洞。这不代表
         * 录制源失效：重新对齐到最近 IDR 并在同一段内继续，而不是终止
         * 并丢弃整段录像（最坏只丢失空洞期间的若干帧）。 */
        static uint64_t last_log_ms;
        uint64_t now_ms = bk_aon_rtc_get_ms();

        (void)h264_stream_hub_reader_seek_latest_idr(s_record.reader);
        if (now_ms - last_log_ms >= 1000U) {
            last_log_ms = now_ms;
            LOGW("overrun, resync to latest IDR\n");
        }
        return -1;
    }
    if (ret != BK_OK) {
        return -1;
    }

    frame_data->data = (uint8_t *)s_record.acquired.data;
    frame_data->length = s_record.acquired.length;
    frame_data->frame_buffer = &s_record.acquired;
    frame_data->is_key_frame = s_record.acquired.is_idr ? 1U : 0U;
    return 0;
}

static void pt_record_release_frame_cb(
    void *user_data, video_recorder_frame_data_t *frame_data)
{
    (void)user_data;
    if (frame_data == NULL || s_record.reader == NULL) {
        return;
    }
    h264_stream_hub_reader_release(s_record.reader, &s_record.acquired);
    os_memset(frame_data, 0, sizeof(*frame_data));
}

static bk_err_t pt_record_ensure_recorder_locked(void)
{
    bk_video_recorder_config_t config = {0};
    camera_board_config_t *camera_config;
    avdk_err_t ret;

    if (s_record.recorder != NULL) {
        return BK_OK;
    }
    camera_config = app_camera_board_config_get();
    if (camera_config == NULL) {
        return BK_ERR_STATE;
    }

    config.record_type = VIDEO_RECORDER_TYPE_MP4;
    config.record_format = VIDEO_RECORDER_FORMAT_H264;
    config.record_framerate = PT_RECORD_FPS;
    config.video_width = camera_config->isp.mp_width;
    config.video_height = camera_config->isp.mp_height;
    config.audio_channels = 0U;
    config.get_frame_cb = pt_record_get_frame_cb;
    config.release_frame_cb = pt_record_release_frame_cb;
    ret = bk_video_recorder_new(&s_record.recorder, &config);
    if (ret != AVDK_ERR_OK) {
        s_record.recorder = NULL;
        return BK_FAIL;
    }
    ret = bk_video_recorder_open(s_record.recorder);
    if (ret != AVDK_ERR_OK) {
        (void)bk_video_recorder_delete(s_record.recorder);
        s_record.recorder = NULL;
        return BK_FAIL;
    }
    return BK_OK;
}

static void pt_record_stop_timers_locked(void)
{
    if (s_record.segment_timer_initialized &&
        rtos_is_oneshot_timer_running(&s_record.segment_timer)) {
        (void)rtos_stop_oneshot_timer(&s_record.segment_timer);
    }
}

static bk_err_t pt_record_stop_locked(bool finalize)
{
    uint32_t duration_ms;
    avdk_err_t recorder_ret = AVDK_ERR_OK;
    bk_err_t ret = BK_OK;

    if (!s_record.recording) {
        return BK_OK;
    }
    pt_record_stop_timers_locked();
    recorder_ret = bk_video_recorder_stop(s_record.recorder);
    if (s_record.reader != NULL) {
        h264_stream_hub_reader_close(s_record.reader);
        s_record.reader = NULL;
    }
    duration_ms = (uint32_t)(bk_aon_rtc_get_ms() -
                             s_record.record_start_aon_ms);
    if (finalize && recorder_ret == AVDK_ERR_OK &&
        pt_sd_storage_is_ready()) {
        ret = pt_sd_storage_finalize_record(
            s_record.part_path, s_record.final_path,
            s_record.active_mode == IPC_RECORD_MODE_CONTINUOUS ?
                PT_RECORD_FILE_CONTINUOUS : PT_RECORD_FILE_EVENT,
            s_record.utc_start, duration_ms,
            s_record.active_mode == IPC_RECORD_MODE_EVENT ?
                s_record.event_group_id : 0U);
    } else {
        pt_sd_storage_abort_record(s_record.part_path);
        if (recorder_ret != AVDK_ERR_OK) {
            ret = BK_FAIL;
        }
    }
    LOGI("record stopped finalize=%u recorder_ret=%d sd_ready=%u duration=%ums ret=%d path=%s\n",
         finalize, (int)recorder_ret, pt_sd_storage_is_ready(),
         (unsigned int)duration_ms, (int)ret, s_record.part_path);
    s_record.recording = false;
    s_record.segment_due = false;
    s_record.part_path[0] = '\0';
    s_record.final_path[0] = '\0';
    return ret;
}

static bk_err_t pt_record_start_locked(void)
{
    pt_record_file_mode_t file_mode;
    uint64_t seek_time;
    bk_err_t ret;
    avdk_err_t recorder_ret;

    file_mode = s_record.mode == IPC_RECORD_MODE_CONTINUOUS ?
                    PT_RECORD_FILE_CONTINUOUS : PT_RECORD_FILE_EVENT;
    ret = pt_sd_storage_ensure_record_space();
    if (ret != BK_OK) {
        return ret;
    }
    ret = pt_sd_storage_make_record_path(
        file_mode,
        s_record.part_path, sizeof(s_record.part_path),
        s_record.final_path, sizeof(s_record.final_path),
        &s_record.utc_start);
    if (ret != BK_OK) {
        return ret;
    }
    ret = h264_stream_hub_reader_open(&s_record.reader);
    if (ret != BK_OK) {
        return ret;
    }
    if (s_record.mode == IPC_RECORD_MODE_EVENT) {
        seek_time = s_record.motion_start_aon_ms > PT_RECORD_PRE_ROLL_MS ?
                        s_record.motion_start_aon_ms -
                            PT_RECORD_PRE_ROLL_MS : 0U;
        ret = h264_stream_hub_reader_seek_idr_before(
            s_record.reader, seek_time);
        if (ret != BK_OK) {
            (void)h264_stream_hub_reader_seek_latest_idr(s_record.reader);
        }
    } else {
        (void)h264_stream_hub_reader_seek_latest_idr(s_record.reader);
    }

    ret = pt_record_ensure_recorder_locked();
    if (ret != BK_OK) {
        h264_stream_hub_reader_close(s_record.reader);
        s_record.reader = NULL;
        return ret;
    }
    recorder_ret = bk_video_recorder_start(
        s_record.recorder, s_record.part_path, VIDEO_RECORDER_TYPE_MP4);
    if (recorder_ret != AVDK_ERR_OK) {
        h264_stream_hub_reader_close(s_record.reader);
        s_record.reader = NULL;
        pt_sd_storage_abort_record(s_record.part_path);
        return BK_FAIL;
    }

    s_record.recording = true;
    s_record.active_mode = s_record.mode;
    s_record.record_start_aon_ms = bk_aon_rtc_get_ms();
    s_record.segment_due = false;
    ret = pt_record_start_segment_timer_locked();
    if (ret != BK_OK) {
        (void)pt_record_stop_locked(true);
        return ret;
    }
    LOGI("record started: %s\n", s_record.part_path);
    return BK_OK;
}

static void pt_record_storage_status_cb(pt_sd_status_t status, void *user_data)
{
    (void)user_data;
    if (!s_record.initialized) {
        return;
    }
    if (status != PT_SD_STATUS_READY) {
        if (rtos_lock_mutex(&s_record.lock) == BK_OK) {
            (void)pt_record_stop_locked(false);
            (void)rtos_unlock_mutex(&s_record.lock);
        }
    }
    pt_record_post_reevaluate();
}

bk_err_t pt_record_service_init(void)
{
    bk_err_t ret;

    if (s_record.initialized) {
        return BK_OK;
    }
    os_memset(&s_record, 0, sizeof(s_record));
    s_record.mode = IPC_RECORD_MODE_EVENT;
    ret = rtos_init_mutex(&s_record.lock);
    if (ret != BK_OK) {
        return ret;
    }
    s_record.initialized = true;
    ret = pt_sd_storage_service_init();
    if (ret != BK_OK) {
        (void)pt_record_service_deinit();
        return ret;
    }
    pt_sd_storage_register_callback(pt_record_storage_status_cb, NULL);
    return BK_OK;
}

bk_err_t pt_record_service_deinit(void)
{
    if (!s_record.initialized) {
        return BK_OK;
    }
    pt_sd_storage_register_callback(NULL, NULL);
    if (rtos_lock_mutex(&s_record.lock) == BK_OK) {
        (void)pt_record_stop_locked(false);
        if (s_record.rtc_timer_initialized) {
            if (rtos_is_oneshot_timer_running(&s_record.rtc_timer)) {
                (void)rtos_stop_oneshot_timer(&s_record.rtc_timer);
            }
            (void)rtos_deinit_oneshot_timer(&s_record.rtc_timer);
        }
        if (s_record.segment_timer_initialized) {
            if (rtos_is_oneshot_timer_running(&s_record.segment_timer)) {
                (void)rtos_stop_oneshot_timer(&s_record.segment_timer);
            }
            (void)rtos_deinit_oneshot_timer(&s_record.segment_timer);
        }
        if (s_record.recorder != NULL) {
            (void)bk_video_recorder_close(s_record.recorder);
            (void)bk_video_recorder_delete(s_record.recorder);
            s_record.recorder = NULL;
        }
        (void)rtos_unlock_mutex(&s_record.lock);
    }
    (void)pt_sd_storage_service_deinit();
    (void)rtos_deinit_mutex(&s_record.lock);
    os_memset(&s_record, 0, sizeof(s_record));
    return BK_OK;
}

void pt_record_service_set_working(bool working)
{
    if (s_record.initialized &&
        rtos_lock_mutex(&s_record.lock) == BK_OK) {
        s_record.working = working;
        if (!working) {
            (void)pt_record_stop_locked(true);
        }
        (void)rtos_unlock_mutex(&s_record.lock);
    }
}

void pt_record_service_set_source_ready(bool ready)
{
    if (s_record.initialized &&
        rtos_lock_mutex(&s_record.lock) == BK_OK) {
        s_record.source_ready = ready;
        if (!ready) {
            (void)pt_record_stop_locked(true);
        }
        (void)rtos_unlock_mutex(&s_record.lock);
    }
}

void pt_record_service_set_wifi_ready(void)
{
    if (s_record.initialized &&
        rtos_lock_mutex(&s_record.lock) == BK_OK) {
        s_record.wifi_ready_seen = true;
        (void)rtos_unlock_mutex(&s_record.lock);
    }
    pt_record_post_reevaluate();
}

void pt_record_service_set_motion(bool active)
{
    if (s_record.initialized &&
        rtos_lock_mutex(&s_record.lock) == BK_OK) {
        if (active && !s_record.motion_active) {
            s_record.motion_start_aon_ms = bk_aon_rtc_get_ms();
            s_record.event_group_id++;
            if (s_record.event_group_id == 0U) {
                s_record.event_group_id++;
            }
        }
        s_record.motion_active = active;
        (void)rtos_unlock_mutex(&s_record.lock);
    }
    pt_record_post_reevaluate();
}

void pt_record_service_request_reevaluate(void)
{
    pt_record_post_reevaluate();
}

bk_err_t pt_record_service_reevaluate(void)
{
    bool should_record;
    bool restart;
    bk_err_t ret = BK_OK;

    if (!s_record.initialized ||
        rtos_lock_mutex(&s_record.lock) != BK_OK) {
        return BK_ERR_STATE;
    }
    if (s_record.wifi_ready_seen && !s_record.time_ready_latched) {
        if (pt_record_rtc_is_valid()) {
            s_record.time_ready_latched = true;
            LOGI("RTC gate ready\n");
        } else {
            pt_record_start_rtc_timer_locked();
        }
    }
    should_record =
        s_record.working &&
        s_record.source_ready &&
        pt_sd_storage_is_ready() &&
        s_record.time_ready_latched &&
        (s_record.mode == IPC_RECORD_MODE_CONTINUOUS ||
         s_record.motion_active);
    restart = s_record.recording &&
              (s_record.segment_due || s_record.mode_changed);
    if ((!should_record || restart) && s_record.recording) {
        ret = pt_record_stop_locked(pt_sd_storage_is_ready());
    }
    s_record.mode_changed = false;
    if (should_record && !s_record.recording) {
        ret = pt_record_start_locked();
    }
    (void)rtos_unlock_mutex(&s_record.lock);
    return ret;
}

bk_err_t pt_record_service_stop(void)
{
    bk_err_t ret;

    if (!s_record.initialized ||
        rtos_lock_mutex(&s_record.lock) != BK_OK) {
        return BK_ERR_STATE;
    }
    ret = pt_record_stop_locked(true);
    (void)rtos_unlock_mutex(&s_record.lock);
    return ret;
}

ipc_device_ctrl_status_t pt_record_service_get_mode(ipc_record_mode_t *mode)
{
    if (mode == NULL || !s_record.initialized) {
        return IPC_DEVICE_CTRL_NOT_READY;
    }
    if (rtos_lock_mutex(&s_record.lock) != BK_OK) {
        return IPC_DEVICE_CTRL_BUSY;
    }
    *mode = s_record.mode;
    (void)rtos_unlock_mutex(&s_record.lock);
    return IPC_DEVICE_CTRL_OK;
}

ipc_device_ctrl_status_t pt_record_service_set_mode(
    ipc_record_mode_t mode, ipc_record_mode_t *final_mode)
{
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_OK;

    if (final_mode == NULL || !s_record.initialized) {
        return IPC_DEVICE_CTRL_NOT_READY;
    }
    if (mode != IPC_RECORD_MODE_EVENT &&
        mode != IPC_RECORD_MODE_CONTINUOUS) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    if (rtos_lock_mutex(&s_record.lock) != BK_OK) {
        return IPC_DEVICE_CTRL_BUSY;
    }
    if (s_record.mode == mode) {
        status = IPC_DEVICE_CTRL_ALREADY;
    } else {
        s_record.mode = mode;
        s_record.mode_changed = true;
    }
    *final_mode = s_record.mode;
    (void)rtos_unlock_mutex(&s_record.lock);
    pt_record_post_reevaluate();
    return status;
}
