#include "pt_record_service.h"

#include <string.h>
#include <sys/time.h>

#include <components/log.h>
#include <driver/aon_rtc.h>
#include <os/mem.h>
#include <os/os.h>

#include "app_camera.h"
#include "audio_stream_hub.h"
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
/* 距零点不足该值时不再新开段，避免产生跨天的极短片段。 */
#define PT_RECORD_MIN_SEG_MS           2000U
#define PT_RECORD_DAY_MS               (86400ULL * 1000ULL)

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
    /* 严格不跨天：本段所属本地日的 aon 区间 [day_start, day_end)。 */
    uint32_t utc_day;
    uint64_t day_start_aon_ms;
    uint64_t day_end_aon_ms;
    /* 实际写入的首/末帧（用于回填索引 utc 与内容时长）。 */
    bool first_frame_written;
    uint64_t first_frame_aon_ms;
    uint64_t last_frame_aon_ms;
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
    /* Audio is aligned to the first video frame actually written. */
    audio_stream_hub_reader_t audio_reader;
    bool video_t0_valid;
    bool audio_synced;
    uint64_t video_t0_ms;
    uint8_t audio_buf[AUDIO_STREAM_HUB_CHUNK_MAX];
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

/* 距本段所属本地日结束（下一个零点）的毫秒数，基于段启动时抓取的 RTC。 */
static uint32_t pt_record_ms_to_midnight_locked(void)
{
    uint64_t in_day_ms = (s_record.utc_start % 86400ULL) * 1000ULL;

    if (in_day_ms >= PT_RECORD_DAY_MS) {
        return (uint32_t)PT_RECORD_DAY_MS;
    }
    return (uint32_t)(PT_RECORD_DAY_MS - in_day_ms);
}

/* 段定时器同时承担零点切段：取常规段长与距零点时间的较小者。 */
static uint32_t pt_record_segment_delay_locked(void)
{
    uint32_t to_midnight = pt_record_ms_to_midnight_locked();

    return (to_midnight < PT_RECORD_SEGMENT_MS) ?
               to_midnight : PT_RECORD_SEGMENT_MS;
}

static bk_err_t pt_record_start_segment_timer_locked(uint32_t delay_ms)
{
    bk_err_t ret;

    if (delay_ms == 0U) {
        delay_ms = PT_RECORD_SEGMENT_MS;
    }
    if (s_record.segment_timer_initialized) {
        ret = rtos_oneshot_reload_timer_ex(
            &s_record.segment_timer, delay_ms,
            pt_record_segment_timer_cb, NULL, NULL);
    } else {
        ret = rtos_init_oneshot_timer(
            &s_record.segment_timer, delay_ms,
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
    uint64_t aon_ms;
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

    aon_ms = s_record.acquired.aon_timestamp_ms;
    /* 严格不跨天：本段所属本地日区间之外的帧一律丢弃。事件 pre-roll 在
     * 零点附近 seek 到零点前 IDR 时也在此滤掉，等零点后首个 IDR，最坏只
     * 留 ≤1 GOP 空档。丢弃前必须 release，否则 Hub 槽位泄漏。 */
    if (aon_ms < s_record.day_start_aon_ms ||
        aon_ms >= s_record.day_end_aon_ms) {
        h264_stream_hub_reader_release(s_record.reader, &s_record.acquired);
        return -1;
    }
    /* 每段必须从 IDR 开始写入。 */
    if (!s_record.first_frame_written && !s_record.acquired.is_idr) {
        h264_stream_hub_reader_release(s_record.reader, &s_record.acquired);
        return -1;
    }

    frame_data->data = (uint8_t *)s_record.acquired.data;
    frame_data->length = s_record.acquired.length;
    frame_data->frame_buffer = &s_record.acquired;
    frame_data->is_key_frame = s_record.acquired.is_idr ? 1U : 0U;
    /* 音轨对齐到实际写入的首帧，pre-roll 场景下自动跟随前移。 */
    if (!s_record.first_frame_written) {
        s_record.first_frame_written = true;
        s_record.first_frame_aon_ms = aon_ms;
        s_record.video_t0_ms = aon_ms;
        s_record.video_t0_valid = true;
    }
    s_record.last_frame_aon_ms = aon_ms;
    return 0;
}

static int pt_record_get_audio_cb(void *user_data,
                                  video_recorder_audio_data_t *audio_data)
{
    uint32_t length = 0U;
    bk_err_t ret;

    (void)user_data;
    if (audio_data == NULL || s_record.audio_reader == NULL ||
        !s_record.video_t0_valid) {
        return -1;
    }
    if (!s_record.audio_synced) {
        (void)audio_stream_hub_reader_seek(
            s_record.audio_reader, s_record.video_t0_ms);
        s_record.audio_synced = true;
    }
    ret = audio_stream_hub_reader_read(
        s_record.audio_reader, s_record.audio_buf,
        (uint32_t)sizeof(s_record.audio_buf), &length);
    if (ret != BK_OK || length == 0U) {
        return -1;
    }
    audio_data->data = s_record.audio_buf;
    audio_data->length = length;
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
    config.audio_channels = 1U;
    config.audio_rate = 16000U;
    config.audio_bits = 16U;
    config.audio_format = VIDEO_RECORDER_AUDIO_FORMAT_PCM;
    config.get_frame_cb = pt_record_get_frame_cb;
    config.get_audio_cb = pt_record_get_audio_cb;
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

static void pt_record_close_readers_locked(void)
{
    if (s_record.reader != NULL) {
        h264_stream_hub_reader_close(s_record.reader);
        s_record.reader = NULL;
    }
    if (s_record.audio_reader != NULL) {
        audio_stream_hub_reader_close(s_record.audio_reader);
        s_record.audio_reader = NULL;
    }
    s_record.video_t0_valid = false;
    s_record.audio_synced = false;
}

/*
 * 索引口径：utc 回填到实际写入首帧的墙钟秒（事件 pre-roll 会前移），
 * duration 取首帧到末帧的内容时长；没有写入任何帧时退回段启动时间与
 * 实际耗时。
 */
static void pt_record_index_span_locked(uint64_t *utc_index,
                                        uint32_t *duration_ms)
{
    if (s_record.first_frame_written) {
        int64_t delta = (int64_t)s_record.first_frame_aon_ms -
                        (int64_t)s_record.record_start_aon_ms;
        int64_t span = (int64_t)s_record.last_frame_aon_ms -
                       (int64_t)s_record.first_frame_aon_ms;

        *utc_index = (uint64_t)((int64_t)s_record.utc_start + delta / 1000);
        *duration_ms = (span > 0) ? (uint32_t)span : 0U;
    } else {
        *utc_index = s_record.utc_start;
        *duration_ms = (uint32_t)(bk_aon_rtc_get_ms() -
                                  s_record.record_start_aon_ms);
    }
}

static bk_err_t pt_record_stop_locked(bool finalize)
{
    uint32_t duration_ms;
    uint64_t utc_index;
    avdk_err_t recorder_ret = AVDK_ERR_OK;
    bk_err_t ret = BK_OK;

    if (!s_record.recording) {
        return BK_OK;
    }
    pt_record_stop_timers_locked();
    recorder_ret = bk_video_recorder_stop(s_record.recorder);
    pt_record_close_readers_locked();
    pt_record_index_span_locked(&utc_index, &duration_ms);
    if (finalize && recorder_ret == AVDK_ERR_OK &&
        pt_sd_storage_is_ready()) {
        ret = pt_sd_storage_finalize_record(
            s_record.part_path, s_record.final_path,
            s_record.active_mode == IPC_RECORD_MODE_CONTINUOUS ?
                PT_RECORD_FILE_CONTINUOUS : PT_RECORD_FILE_EVENT,
            utc_index, duration_ms,
            s_record.active_mode == IPC_RECORD_MODE_EVENT ?
                s_record.event_group_id : 0U);
    } else {
        pt_sd_storage_abort_record(s_record.part_path);
        if (recorder_ret != AVDK_ERR_OK) {
            ret = BK_FAIL;
        }
    }
    LOGI("record stopped finalize=%u recorder_ret=%d sd_ready=%u frames=%u utc=%llu duration=%ums ret=%d path=%s\n",
         finalize, (int)recorder_ret, pt_sd_storage_is_ready(),
         s_record.first_frame_written ? 1U : 0U, (unsigned long long)utc_index,
         (unsigned int)duration_ms, (int)ret, s_record.part_path);
    s_record.recording = false;
    s_record.segment_due = false;
    s_record.first_frame_written = false;
    s_record.part_path[0] = '\0';
    s_record.final_path[0] = '\0';
    return ret;
}

/* 由段启动时的 RTC 与 aon 推算本段所属本地日的 aon 区间。 */
static void pt_record_setup_day_window_locked(void)
{
    uint64_t in_day_ms = (s_record.utc_start % 86400ULL) * 1000ULL;
    int64_t day_start = (int64_t)s_record.record_start_aon_ms -
                        (int64_t)in_day_ms;

    s_record.utc_day = (uint32_t)(s_record.utc_start / 86400ULL);
    s_record.day_start_aon_ms = (day_start > 0) ? (uint64_t)day_start : 0ULL;
    /* 日界用未钳制的 day_start 推算，开机不足一天时也不会把下一天帧算进来。 */
    s_record.day_end_aon_ms =
        (uint64_t)(day_start + (int64_t)PT_RECORD_DAY_MS);
}

static bk_err_t pt_record_start_locked(void)
{
    pt_record_file_mode_t file_mode;
    uint64_t seek_time;
    uint32_t to_midnight_ms;
    bk_err_t ret;
    avdk_err_t recorder_ret;

    file_mode = s_record.mode == IPC_RECORD_MODE_CONTINUOUS ?
                    PT_RECORD_FILE_CONTINUOUS : PT_RECORD_FILE_EVENT;
    ret = pt_sd_storage_ensure_record_space();
    if (ret != BK_OK) {
        return ret;
    }
    /* 先采样 aon 再读 RTC：推算出的日界只会偏早，绝不会把零点之后的帧
     * 算进前一天。 */
    s_record.record_start_aon_ms = bk_aon_rtc_get_ms();
    ret = pt_sd_storage_make_record_path(
        file_mode,
        s_record.part_path, sizeof(s_record.part_path),
        s_record.final_path, sizeof(s_record.final_path),
        &s_record.utc_start);
    if (ret != BK_OK) {
        return ret;
    }
    /* 距零点不足 2s 不新开段：推迟到过零点后再起，避免产生跨天的极短
     * 片段（也会让文件名落在旧日期目录里）。 */
    to_midnight_ms = pt_record_ms_to_midnight_locked();
    if (to_midnight_ms < PT_RECORD_MIN_SEG_MS) {
        LOGI("defer segment start: %ums to midnight\n",
             (unsigned int)to_midnight_ms);
        (void)pt_record_start_segment_timer_locked(to_midnight_ms + 200U);
        return BK_OK;
    }
    s_record.first_frame_written = false;
    s_record.first_frame_aon_ms = 0U;
    s_record.last_frame_aon_ms = 0U;
    pt_record_setup_day_window_locked();
    ret = h264_stream_hub_reader_open(&s_record.reader);
    if (ret != BK_OK) {
        return ret;
    }
    s_record.video_t0_valid = false;
    s_record.audio_synced = false;
    /* Audio is optional: a missing source must never block recording. */
    s_record.audio_reader = audio_stream_hub_reader_open();
    if (s_record.audio_reader == NULL) {
        LOGW("audio hub reader open failed, record video only\n");
    }
    if (s_record.mode == IPC_RECORD_MODE_EVENT) {
        seek_time = s_record.motion_start_aon_ms > PT_RECORD_PRE_ROLL_MS ?
                        s_record.motion_start_aon_ms -
                            PT_RECORD_PRE_ROLL_MS : 0U;
        /* pre-roll 钳到本日零点，绝不回读前一天内容。 */
        if (seek_time < s_record.day_start_aon_ms) {
            seek_time = s_record.day_start_aon_ms;
        }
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
        pt_record_close_readers_locked();
        return ret;
    }
    recorder_ret = bk_video_recorder_start(
        s_record.recorder, s_record.part_path, VIDEO_RECORDER_TYPE_MP4);
    if (recorder_ret != AVDK_ERR_OK) {
        pt_record_close_readers_locked();
        pt_sd_storage_abort_record(s_record.part_path);
        return BK_FAIL;
    }

    s_record.recording = true;
    s_record.active_mode = s_record.mode;
    s_record.segment_due = false;
    ret = pt_record_start_segment_timer_locked(
        pt_record_segment_delay_locked());
    if (ret != BK_OK) {
        (void)pt_record_stop_locked(true);
        return ret;
    }
    LOGI("record started: %s day=%u\n", s_record.part_path,
         (unsigned int)s_record.utc_day);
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
    /* 校时兜底：本地日已前进时立即切段，保证严格不跨天。只向前切，
     * 回拨不触发，避免反复重启。 */
    if (s_record.recording) {
        struct timeval tv = {0};

        if (bk_rtc_gettimeofday(&tv, NULL) == BK_OK &&
            (uint32_t)((uint64_t)tv.tv_sec / 86400ULL) > s_record.utc_day) {
            LOGI("day rollover detected, restart segment\n");
            restart = true;
        }
    }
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
