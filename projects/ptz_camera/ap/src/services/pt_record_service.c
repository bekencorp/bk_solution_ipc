#include "pt_record_service.h"

#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

#include <components/log.h>
#include <driver/aon_rtc.h>
#include <os/mem.h>
#include <os/os.h>

#include "aacenc_lib.h"
#include "app_camera.h"
#include "audio_stream_hub.h"
#include "bk_video_recorder_ctlr.h"
#include "h264_stream_hub.h"
#include "pt_settings.h"
#include "pt_sd_storage_service.h"
#include "pt_state_machine.h"
#include "pt_state_types.h"

#define TAG "pt_record"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define PT_RECORD_FPS                  20U
#define PT_RECORD_AAC_BITRATE          32000U
#define PT_RECORD_AAC_RATE             16000U
#define PT_RECORD_AAC_FRAME            1024U
#define PT_RECORD_AAC_IN_BYTES         (PT_RECORD_AAC_FRAME * 2U)
#define PT_RECORD_AAC_IN_MAX           (PT_RECORD_AAC_IN_BYTES + AUDIO_STREAM_HUB_CHUNK_MAX)
#define PT_RECORD_AAC_OUT_BYTES        2048U
#define PT_RECORD_PRE_ROLL_MS          2000ULL
#define PT_RECORD_SEGMENT_MS           (600U * 1000U)
#define PT_RECORD_RTC_RETRY_MS         10000U
#define PT_RECORD_MIN_VALID_UTC        1704067200LL
/* Do not open a new segment when less than this value remains until midnight, avoiding extremely short segments that cross days. */
#define PT_RECORD_MIN_SEG_MS           2000U
#define PT_RECORD_DAY_MS               (86400ULL * 1000ULL)
/* Upper bound of utc_start values accepted by one delete request. */
#define PT_RECORD_DELETE_CLIPS_MAX     300U

typedef struct {
    bool initialized;
    bool working;
    bool format_gate;
    bool source_ready;
    bool wifi_ready_seen;
    bool time_ready_latched;
    bool motion_active;
    bool recording;
    bool mode_changed;
    volatile bool segment_due;
    /* Master record switch (PT_SLOT_RECORD_ENABLE), independent of mode. */
    bool record_enable;
    /* Clip delete: request is queued and run serially in reevaluate on pt_state. */
    volatile bool delete_pending;
    volatile bool delete_active;
    uint32_t delete_count;
    uint32_t *delete_utc;       /* PSRAM copy of utc_start values, owned here */
    ipc_record_mode_t mode;
    ipc_record_mode_t active_mode;
    uint64_t motion_start_aon_ms;
    uint64_t record_start_aon_ms;
    uint64_t utc_start;
    /* Strictly no day crossing: the aon window [day_start, day_end) of the local day this segment belongs to. */
    uint32_t utc_day;
    uint64_t day_start_aon_ms;
    uint64_t day_end_aon_ms;
    /* First/last frame actually written (used to back-fill the index utc and the content duration). */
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
    HANDLE_AACENCODER aac;
    uint32_t aac_in_len;
    uint8_t aac_in[PT_RECORD_AAC_IN_MAX];
    uint8_t aac_out[PT_RECORD_AAC_OUT_BYTES];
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

static uint32_t pt_record_utc_to_day(uint64_t utc)
{
    time_t sec = (time_t)utc;
    struct tm tm = {0};

    if (gmtime_r(&sec, &tm) == NULL) {
        return 0U;
    }
    return (uint32_t)(tm.tm_year + 1900) * 10000U +
           (uint32_t)(tm.tm_mon + 1) * 100U + (uint32_t)tm.tm_mday;
}

/* Ascending sort so that the clips of one day form a contiguous run. */
static int pt_record_utc_cmp(const void *a, const void *b)
{
    uint32_t x = *(const uint32_t *)a;
    uint32_t y = *(const uint32_t *)b;

    return (x < y) ? -1 : ((x > y) ? 1 : 0);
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

/* Milliseconds until the end of the local day this segment belongs to (the next midnight), based on the RTC sampled at segment start. */
static uint32_t pt_record_ms_to_midnight_locked(void)
{
    uint64_t in_day_ms = (s_record.utc_start % 86400ULL) * 1000ULL;

    if (in_day_ms >= PT_RECORD_DAY_MS) {
        return (uint32_t)PT_RECORD_DAY_MS;
    }
    return (uint32_t)(PT_RECORD_DAY_MS - in_day_ms);
}

/* The segment timer also handles the midnight split: take the smaller of the regular segment length and the time to midnight. */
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
        /* A slow consumer may exhaust the Hub capacity and leave sequence holes for this
         * Reader. This does not mean the recording source has failed: realign to the
         * latest IDR and continue within the same segment instead of terminating and
         * discarding the whole recording (at worst only a few frames in the hole are lost). */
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
    /* Strictly no day crossing: any frame outside the local day window of this segment
     * is dropped. Event pre-roll that seeks to an IDR before midnight when close to the
     * boundary is filtered out here as well, waiting for the first IDR after midnight,
     * leaving a gap of at most one GOP. The frame must be released before dropping,
     * otherwise Hub slots leak. */
    if (aon_ms < s_record.day_start_aon_ms ||
        aon_ms >= s_record.day_end_aon_ms) {
        h264_stream_hub_reader_release(s_record.reader, &s_record.acquired);
        return -1;
    }
    /* Every segment must start writing from an IDR. */
    if (!s_record.first_frame_written && !s_record.acquired.is_idr) {
        h264_stream_hub_reader_release(s_record.reader, &s_record.acquired);
        return -1;
    }

    frame_data->data = (uint8_t *)s_record.acquired.data;
    frame_data->length = s_record.acquired.length;
    frame_data->frame_buffer = &s_record.acquired;
    frame_data->is_key_frame = s_record.acquired.is_idr ? 1U : 0U;
    /* The audio track is aligned to the first frame actually written; with pre-roll it automatically shifts forward accordingly. */
    if (!s_record.first_frame_written) {
        s_record.first_frame_written = true;
        s_record.first_frame_aon_ms = aon_ms;
        s_record.video_t0_ms = aon_ms;
        s_record.video_t0_valid = true;
    }
    s_record.last_frame_aon_ms = aon_ms;
    return 0;
}

static bool pt_record_aac_open(void)
{
    HANDLE_AACENCODER enc = NULL;

    if (s_record.aac != NULL) {
        return true;
    }
    if (aacEncOpen(&enc, 1, 1) != AACENC_OK) {
        return false;
    }
    if (aacEncoder_SetParam(enc, AACENC_AOT, 2) != AACENC_OK ||
        aacEncoder_SetParam(enc, AACENC_SAMPLERATE, PT_RECORD_AAC_RATE) != AACENC_OK ||
        aacEncoder_SetParam(enc, AACENC_CHANNELMODE, MODE_1) != AACENC_OK ||
        aacEncoder_SetParam(enc, AACENC_CHANNELORDER, 1) != AACENC_OK ||
        aacEncoder_SetParam(enc, AACENC_BITRATE, PT_RECORD_AAC_BITRATE) != AACENC_OK ||
        aacEncoder_SetParam(enc, AACENC_TRANSMUX, TT_MP4_RAW) != AACENC_OK ||
        aacEncoder_SetParam(enc, AACENC_AFTERBURNER, 0) != AACENC_OK ||
        aacEncEncode(enc, NULL, NULL, NULL, NULL) != AACENC_OK) {
        (void)aacEncClose(&enc);
        return false;
    }
    s_record.aac = enc;
    return true;
}

static int pt_record_aac_encode(uint8_t *out, uint32_t *out_len,
                                uint32_t *in_used)
{
    AACENC_BufDesc in_buf = {0};
    AACENC_BufDesc out_buf = {0};
    AACENC_InArgs in_args = {0};
    AACENC_OutArgs out_args = {0};
    int in_id = IN_AUDIO_DATA;
    int out_id = OUT_BITSTREAM_DATA;
    int in_size = PT_RECORD_AAC_IN_BYTES;
    int in_elem = 2;
    int out_size = PT_RECORD_AAC_OUT_BYTES;
    int out_elem = 1;
    void *in_ptr = s_record.aac_in;
    void *out_ptr = out;

    in_args.numInSamples = PT_RECORD_AAC_IN_BYTES / 2;
    in_buf.numBufs = 1;
    in_buf.bufs = &in_ptr;
    in_buf.bufferIdentifiers = &in_id;
    in_buf.bufSizes = &in_size;
    in_buf.bufElSizes = &in_elem;

    out_buf.numBufs = 1;
    out_buf.bufs = &out_ptr;
    out_buf.bufferIdentifiers = &out_id;
    out_buf.bufSizes = &out_size;
    out_buf.bufElSizes = &out_elem;

    if (aacEncEncode(s_record.aac, &in_buf, &out_buf,
                     &in_args, &out_args) != AACENC_OK) {
        return -1;
    }
    *out_len = (uint32_t)out_args.numOutBytes;
    *in_used = (out_args.numInSamples > 0) ?
                   (uint32_t)out_args.numInSamples : 0U;
    return 0;
}

static int pt_record_get_audio_cb(void *user_data,
                                  video_recorder_audio_data_t *audio_data)
{
    uint32_t length = 0U;
    uint32_t used = 0U;
    uint32_t used_bytes;

    (void)user_data;
    if (audio_data == NULL || s_record.audio_reader == NULL ||
        s_record.aac == NULL || !s_record.video_t0_valid) {
        return -1;
    }
    if (!s_record.audio_synced) {
        (void)audio_stream_hub_reader_seek(
            s_record.audio_reader, s_record.video_t0_ms);
        s_record.audio_synced = true;
    }

    /* One AAC-LC frame is 1024 samples; accumulate 640-byte hub chunks. */
    while (s_record.aac_in_len < PT_RECORD_AAC_IN_BYTES) {
        uint32_t got = 0U;

        if (audio_stream_hub_reader_read(
                s_record.audio_reader,
                s_record.aac_in + s_record.aac_in_len,
                (uint32_t)sizeof(s_record.aac_in) - s_record.aac_in_len,
                &got) != BK_OK || got == 0U) {
            break;
        }
        s_record.aac_in_len += got;
    }
    if (s_record.aac_in_len < PT_RECORD_AAC_IN_BYTES) {
        return -1;
    }

    if (pt_record_aac_encode(s_record.aac_out, &length, &used) != 0) {
        s_record.aac_in_len = 0U;
        return -1;
    }
    /* FDK may consume fewer samples than provided; keep the remainder. */
    used_bytes = used * 2U;
    if (used_bytes > s_record.aac_in_len) {
        used_bytes = s_record.aac_in_len;
    }
    s_record.aac_in_len -= used_bytes;
    memmove(s_record.aac_in, s_record.aac_in + used_bytes,
            s_record.aac_in_len);
    if (length == 0U) {
        return -1;
    }
    audio_data->data = s_record.aac_out;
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

    if (!pt_record_aac_open()) {
        LOGE("aac encoder init failed, record video only\r\n");
    }

    config.record_type = VIDEO_RECORDER_TYPE_MP4;
    config.record_format = VIDEO_RECORDER_FORMAT_H264;
    config.record_framerate = PT_RECORD_FPS;
    config.video_width = camera_config->isp.mp_width;
    config.video_height = camera_config->isp.mp_height;
    config.audio_channels = (s_record.aac != NULL) ? 1U : 0U;
    config.audio_rate = PT_RECORD_AAC_RATE;
    config.audio_bits = 16U;
    config.audio_format = VIDEO_RECORDER_AUDIO_FORMAT_AAC;
    config.get_frame_cb = pt_record_get_frame_cb;
    config.get_audio_cb = (s_record.aac != NULL) ? pt_record_get_audio_cb : NULL;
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
 * Index convention: utc is back-filled with the wall-clock second of the first
 * frame actually written (event pre-roll moves it earlier), and duration is the
 * content duration from the first frame to the last frame; if no frame was written
 * at all, fall back to the segment start time and the actual elapsed time.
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

/* Derive the aon window of the local day this segment belongs to from the RTC and aon values sampled at segment start. */
static void pt_record_setup_day_window_locked(void)
{
    uint64_t in_day_ms = (s_record.utc_start % 86400ULL) * 1000ULL;
    int64_t day_start = (int64_t)s_record.record_start_aon_ms -
                        (int64_t)in_day_ms;

    s_record.utc_day = (uint32_t)(s_record.utc_start / 86400ULL);
    s_record.day_start_aon_ms = (day_start > 0) ? (uint64_t)day_start : 0ULL;
    /* The day boundary is derived from the unclamped day_start, so frames of the next day are never counted in even when uptime is less than one day. */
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
    /* Sample aon before reading the RTC: the derived day boundary can only be earlier,
     * and frames after midnight are never counted into the previous day. */
    s_record.record_start_aon_ms = bk_aon_rtc_get_ms();
    ret = pt_sd_storage_make_record_path(
        file_mode,
        s_record.part_path, sizeof(s_record.part_path),
        s_record.final_path, sizeof(s_record.final_path),
        &s_record.utc_start);
    if (ret != BK_OK) {
        return ret;
    }
    /* Do not open a new segment when less than 2s remains until midnight: defer the start
     * until after midnight to avoid extremely short segments crossing days (which would
     * also place the file name in the previous date directory). */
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
    s_record.aac_in_len = 0U;
    /* Audio is optional: a missing source must never block recording. */
    s_record.audio_reader = audio_stream_hub_reader_open();
    if (s_record.audio_reader == NULL) {
        LOGW("audio hub reader open failed, record video only\n");
    }
    if (s_record.mode == IPC_RECORD_MODE_EVENT) {
        seek_time = s_record.motion_start_aon_ms > PT_RECORD_PRE_ROLL_MS ?
                        s_record.motion_start_aon_ms -
                            PT_RECORD_PRE_ROLL_MS : 0U;
        /* Clamp pre-roll to this day's midnight so content from the previous day is never read back. */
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
    /* Record mode is restored from the persisted config; first boot defaults to event */
    s_record.mode = pt_settings_get_u8(PT_SLOT_RECORD_MODE)
                        ? IPC_RECORD_MODE_CONTINUOUS
                        : IPC_RECORD_MODE_EVENT;
    /* Enabled by default; the slot default is 1 in pt_settings. */
    s_record.record_enable = pt_settings_get_u8(PT_SLOT_RECORD_ENABLE) != 0U;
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
    if (s_record.aac != NULL) {
        (void)aacEncClose(&s_record.aac);
        s_record.aac = NULL;
    }
    if (s_record.delete_utc != NULL) {
        psram_free(s_record.delete_utc);
        s_record.delete_utc = NULL;
    }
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

/* Only place deciding recording: off when disabled. */
static bool pt_record_should_record_locked(void)
{
    return s_record.working &&
           !s_record.format_gate &&
           s_record.source_ready &&
           pt_sd_storage_is_ready() &&
           s_record.time_ready_latched &&
           s_record.record_enable &&
           (s_record.mode == IPC_RECORD_MODE_CONTINUOUS ||
            s_record.motion_active);
}

bk_err_t pt_record_service_reevaluate(void)
{
    bool should_record;
    bool restart;
    bool do_delete = false;
    uint32_t delete_count = 0U;
    uint32_t *delete_utc = NULL;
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
    if (s_record.delete_pending) {
        s_record.delete_pending = false;
        s_record.delete_active = true;
        do_delete = true;
        delete_count = s_record.delete_count;
        delete_utc = s_record.delete_utc;
        s_record.delete_utc = NULL;
        s_record.delete_count = 0U;
    }
    should_record = pt_record_should_record_locked();
    restart = s_record.recording &&
              (s_record.segment_due || s_record.mode_changed);
    /* Time-sync fallback: split the segment immediately once the local day has advanced,
     * guaranteeing strict no day crossing. Only forward movement triggers it; a clock
     * rollback does not, avoiding repeated restarts. */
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
    if (do_delete) {
        uint32_t deleted = 0U;
        uint32_t i = 0U;

        /* Clip delete only touches finalized files; recording keeps running.
         * Release the lock so get/set is not blocked during the SD writes. */
        (void)rtos_unlock_mutex(&s_record.lock);
        qsort(delete_utc, delete_count, sizeof(uint32_t), pt_record_utc_cmp);
        /* One SD pass per day: utc_start implies the day directory/index. */
        while (i < delete_count) {
            uint32_t day = pt_record_utc_to_day((uint64_t)delete_utc[i]);
            uint32_t run = 1U;
            uint32_t removed = 0U;

            while (i + run < delete_count &&
                   pt_record_utc_to_day((uint64_t)delete_utc[i + run]) == day) {
                run++;
            }
            (void)pt_sd_storage_delete_clips(day, &delete_utc[i], run,
                                             &removed);
            deleted += removed;
            i += run;
        }
        psram_free(delete_utc);
        (void)rtos_lock_mutex(&s_record.lock);
        s_record.delete_active = false;
        LOGI("delete clips: req=%u done=%u\n", (unsigned int)delete_count,
             (unsigned int)deleted);
    }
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

bk_err_t pt_record_service_set_format_gate(bool enabled)
{
    bk_err_t ret = BK_OK;

    if (!s_record.initialized ||
        rtos_lock_mutex(&s_record.lock) != BK_OK) {
        return BK_ERR_STATE;
    }
    /* Mutually exclusive with clip delete: do not start formatting while a delete
     * is pending or running. */
    if (enabled &&
        (s_record.delete_pending || s_record.delete_active)) {
        (void)rtos_unlock_mutex(&s_record.lock);
        return BK_ERR_BUSY;
    }
    if (s_record.format_gate != enabled) {
        /* Close the gate before stopping recording, so a motion event cannot reopen a new segment right after the stop. */
        s_record.format_gate = enabled;
        if (enabled) {
            ret = pt_record_stop_locked(true);
        }
    }
    (void)rtos_unlock_mutex(&s_record.lock);
    if (!enabled) {
        pt_record_post_reevaluate();
    }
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
    /* Persist only on an actual change; pt_settings_set_u8 does not mark the
     * slot dirty when the value is unchanged */
    (void)pt_settings_set_u8(PT_SLOT_RECORD_MODE,
                             (mode == IPC_RECORD_MODE_CONTINUOUS) ? 1 : 0);
    pt_record_post_reevaluate();
    return status;
}

ipc_device_ctrl_status_t pt_record_service_get_enable(bool *enabled)
{
    if (enabled == NULL || !s_record.initialized) {
        return IPC_DEVICE_CTRL_NOT_READY;
    }
    if (rtos_lock_mutex(&s_record.lock) != BK_OK) {
        return IPC_DEVICE_CTRL_BUSY;
    }
    *enabled = s_record.record_enable;
    (void)rtos_unlock_mutex(&s_record.lock);
    return IPC_DEVICE_CTRL_OK;
}

ipc_device_ctrl_status_t pt_record_service_set_enable(bool enabled,
                                                      bool *final_enabled)
{
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_OK;

    if (final_enabled == NULL || !s_record.initialized) {
        return IPC_DEVICE_CTRL_NOT_READY;
    }
    if (rtos_lock_mutex(&s_record.lock) != BK_OK) {
        return IPC_DEVICE_CTRL_BUSY;
    }
    if (s_record.record_enable == enabled) {
        status = IPC_DEVICE_CTRL_ALREADY;
    } else {
        s_record.record_enable = enabled;
    }
    *final_enabled = s_record.record_enable;
    (void)rtos_unlock_mutex(&s_record.lock);
    (void)pt_settings_set_u8(PT_SLOT_RECORD_ENABLE, enabled ? 1U : 0U);
    pt_record_post_reevaluate();
    return status;
}

ipc_device_ctrl_status_t pt_record_service_set_enable_sync(bool enabled,
                                                           bool *final_enabled)
{
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_OK;
    bk_err_t ret = BK_OK;

    if (final_enabled == NULL || !s_record.initialized) {
        return IPC_DEVICE_CTRL_NOT_READY;
    }
    if (rtos_lock_mutex(&s_record.lock) != BK_OK) {
        return IPC_DEVICE_CTRL_BUSY;
    }
    if (s_record.record_enable == enabled) {
        status = IPC_DEVICE_CTRL_ALREADY;
    } else {
        s_record.record_enable = enabled;
        if (!enabled) {
            /* A direct request must not return before the clip is closed. */
            ret = pt_record_stop_locked(true);
        }
    }
    *final_enabled = s_record.record_enable;
    (void)rtos_unlock_mutex(&s_record.lock);

    (void)pt_settings_set_u8(PT_SLOT_RECORD_ENABLE, enabled ? 1U : 0U);
    pt_record_post_reevaluate();
    if (ret != BK_OK) {
        return IPC_DEVICE_CTRL_ERROR;
    }
    return status;
}

bool pt_record_service_delete_active(void)
{
    bool active;

    if (!s_record.initialized ||
        rtos_lock_mutex(&s_record.lock) != BK_OK) {
        return false;
    }
    active = s_record.delete_pending || s_record.delete_active;
    (void)rtos_unlock_mutex(&s_record.lock);
    return active;
}

ipc_device_ctrl_status_t pt_record_service_delete_clips(const uint32_t *utc_list,
                                                         uint32_t count,
                                                         uint32_t *out_count)
{
    struct timeval tv = {0};
    uint32_t today;
    uint32_t *copy;
    uint32_t i;

    if (!s_record.initialized) {
        return IPC_DEVICE_CTRL_NOT_READY;
    }
    /* Format and delete are mutually exclusive: reject new delete requests while
     * formatting. */
    if (s_record.format_gate) {
        return IPC_DEVICE_CTRL_BUSY;
    }
    if (utc_list == NULL || count == 0U ||
        count > PT_RECORD_DELETE_CLIPS_MAX) {
        return IPC_DEVICE_CTRL_INVALID_PARAM;
    }
    if (bk_rtc_gettimeofday(&tv, NULL) != BK_OK ||
        !pt_record_rtc_is_valid()) {
        return IPC_DEVICE_CTRL_NOT_READY;
    }
    today = pt_record_utc_to_day((uint64_t)tv.tv_sec);
    if (today == 0U) {
        return IPC_DEVICE_CTRL_NOT_READY;
    }
    copy = (uint32_t *)psram_malloc((size_t)count * sizeof(uint32_t));
    if (copy == NULL) {
        return IPC_DEVICE_CTRL_ERROR;
    }
    os_memcpy(copy, utc_list, (size_t)count * sizeof(uint32_t));
    qsort(copy, count, sizeof(uint32_t), pt_record_utc_cmp);

    for (i = 0U; i < count; ) {
        uint32_t day = pt_record_utc_to_day((uint64_t)copy[i]);
        uint32_t run = 1U;

        /* Reject future days only; today is allowed (finalized clips). */
        if (day == 0U || day > today) {
            psram_free(copy);
            return IPC_DEVICE_CTRL_INVALID_PARAM;
        }
        while (i + run < count &&
               pt_record_utc_to_day((uint64_t)copy[i + run]) == day) {
            run++;
        }
        /* A clip held open by playback cannot be removed; the APP must stop
         * playback first (pause keeps the file open). */
        if (pt_sd_storage_clips_referenced(day, &copy[i], run)) {
            psram_free(copy);
            return IPC_DEVICE_CTRL_BUSY;
        }
        i += run;
    }

    if (rtos_lock_mutex(&s_record.lock) != BK_OK) {
        psram_free(copy);
        return IPC_DEVICE_CTRL_BUSY;
    }
    /* Serialized with format: the gate may have been set after the early check
     * and before taking the lock. */
    if (s_record.format_gate) {
        (void)rtos_unlock_mutex(&s_record.lock);
        psram_free(copy);
        return IPC_DEVICE_CTRL_BUSY;
    }
    if (s_record.delete_pending || s_record.delete_utc != NULL) {
        (void)rtos_unlock_mutex(&s_record.lock);
        psram_free(copy);
        return IPC_DEVICE_CTRL_BUSY;
    }
    s_record.delete_count = count;
    s_record.delete_utc = copy;
    s_record.delete_pending = true;
    (void)rtos_unlock_mutex(&s_record.lock);

    if (out_count != NULL) {
        *out_count = count;
    }
    LOGI("delete clips requested: count=%u\n", (unsigned int)count);
    pt_record_post_reevaluate();
    return IPC_DEVICE_CTRL_OK;
}
