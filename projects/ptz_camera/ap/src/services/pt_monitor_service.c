#include "pt_monitor_service.h"

#include <stdbool.h>
#include <stddef.h>

#include <common/avdk_pixel_types.h>
#include <components/bk_encode/bk_jpeg_encode_ctlr.h>
#include <components/bk_frame_buffer.h>
#include <components/bk_isp_camera.h>
#include <components/log.h>
#include <modules/motion_detect.h>
#include <os/mem.h>
#include <os/os.h>

#include "app_camera.h"
#include "device_cloud.h"
#include "prompt_tone.h"
#include "pt_motor.h"
#include "pt_person_detect.h"
#include "pt_person_follow.h"
#include "pt_state_machine.h"
#include "video_osd.h"

#define TAG "pt_monitor"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define PT_MONITOR_TASK_STACK       (1024 * 12)
#define PT_MONITOR_LOOP_INTERVAL_MS (100)
#define PT_MONITOR_READ_TIMEOUT_MS  (1000)
#define PT_MONITOR_STOP_TIMEOUT_MS  (2000)
#define PT_MONITOR_FRAME_WIDTH      (320u)
#define PT_MONITOR_FRAME_HEIGHT     (180u)
#define PT_MONITOR_VIDEO_WIDTH      (1920u)
#define PT_MONITOR_VIDEO_HEIGHT     (1080u)
#define PT_MONITOR_FRAME_BYTES      (PT_MONITOR_FRAME_WIDTH * PT_MONITOR_FRAME_HEIGHT * 3u / 2u)
#define PT_MONITOR_GRAY_BYTES       (PT_MONITOR_FRAME_WIDTH * PT_MONITOR_FRAME_HEIGHT)
#define PT_MONITOR_JPEG_QUALITY     (5u)
#define PT_MONITOR_REBASE_READS     (10u)
#define PT_MONITOR_COUNT_BYTES      \
    ((PT_MONITOR_FRAME_WIDTH / MOTION_DETECT_GROUP_PIXELS) * PT_MONITOR_FRAME_HEIGHT)

/* ---- Mode A (motion follow, default): frame-diff scheduling and
 * follow criteria. One motion_detect_compare_gray call feeds two
 * consumers: the follow path every comparison (200ms) and the cloud
 * alarm path sampled once per second. Thresholds use the customer
 * project's middle profile (diff=40 / block_min=56). ---- */
#define PT_MONITOR_COMPARE_TICKS    (2u)    /* compare period 2 x 100ms = 200ms */
#define PT_MONITOR_CLOUD_SAMPLES    (5u)    /* cloud alarm sample = 5 compares = 1s */
#define PT_MONITOR_DIFF_THRESHOLD   (40u)
#define PT_MONITOR_COUNT_THRESHOLD  (128u)
#define PT_MONITOR_TRACK_BLOCK_MIN  (56u)   /* follow criteria: max_block_count threshold */

/* ---- Cloud alarm multi-layer debounce (state machine replacing
 * the original 8s rearm latch) ---- */
#define PT_MONITOR_MOTION_CONFIRM_SAMPLES       (2u)     /* 2s consecutive moving -> DETECTED */
#define PT_MONITOR_MOTION_STOP_HOLD_SAMPLES     (5u)     /* 5s consecutive still -> CLEARED */
#define PT_MONITOR_MOTION_EVENT_MIN_INTERVAL_MS (10000u) /* min interval between opposite events */

/* ---- Self-interference gating ---- */
#define PT_MONITOR_MOTOR_SETTLE_MS   (500u)  /* image settle tail after motor stops */

/* Person box OSD overlay debug switch: drawing boxes consumes GPU/PSRAM
 * bandwidth and lowers the streaming frame rate. Disabled by default;
 * enable manually (set to 1 or override via -D on the build command
 * line) only when tuning requires visual inspection of detections. */
#ifndef PT_MONITOR_OSD_BOXES
#define PT_MONITOR_OSD_BOXES 0
#endif

typedef enum {
    PT_MOTION_STATE_IDLE = 0,
    PT_MOTION_STATE_ACTIVE,
} pt_motion_state_t;

typedef struct {
    bool initialized;
    volatile bool stop_request;
    volatile bool monitor_running;
    beken_thread_t thread;
    beken_semaphore_t exit_sem;
    uint8_t *frame;
    uint8_t *previous_gray;
    uint8_t *motion_counts;
    bool previous_gray_valid;
    volatile bool image_change_active;
    volatile uint32_t rebase_reads_left;
    /* Mode A scheduling counters */
    uint32_t tick_count;
    uint32_t cloud_sample_count;
    /* Cloud alarm multi-layer debounce state machine */
    pt_motion_state_t motion_state;
    uint32_t motion_confirm_samples;
    uint32_t motion_still_samples;
    uint32_t motion_last_event_ms;
    uint32_t motion_active_since_ms;
    /* Self-interference gating: settle tail after motor stops */
    uint32_t motor_settle_until_ms;
    bk_jpeg_encode_ctlr_handle_t jpeg_handle;
    volatile uint32_t jpeg_result;
    volatile uint32_t jpeg_size;
    frame_buffer_t *jpeg_frame;
    frame_buffer_t *pending_upload_frame;
} pt_monitor_service_ctx_t;

static pt_monitor_service_ctx_t s_monitor_service;
static volatile bool s_person_runtime_enabled;
static volatile bool s_alarm_sound_enabled;
static volatile bool s_motion_reset_needed;
static bool s_person_load_failed;

static void *pt_monitor_service_jpeg_outbuf_malloc(uint32_t size, void *args)
{
    frame_buffer_t *frame;
    uint32_t header_size = ((sizeof(frame_buffer_t) + 63U) >> 6) << 6;
    uint32_t frame_size = header_size + size;

    (void)args;

    frame = (frame_buffer_t *)bk_frame_buffer_malloc(MEM_SLAB_HEAP_CODED,
                                                     frame_size);
    if (frame == NULL) {
        LOGE("alloc jpeg outbuf failed, size=%u\r\n", (unsigned int)size);
        return NULL;
    }

    frame->frame = ((uint8_t *)frame) + header_size;
    frame->size = size;
    frame->length = 0;
    frame->width = PT_MONITOR_FRAME_WIDTH;
    frame->height = PT_MONITOR_FRAME_HEIGHT;
    return frame->frame;
}

static uint32_t pt_monitor_service_jpeg_outbuf_complete(bk_jpeg_encode_outbuf_info_t *info)
{
    frame_buffer_t *frame;
    uint32_t header_size = ((sizeof(frame_buffer_t) + 63U) >> 6) << 6;

    if (info == NULL || info->outbuf == NULL) {
        return BK_FAIL;
    }

    frame = (frame_buffer_t *)((uint8_t *)info->outbuf - header_size);
    s_monitor_service.jpeg_result = info->status;
    s_monitor_service.jpeg_size = info->length;
    s_monitor_service.jpeg_frame = frame;
    frame->length = info->length;
    return BK_OK;
}

static bk_err_t pt_monitor_service_prepare_buffers(void)
{
    if (s_monitor_service.frame == NULL) {
        s_monitor_service.frame = (uint8_t *)bk_frame_buffer_malloc(
            MEM_SLAB_HEAP_UNCODED, PT_MONITOR_FRAME_BYTES);
        if (s_monitor_service.frame == NULL) {
            return BK_ERR_NO_MEM;
        }
    }

    if (s_monitor_service.previous_gray == NULL) {
        s_monitor_service.previous_gray = (uint8_t *)bk_frame_buffer_malloc(
            MEM_SLAB_HEAP_UNCODED, PT_MONITOR_GRAY_BYTES);
        if (s_monitor_service.previous_gray == NULL) {
            return BK_ERR_NO_MEM;
        }
    }

    if (s_monitor_service.motion_counts == NULL) {
        s_monitor_service.motion_counts = (uint8_t *)bk_frame_buffer_malloc(
            MEM_SLAB_HEAP_UNCODED, PT_MONITOR_COUNT_BYTES);
        if (s_monitor_service.motion_counts == NULL) {
            return BK_ERR_NO_MEM;
        }
        os_memset(s_monitor_service.motion_counts, 0, PT_MONITOR_COUNT_BYTES);
    }

    return BK_OK;
}

static bk_err_t pt_monitor_service_jpeg_init(void)
{
    bk_jpeg_encode_frame_config_t config;
    bk_err_t ret;

    if (s_monitor_service.jpeg_handle != NULL) {
        return BK_OK;
    }

    if (s_monitor_service.frame == NULL) {
        return BK_ERR_STATE;
    }

    os_memset(&config, 0, sizeof(config));
    config.width = PT_MONITOR_FRAME_WIDTH;
    config.height = PT_MONITOR_FRAME_HEIGHT;
    config.input_format = BK_PIXEL_FORMAT_NV12;
    config.input_buf = (uint32_t)(uintptr_t)s_monitor_service.frame;
    config.input_size = PT_MONITOR_FRAME_BYTES;
    config.quality = PT_MONITOR_JPEG_QUALITY;
    config.outbuf_malloc = pt_monitor_service_jpeg_outbuf_malloc;
    config.outbuf_complete = pt_monitor_service_jpeg_outbuf_complete;

    ret = bk_jpeg_encode_frame_new(&s_monitor_service.jpeg_handle, &config);
    if (ret == BK_OK) {
        ret = bk_jpeg_encode_init(s_monitor_service.jpeg_handle);
    }
    if (ret == BK_OK) {
        ret = bk_jpeg_encode_open(s_monitor_service.jpeg_handle);
    }
    if (ret != BK_OK) {
        LOGE("jpeg init failed: %d\r\n", ret);
        if (s_monitor_service.jpeg_handle != NULL) {
            (void)bk_jpeg_encode_close(s_monitor_service.jpeg_handle);
            (void)bk_jpeg_encode_deinit(s_monitor_service.jpeg_handle);
            (void)bk_jpeg_encode_delete(s_monitor_service.jpeg_handle);
            s_monitor_service.jpeg_handle = NULL;
        }
    }

    return ret;
}

static void pt_monitor_service_jpeg_deinit(void)
{
    if (s_monitor_service.jpeg_frame != NULL) {
        bk_frame_buffer_free(s_monitor_service.jpeg_frame);
        s_monitor_service.jpeg_frame = NULL;
    }
    if (s_monitor_service.pending_upload_frame != NULL) {
        bk_frame_buffer_free(s_monitor_service.pending_upload_frame);
        s_monitor_service.pending_upload_frame = NULL;
    }

    if (s_monitor_service.jpeg_handle == NULL) {
        return;
    }

    (void)bk_jpeg_encode_close(s_monitor_service.jpeg_handle);
    (void)bk_jpeg_encode_deinit(s_monitor_service.jpeg_handle);
    (void)bk_jpeg_encode_delete(s_monitor_service.jpeg_handle);
    s_monitor_service.jpeg_handle = NULL;
}

static void pt_monitor_service_release_buffers(void)
{
    if (s_monitor_service.frame != NULL) {
        bk_frame_buffer_free(s_monitor_service.frame);
        s_monitor_service.frame = NULL;
    }
    if (s_monitor_service.previous_gray != NULL) {
        bk_frame_buffer_free(s_monitor_service.previous_gray);
        s_monitor_service.previous_gray = NULL;
    }
    if (s_monitor_service.motion_counts != NULL) {
        bk_frame_buffer_free(s_monitor_service.motion_counts);
        s_monitor_service.motion_counts = NULL;
    }
    s_monitor_service.previous_gray_valid = false;
    s_monitor_service.motion_state = PT_MOTION_STATE_IDLE;
    s_monitor_service.motion_confirm_samples = 0;
    s_monitor_service.motion_still_samples = 0;
    s_monitor_service.cloud_sample_count = 0;
    s_monitor_service.image_change_active = false;
    s_monitor_service.rebase_reads_left = 0;
}

static bk_err_t pt_monitor_service_read_sp_frame(void)
{
    if (s_monitor_service.frame == NULL) {
        return BK_ERR_STATE;
    }

    return app_isp_camera_channel_read(APP_ISP_SP_CHN_ID,
                                       s_monitor_service.frame,
                                       PT_MONITOR_FRAME_BYTES,
                                       PT_MONITOR_READ_TIMEOUT_MS);
}

static bk_err_t pt_monitor_service_capture_jpeg(frame_buffer_t **frame_out,
                                                uint32_t *size_out)
{
    bk_jpeg_encode_input_t input;
    bk_err_t ret;

    if (!frame_out || !size_out) {
        return BK_ERR_PARAM;
    }
    if (s_monitor_service.jpeg_handle == NULL) {
        return BK_ERR_STATE;
    }

    s_monitor_service.jpeg_result = (uint32_t)~0U;
    s_monitor_service.jpeg_size = 0;
    s_monitor_service.jpeg_frame = NULL;
    os_memset(&input, 0, sizeof(input));
    input.pic_buf = (uint32_t)(uintptr_t)s_monitor_service.frame;

    ret = bk_jpeg_encode_frame(s_monitor_service.jpeg_handle, &input);
    if (ret != BK_OK ||
        s_monitor_service.jpeg_result != BK_OK ||
        s_monitor_service.jpeg_size == 0 ||
        s_monitor_service.jpeg_frame == NULL ||
        s_monitor_service.jpeg_frame->frame == NULL) {
        LOGE("jpeg encode failed ret=%d callback=%u size=%u\r\n",
             ret,
             (unsigned int)s_monitor_service.jpeg_result,
             (unsigned int)s_monitor_service.jpeg_size);
        if (s_monitor_service.jpeg_frame != NULL) {
            bk_frame_buffer_free(s_monitor_service.jpeg_frame);
            s_monitor_service.jpeg_frame = NULL;
        }
        return (ret != BK_OK) ? ret : BK_FAIL;
    }

    *frame_out = s_monitor_service.jpeg_frame;
    *size_out = s_monitor_service.jpeg_size;
    s_monitor_service.jpeg_frame = NULL;
    return BK_OK;
}

static void pt_monitor_service_upload_done(
    bk_err_t result,
    void *user_data)
{
    frame_buffer_t *jpeg_frame = (frame_buffer_t *)user_data;

    LOGI("upload motion jpeg done result=%d frame=%p size=%u\r\n",
         result,
         jpeg_frame,
         jpeg_frame ? (unsigned int)jpeg_frame->length : 0);

    if (result == BK_OK && !s_person_runtime_enabled &&
        s_alarm_sound_enabled) {
        bk_err_t tone_ret = prompt_tone_play(PROMPT_TONE_SIREN);
        if (tone_ret != BK_OK) {
            LOGW("play alarm prompt tone failed: %d\r\n", tone_ret);
        }
    }

    if (jpeg_frame) {
        bk_frame_buffer_free(jpeg_frame);
    }
}

static bk_err_t pt_monitor_service_upload_jpeg(frame_buffer_t *jpeg_frame)
{
    bk_err_t ret;

    if (jpeg_frame == NULL || jpeg_frame->frame == NULL ||
        jpeg_frame->length == 0) {
        if (jpeg_frame != NULL) {
            bk_frame_buffer_free(jpeg_frame);
        }
        return BK_ERR_PARAM;
    }

    ret = device_cloud_upload_image(jpeg_frame->frame,
                                    jpeg_frame->length,
                                    "jpg",
                                    pt_monitor_service_upload_done,
                                    jpeg_frame);
    if (ret != BK_OK) {
        LOGW("upload motion jpeg failed: %d\r\n", ret);
    }
    return ret;
}

static void pt_monitor_service_upload_pending(void)
{
    frame_buffer_t *jpeg_frame;

    if (s_monitor_service.pending_upload_frame == NULL) {
        return;
    }

    if (!device_cloud_is_online()) {
        return;
    }

    jpeg_frame = s_monitor_service.pending_upload_frame;
    s_monitor_service.pending_upload_frame = NULL;
    LOGI("cloud ready, upload deferred motion jpeg size=%u buffer=%p\r\n",
         (unsigned int)jpeg_frame->length, jpeg_frame);
    (void)pt_monitor_service_upload_jpeg(jpeg_frame);
}

static bk_err_t pt_monitor_service_post_motion_event(const motion_detect_result_t *result)
{
    frame_buffer_t *jpeg_frame = NULL;
    uint32_t jpeg_size = 0;
    bk_err_t ret;

    if (s_monitor_service.pending_upload_frame != NULL) {
        LOGI("motion upload already pending, coalesce event\r\n");
        return BK_OK;
    }

    ret = pt_monitor_service_capture_jpeg(&jpeg_frame, &jpeg_size);
    if (ret != BK_OK) {
        LOGE("capture motion jpeg failed: %d\r\n", ret);
        return ret;
    }

    LOGI("motion event upload start total=%u count=%u jpeg_size=%u buffer=%p\r\n",
         result ? (unsigned int)result->total_count : 0,
         result ? (unsigned int)result->max_block_count : 0,
         (unsigned int)jpeg_size,
         jpeg_frame);

    if (!device_cloud_is_online()) {
        s_monitor_service.pending_upload_frame = jpeg_frame;
        LOGI("cloud not ready, defer motion upload\r\n");
        return BK_OK;
    }

    return pt_monitor_service_upload_jpeg(jpeg_frame);
}

static void pt_monitor_service_report_motion_state(bool moving)
{
    pt_event_id_t event_id = moving ?
        PT_EVT_MONITOR_MOTION_DETECTED :
        PT_EVT_MONITOR_MOTION_CLEARED;
    bk_err_t ret = pt_state_machine_post_simple_event(event_id);

    if (ret != BK_OK) {
        LOGW("post motion state=%u failed: %d\r\n",
             (unsigned int)moving, ret);
    }
}

/* Reset the cloud alarm state on mode switch/stop: if ACTIVE, emit one
 * extra CLEARED (clears the light linkage) */
static void pt_monitor_service_reset_motion_alarm(void)
{
    if (s_monitor_service.motion_state == PT_MOTION_STATE_ACTIVE) {
        pt_monitor_service_report_motion_state(false);
    }
    s_monitor_service.motion_state = PT_MOTION_STATE_IDLE;
    s_monitor_service.motion_confirm_samples = 0;
    s_monitor_service.motion_still_samples = 0;
    s_monitor_service.previous_gray_valid = false;
    if (s_monitor_service.motion_counts != NULL) {
        os_memset(s_monitor_service.motion_counts, 0,
                  PT_MONITOR_COUNT_BYTES);
    }
}

/* Cloud alarm multi-layer debounce state machine (moving sampled once
 * per second):
 * IDLE  : CONFIRM_SAMPLES(2s) consecutive moving and >= 10s since the
 *         last event -> DETECTED + JPEG
 * ACTIVE: STOP_HOLD_SAMPLES(5s) consecutive still and >= 10s since
 *         DETECTED -> CLEARED
 * While gated (motor turning / day-night switch) no sampling happens
 * and the counters stay frozen. */
static void pt_monitor_service_motion_sample(
    bool moving,
    const motion_detect_result_t *result)
{
    uint32_t now_ms = rtos_get_time();

    if (s_monitor_service.motion_state == PT_MOTION_STATE_IDLE) {
        if (!moving) {
            s_monitor_service.motion_confirm_samples = 0;
            return;
        }
        s_monitor_service.motion_confirm_samples++;
        if (s_monitor_service.motion_confirm_samples >=
                PT_MONITOR_MOTION_CONFIRM_SAMPLES &&
            (now_ms - s_monitor_service.motion_last_event_ms) >=
                PT_MONITOR_MOTION_EVENT_MIN_INTERVAL_MS) {
            s_monitor_service.motion_confirm_samples = 0;
            s_monitor_service.motion_still_samples = 0;
            s_monitor_service.motion_state = PT_MOTION_STATE_ACTIVE;
            s_monitor_service.motion_active_since_ms = now_ms;
            s_monitor_service.motion_last_event_ms = now_ms;
            LOGI("motion DETECTED (confirmed) total=%u count=%u\r\n",
                 result ? (unsigned int)result->total_count : 0u,
                 result ? (unsigned int)result->max_block_count : 0u);
            pt_monitor_service_report_motion_state(true);
            (void)pt_monitor_service_post_motion_event(result);
        }
        return;
    }

    /* PT_MOTION_STATE_ACTIVE */
    if (moving) {
        s_monitor_service.motion_still_samples = 0;
        return;
    }
    s_monitor_service.motion_still_samples++;
    if (s_monitor_service.motion_still_samples >=
            PT_MONITOR_MOTION_STOP_HOLD_SAMPLES &&
        (now_ms - s_monitor_service.motion_active_since_ms) >=
            PT_MONITOR_MOTION_EVENT_MIN_INTERVAL_MS) {
        s_monitor_service.motion_still_samples = 0;
        s_monitor_service.motion_state = PT_MOTION_STATE_IDLE;
        s_monitor_service.motion_last_event_ms = now_ms;
        LOGI("motion CLEARED (still hold expired)\r\n");
        pt_monitor_service_report_motion_state(false);
    }
}

/* Weighted centroid over the 3 row/column band counts, output in Q7
 * coordinates (0..512, center 256) */
static void pt_monitor_service_motion_centroid(
    const motion_detect_result_t *result,
    uint32_t *cx_q7,
    uint32_t *cy_q7)
{
    static const uint32_t band_center[3] = {85u, 256u, 427u};
    uint32_t row_sum;
    uint32_t col_sum;

    *cx_q7 = 256u;
    *cy_q7 = 256u;
    if (result == NULL) {
        return;
    }

    row_sum = result->row_counts[0] + result->row_counts[1] +
              result->row_counts[2];
    col_sum = result->col_counts[0] + result->col_counts[1] +
              result->col_counts[2];
    if (row_sum == 0u || col_sum == 0u) {
        return;
    }

    *cy_q7 = (result->row_counts[0] * band_center[0] +
              result->row_counts[1] * band_center[1] +
              result->row_counts[2] * band_center[2]) / row_sum;
    *cx_q7 = (result->col_counts[0] * band_center[0] +
              result->col_counts[1] * band_center[1] +
              result->col_counts[2] * band_center[2]) / col_sum;
}

/* NPU model lazy load (mode B): executed in the monitor thread context
 * to avoid thread-safety issues of calling the allocator from the IPC
 * thread; on failure only warns once and never blocks the loop. */
static bk_err_t pt_monitor_service_ensure_person_ready(void)
{
    bk_err_t ret;

    if (s_person_load_failed) {
        return BK_FAIL;
    }
    if (!pt_person_detect_is_inited()) {
        ret = pt_person_detect_init();
        if (ret != BK_OK) {
            LOGE("person detect lazy init failed: %d\r\n", ret);
            s_person_load_failed = true;
            return ret;
        }
        LOGI("person detect model loaded (lazy)\r\n");
    }
    if (!pt_person_detect_is_enabled()) {
        ret = pt_person_detect_set_enabled(true);
        if (ret != BK_OK) {
            LOGE("person detect enable failed: %d\r\n", ret);
            return ret;
        }
    }
    return BK_OK;
}

static void pt_monitor_service_run_person_detect(const uint8_t *gray)
{
    pt_person_detect_result_t person_result = {0};
#if PT_MONITOR_OSD_BOXES
    video_osd_box_t osd_boxes[PT_PERSON_DETECT_MAX_BOXES];
#endif
    bk_err_t ret;

    if (!pt_person_detect_is_enabled() || gray == NULL) {
        return;
    }

    ret = pt_person_detect_run_frame(gray,
                                     PT_MONITOR_GRAY_BYTES,
                                     &person_result);
    if (ret != BK_OK) {
        LOGW("person detect failed: %d\r\n", ret);
        pt_person_follow_stop();
        return;
    }

    LOGI("person detect frame=%u detected=%u count=%u score=%d/1000\r\n",
         (unsigned int)person_result.frame_id,
         (unsigned int)person_result.detected,
         (unsigned int)person_result.count,
         person_result.count > 0 ?
             (int)(person_result.boxes[0].score * 1000.0f) : 0);

#if PT_MONITOR_OSD_BOXES
    for (uint32_t i = 0; i < person_result.count; i++) {
        osd_boxes[i].x = person_result.boxes[i].x;
        osd_boxes[i].y = person_result.boxes[i].y;
        osd_boxes[i].w = person_result.boxes[i].w;
        osd_boxes[i].h = person_result.boxes[i].h;
        osd_boxes[i].score = person_result.boxes[i].score;
    }

    (void)video_osd_boxes_update(osd_boxes, person_result.count,
                                 person_result.width, person_result.height,
                                 PT_MONITOR_VIDEO_WIDTH, PT_MONITOR_VIDEO_HEIGHT);
#endif
    pt_person_follow_update(&person_result);
}

/* Mode B (person follow): NPU inference + follow (~5Hz, current
 * library behavior semantics kept) */
static void pt_monitor_service_task_person(void)
{
    if (s_motion_reset_needed) {
        pt_monitor_service_reset_motion_alarm();
        s_motion_reset_needed = false;
    }

    if (pt_monitor_service_ensure_person_ready() != BK_OK) {
        pt_person_follow_stop();
        return;
    }

    if (pt_monitor_service_read_sp_frame() == BK_OK) {
        pt_monitor_service_run_person_detect(s_monitor_service.frame);
    } else {
        pt_person_follow_stop();
    }
}

/* Mode A (motion follow, default): frame-diff motion detection, one
 * comparison shared by follow and cloud alarm */
static void pt_monitor_service_task_motion(void)
{
    const uint8_t *current_y = s_monitor_service.frame;
    motion_detect_config_t config = {
        .width = PT_MONITOR_FRAME_WIDTH,
        .height = PT_MONITOR_FRAME_HEIGHT,
        .diff_threshold = PT_MONITOR_DIFF_THRESHOLD,
        .count_threshold = PT_MONITOR_COUNT_THRESHOLD,
    };
    motion_detect_result_t result = {0};
    pt_motor_pos_t motor_pos;
    uint32_t now_ms;
    bool motor_running;
    int cmp_ret;

    if (s_motion_reset_needed) {
        pt_monitor_service_reset_motion_alarm();
        s_motion_reset_needed = false;
    }

    /* Unload the NPU model after leaving mode B, freeing ~2.8MB PSRAM */
    if (pt_person_detect_is_inited()) {
        (void)pt_person_detect_set_enabled(false);
        (void)pt_person_detect_deinit();
        LOGI("person detect unloaded, motion-only mode\r\n");
    }

    s_monitor_service.tick_count++;
    if ((s_monitor_service.tick_count % PT_MONITOR_COMPARE_TICKS) != 0u) {
        return;
    }

    if (pt_monitor_service_read_sp_frame() != BK_OK) {
        s_monitor_service.previous_gray_valid = false;
        pt_person_follow_stop();
        return;
    }

    /* Self-interference gating: day-night switch / motor running (manual
       or follow pulse) / post-motor settle tail / follow pulse settle
       tail. While gated the reference frame keeps refreshing (the first
       compare after release is immediately valid), cloud alarm counters
       stay frozen and the follow window is cleared. */
    now_ms = rtos_get_time();
    motor_running = (pt_motor_get_pos(&motor_pos) == BK_OK) &&
                    (motor_pos.pan_running || motor_pos.tilt_running);
    if (motor_running) {
        s_monitor_service.motor_settle_until_ms =
            now_ms + PT_MONITOR_MOTOR_SETTLE_MS;
    }
    if (s_monitor_service.image_change_active ||
        s_monitor_service.rebase_reads_left > 0u ||
        motor_running ||
        (int32_t)(now_ms - s_monitor_service.motor_settle_until_ms) < 0 ||
        pt_person_follow_in_settle()) {
        if (s_monitor_service.rebase_reads_left > 0u) {
            s_monitor_service.rebase_reads_left--;
        }
        if (s_monitor_service.image_change_active) {
            s_monitor_service.previous_gray_valid = false;
        } else {
            os_memcpy(s_monitor_service.previous_gray,
                      current_y,
                      PT_MONITOR_GRAY_BYTES);
            s_monitor_service.previous_gray_valid = true;
        }
        pt_person_follow_suspend();
        return;
    }

    if (!s_monitor_service.previous_gray_valid) {
        os_memcpy(s_monitor_service.previous_gray,
                  current_y,
                  PT_MONITOR_GRAY_BYTES);
        s_monitor_service.previous_gray_valid = true;
        return;
    }

    cmp_ret = motion_detect_compare_gray(&config,
                                         current_y,
                                         s_monitor_service.previous_gray,
                                         s_monitor_service.motion_counts,
                                         &result);
    if (cmp_ret != MOTION_DETECT_OK) {
        LOGE("motion detect failed: %d\r\n", cmp_ret);
        return;
    }

    /* Refresh the reference frame unconditionally: detection compares
       two frames 200ms apart */
    os_memcpy(s_monitor_service.previous_gray,
              current_y,
              PT_MONITOR_GRAY_BYTES);

    /* Follow path: every comparison (200ms). Instead of the whole-frame
       moving flag it watches max_block_count so distant small targets
       still trigger; the centroid comes from the 3 row/column bands */
    if (result.max_block_count > PT_MONITOR_TRACK_BLOCK_MIN) {
        uint32_t cx_q7;
        uint32_t cy_q7;

        pt_monitor_service_motion_centroid(&result, &cx_q7, &cy_q7);
        pt_person_follow_update_motion(cx_q7, cy_q7, true);
    } else {
        pt_person_follow_update_motion(0u, 0u, false);
    }

    /* Cloud alarm path: sampled once per PT_MONITOR_CLOUD_SAMPLES
       comparisons (1s) */
    s_monitor_service.cloud_sample_count++;
    if (s_monitor_service.cloud_sample_count >= PT_MONITOR_CLOUD_SAMPLES) {
        s_monitor_service.cloud_sample_count = 0u;
        pt_monitor_service_motion_sample(result.moving != 0u, &result);
    }
}

static void pt_monitor_service_task(void *arg)
{
    (void)arg;

    s_monitor_service.monitor_running = true;

    if (pt_monitor_service_prepare_buffers() != BK_OK) {
        LOGE("prepare monitor buffers failed\r\n");
        goto out;
    }

    /* Warm-up: read several frames to stabilize the ISP; mode B warms
       up inference in parallel, mode A builds the frame-diff reference */
    for (int i = 0; i < 10; i++) {
        if (pt_monitor_service_read_sp_frame() != BK_OK) {
            rtos_delay_milliseconds(PT_MONITOR_LOOP_INTERVAL_MS);
            continue;
        }
        if (s_person_runtime_enabled) {
            if (pt_monitor_service_ensure_person_ready() == BK_OK) {
                pt_monitor_service_run_person_detect(s_monitor_service.frame);
            }
        } else {
            os_memcpy(s_monitor_service.previous_gray,
                      s_monitor_service.frame,
                      PT_MONITOR_GRAY_BYTES);
            s_monitor_service.previous_gray_valid = true;
        }
    }

    while (!s_monitor_service.stop_request) {
        pt_monitor_service_upload_pending();

        if (s_person_runtime_enabled) {
            pt_monitor_service_task_person();
        } else {
            pt_monitor_service_task_motion();
        }
        rtos_delay_milliseconds(PT_MONITOR_LOOP_INTERVAL_MS);
    }

out:
    pt_person_follow_stop();
#if PT_MONITOR_OSD_BOXES
    video_osd_boxes_clear();
#endif
    s_monitor_service.monitor_running = false;
    if (s_monitor_service.exit_sem != NULL) {
        (void)rtos_set_semaphore(&s_monitor_service.exit_sem);
    }
    s_monitor_service.thread = NULL;
    rtos_delete_thread(NULL);
}

static bk_err_t pt_monitor_service_start(void)
{
    bk_err_t ret;

    if (s_monitor_service.monitor_running || s_monitor_service.thread != NULL) {
        return BK_OK;
    }

    ret = pt_monitor_service_prepare_buffers();
    if (ret != BK_OK) {
        LOGE("prepare monitor buffers failed: %d\r\n", ret);
        pt_monitor_service_release_buffers();
        return ret;
    }

    ret = pt_monitor_service_jpeg_init();
    if (ret != BK_OK) {
        pt_monitor_service_jpeg_deinit();
        pt_monitor_service_release_buffers();
        return ret;
    }

    s_monitor_service.stop_request = false;
    s_monitor_service.motion_state = PT_MOTION_STATE_IDLE;
    s_monitor_service.motion_confirm_samples = 0;
    s_monitor_service.motion_still_samples = 0;
    s_monitor_service.motion_last_event_ms = rtos_get_time();
    s_monitor_service.motion_active_since_ms = 0;
    s_monitor_service.cloud_sample_count = 0;
    s_monitor_service.tick_count = 0;
    s_monitor_service.motor_settle_until_ms = 0;
    s_monitor_service.image_change_active = false;
    s_monitor_service.rebase_reads_left = 0;
    if (s_monitor_service.exit_sem != NULL) {
        (void)rtos_deinit_semaphore(&s_monitor_service.exit_sem);
    }
    ret = rtos_init_semaphore(&s_monitor_service.exit_sem, 1);
    if (ret != BK_OK) {
        pt_monitor_service_jpeg_deinit();
        pt_monitor_service_release_buffers();
        LOGE("init monitor exit semaphore failed: %d\r\n", ret);
        return ret;
    }
    ret = rtos_create_thread(&s_monitor_service.thread,
                             BEKEN_DEFAULT_WORKER_PRIORITY,
                             "pt_monitor",
                             (beken_thread_function_t)pt_monitor_service_task,
                             PT_MONITOR_TASK_STACK,
                             NULL);
    if (ret != BK_OK) {
        s_monitor_service.thread = NULL;
        (void)rtos_deinit_semaphore(&s_monitor_service.exit_sem);
        pt_monitor_service_jpeg_deinit();
        pt_monitor_service_release_buffers();
        LOGE("create monitor task failed: %d\r\n", ret);
        return ret;
    }

    LOGI("monitor task start\r\n");
    return BK_OK;
}

static bk_err_t pt_monitor_service_stop(void)
{
    s_monitor_service.stop_request = true;

    if (s_monitor_service.thread != NULL &&
        s_monitor_service.exit_sem != NULL &&
        rtos_get_semaphore(&s_monitor_service.exit_sem,
                           PT_MONITOR_STOP_TIMEOUT_MS) != BK_OK) {
        LOGE("monitor task stop timeout\r\n");
        return BK_ERR_TIMEOUT;
    }
    if (s_monitor_service.exit_sem != NULL) {
        (void)rtos_deinit_semaphore(&s_monitor_service.exit_sem);
    }

    LOGI("monitor task stop\r\n");
    return BK_OK;
}

static bk_err_t pt_monitor_service_image_change(bool begin)
{
    if (begin) {
        s_monitor_service.rebase_reads_left = 0;
        s_monitor_service.image_change_active = true;
        LOGI("pause motion compare for image change\r\n");
    } else {
        s_monitor_service.rebase_reads_left = PT_MONITOR_REBASE_READS;
        s_monitor_service.image_change_active = false;
        LOGI("image change complete, rebase next %u reads\r\n",
             (unsigned int)PT_MONITOR_REBASE_READS);
    }
    return BK_OK;
}

bk_err_t pt_monitor_service_init(void)
{
    if (s_monitor_service.initialized) {
        return BK_OK;
    }

    os_memset(&s_monitor_service, 0, sizeof(s_monitor_service));
    s_monitor_service.initialized = true;
    LOGI("init\r\n");
    return BK_OK;
}

bk_err_t pt_monitor_service_deinit(void)
{
    bk_err_t ret;

    if (!s_monitor_service.initialized) {
        return BK_OK;
    }

    ret = pt_monitor_service_stop();
    if (ret != BK_OK) {
        return ret;
    }
    pt_monitor_service_jpeg_deinit();
    pt_monitor_service_release_buffers();
    pt_person_follow_stop();
    (void)pt_person_detect_set_enabled(false);
    (void)pt_person_detect_deinit();
    s_monitor_service.initialized = false;
    return BK_OK;
}

bk_err_t pt_monitor_service_handle(const pt_command_t *cmd)
{
    if (!s_monitor_service.initialized) {
        return BK_ERR_STATE;
    }
    if (cmd == NULL || cmd->target != PT_SERVICE_MONITOR) {
        return BK_ERR_PARAM;
    }

    switch (cmd->id) {
    case PT_CMD_MONITOR_START:
        return pt_monitor_service_start();

    case PT_CMD_MONITOR_STOP:
        return pt_monitor_service_stop();

    case PT_CMD_MONITOR_IMAGE_CHANGE_BEGIN:
        return pt_monitor_service_image_change(true);

    case PT_CMD_MONITOR_IMAGE_CHANGE_END:
        return pt_monitor_service_image_change(false);

    default:
        LOGW("unhandled cmd=%d\r\n", cmd->id);
        break;
    }

    return BK_OK;
}

bk_err_t pt_monitor_service_set_person_enabled(bool enabled)
{
    if (!s_monitor_service.initialized) {
        return BK_ERR_STATE;
    }
    if (s_person_runtime_enabled == enabled) {
        return BK_OK;
    }

    s_person_runtime_enabled = enabled;
    /* Mode switch: the cloud alarm state is reset by the monitor thread
     * (an extra CLEARED is emitted if ACTIVE) */
    s_motion_reset_needed = true;
    /* Stop follow at the switch instant: the target source changes
     * (frame-diff centroid <-> NPU box center) */
    pt_person_follow_stop();

    if (enabled) {
        s_person_load_failed = false;
        LOGI("person mode -> enabled (NPU model lazy-load, "
             "motion follow -> person follow)\r\n");
    } else {
        LOGI("person mode -> disabled (NPU model lazy-unload, "
             "motion follow active)\r\n");
#if PT_MONITOR_OSD_BOXES
        video_osd_boxes_clear();
#endif
        /* Unload directly when the monitor task is not running;
         * otherwise the monitor loop lazy-unloads it */
        if (!pt_monitor_service_is_running() &&
            pt_person_detect_is_inited()) {
            (void)pt_person_detect_set_enabled(false);
            (void)pt_person_detect_deinit();
        }
    }
    return BK_OK;
}

bk_err_t pt_monitor_service_get_person_enabled(bool *enabled)
{
    if (enabled == NULL) {
        return BK_ERR_PARAM;
    }
    if (!s_monitor_service.initialized) {
        return BK_ERR_STATE;
    }
    *enabled = s_person_runtime_enabled;
    return BK_OK;
}

bk_err_t pt_monitor_service_set_alarm_sound_enabled(bool enabled)
{
    if (!s_monitor_service.initialized) {
        return BK_ERR_STATE;
    }
    if (s_alarm_sound_enabled == enabled) {
        return BK_OK;
    }

    s_alarm_sound_enabled = enabled;
    LOGI("alarm sound -> %s\r\n", enabled ? "enabled" : "disabled");
    if (!enabled) {
        (void)prompt_tone_stop();
    }
    return BK_OK;
}

bk_err_t pt_monitor_service_get_alarm_sound_enabled(bool *enabled)
{
    if (enabled == NULL) {
        return BK_ERR_PARAM;
    }
    if (!s_monitor_service.initialized) {
        return BK_ERR_STATE;
    }
    *enabled = s_alarm_sound_enabled;
    return BK_OK;
}

bool pt_monitor_service_is_running(void)
{
    return s_monitor_service.initialized &&
           (s_monitor_service.monitor_running ||
            s_monitor_service.thread != NULL);
}
