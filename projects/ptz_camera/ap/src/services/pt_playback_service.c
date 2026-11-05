#include "pt_playback_service.h"

#include <string.h>

#include <components/bk_frame_buffer.h>
#include <components/log.h>
#include <driver/aon_rtc.h>
#include <os/mem.h>
#include <os/os.h>

#include "doorbell_cmd.h"        /* 命令号 / 播放状态枚举 */
#include "doorbell_devices.h"    /* doorbell_preview_is_on() */
#include "doorbell_jsonrpc.h"    /* JSON-RPC 应答 / 通知辅助 */
#include "modules/mp4lib.h"
#include "modules/wifi.h"        /* bk_wifi_set_wifi_media_mode() */
#include "network_transfer.h"    /* ntwk_trans_video_send */
#include "pt_sd_storage_service.h"

#define TAG "pt_pb"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define PT_PB_TICK_MS            20U
#define PT_PB_PROGRESS_MS        2000U
#define PT_PB_THREAD_STACK       4096U
#define PT_PB_STOP_WAIT_MS       3000U

/* Annex-B SPS/PPS 前缀预留区（4 字节对齐，供 ntwk 分片层按字拷贝）。 */
#define PT_PB_PARAM_MAX          512U
/* 单个 H264 样本上限，取编码器输出上限。 */
#ifndef CONFIG_BK_ENCODER_H264_MAX_OUTPUT_BUFFER
#define CONFIG_BK_ENCODER_H264_MAX_OUTPUT_BUFFER 460800
#endif
#define PT_PB_SAMPLE_MAX         ((uint32_t)CONFIG_BK_ENCODER_H264_MAX_OUTPUT_BUFFER)
/* 转换 buffer：前缀预留 + 样本 + 尾部 4 字节对齐余量。 */
#define PT_PB_BUF_SIZE           (PT_PB_PARAM_MAX + PT_PB_SAMPLE_MAX + 8U)

/* 段边界重叠 / 空档判定容差（秒）。 */
#define PT_PB_GAP_TOL_SEC        2U
/* 单次 SEEK 相邻段检索窗口（秒）。 */
#define PT_PB_SEEK_WINDOW_SEC    86400U
/* SEEK 候选段检索上限（超出按截断尽力而为）。 */
#define PT_PB_SEEK_MAX_SEG       2048U
/* QUERY_DAYS 日期上限（4 字节/天）。 */
#define PT_PB_DAYS_MAX           512U
/* QUERY_RANGE 单次窗口上限（秒）。 */
#define PT_PB_RANGE_MAX_SEC      86400U

typedef struct {
    mp4_t *mp4;
    char path[PT_RECORD_MAX_PATH];
    uint32_t utc_start;
    uint32_t frames;
    double fps;
    uint32_t next_sample;
    uint32_t play_start_sample;
    uint64_t throttle_base_ms;
    uint32_t utc_last;
    uint32_t sequence;                 /* 连续递增，8 位回绕，跨段不重置 */
    uint8_t param[PT_PB_PARAM_MAX];    /* Annex-B 格式 SPS/PPS 前缀 */
    uint32_t param_len;
} pt_pb_seg_t;

typedef struct {
    bool initialized;
    beken_thread_t thread;
    beken_semaphore_t exit_sem;
    beken_semaphore_t start_sem;       /* 发送线程完成 buffer 分配后置位 */
    volatile bool start_ok;            /* 发送线程启动自检结果 */
    volatile bool session_active;
    volatile bool stop_req;
    volatile bool seek_req;
    volatile uint32_t seek_target;
    volatile bool pause_req;
    volatile bool resume_req;
    volatile bool paused;
    volatile uint32_t utc_current;
} pt_pb_ctx_t;

static pt_pb_ctx_t s_pb;

static uint32_t pt_pb_now_ms(void)
{
    return (uint32_t)bk_aon_rtc_get_ms();
}

/* ---------------- JSON-RPC 上报 ---------------- */

/* 事件通知（设备→APP，无 id）。 */
static void pt_pb_notify_u32(const char *method, const char *key, uint32_t value)
{
    cJSON *params = cJSON_CreateObject();

    if (params == NULL) {
        return;
    }
    cJSON_AddNumberToObject(params, key, (double)value);
    (void)doorbell_jsonrpc_send_notify(method, params);
}

static void pt_pb_notify_gap(uint32_t gap_begin, uint32_t gap_end, uint32_t utc_resume)
{
    cJSON *params = cJSON_CreateObject();

    if (params == NULL) {
        return;
    }
    cJSON_AddNumberToObject(params, "gapBegin", (double)gap_begin);
    cJSON_AddNumberToObject(params, "gapEnd", (double)gap_end);
    cJSON_AddNumberToObject(params, "utcResume", (double)utc_resume);
    (void)doorbell_jsonrpc_send_notify("doorbell.notify.playback.gapSkip", params);
}

static void pt_pb_notify_segment_switch(uint32_t utc_start, uint32_t utc_end)
{
    cJSON *params = cJSON_CreateObject();

    if (params == NULL) {
        return;
    }
    cJSON_AddNumberToObject(params, "utcStart", (double)utc_start);
    cJSON_AddNumberToObject(params, "utcEnd", (double)utc_end);
    (void)doorbell_jsonrpc_send_notify("doorbell.notify.playback.segmentSwitch", params);
}

/* 命令应答：status 为 EVT_STATUS_*，与 ipc_device_ctrl_status_t 数值一致。 */
static void pt_pb_reply(cJSON *id, uint8_t status, cJSON *result)
{
    (void)doorbell_rpc_send_ctrl_status(id, (ipc_device_ctrl_status_t)status, result);
}

/* ---------------- 索引辅助 ---------------- */

static uint32_t *pt_pb_collect_utc(uint32_t begin, uint32_t end, size_t *out_count)
{
    size_t cap = 512U;

    *out_count = 0U;
    while (cap <= PT_PB_SEEK_MAX_SEG) {
        uint32_t *list = (uint32_t *)psram_malloc(cap * sizeof(uint32_t));
        bk_err_t ret;

        if (list == NULL) {
            return NULL;
        }
        ret = pt_sd_storage_query_utc_list(begin, end, list, cap, out_count);
        if (ret == BK_ERR_NO_MEM) {
            psram_free(list);
            cap *= 2U;
            continue;
        }
        return list;
    }
    return NULL;
}

/* 查找 target 之前（forward=false 取最大）/ 之后（true 取最小）最近的一段。 */
static bool pt_pb_find_neighbor(uint32_t base, bool forward, uint32_t *out)
{
    uint32_t begin;
    uint32_t end;
    size_t count = 0;
    uint32_t *list;
    bool found = false;

    if (forward) {
        begin = base + 1U;
        end = base + PT_PB_SEEK_WINDOW_SEC;
    } else {
        begin = (base > PT_PB_SEEK_WINDOW_SEC) ? base - PT_PB_SEEK_WINDOW_SEC : 0U;
        end = base;
    }
    list = pt_pb_collect_utc(begin, end, &count);
    if (list == NULL) {
        return false;
    }
    if (count > 0U) {
        *out = forward ? list[0] : list[count - 1U];
        found = true;
    }
    psram_free(list);
    return found;
}

/* ---------------- 段打开 / 关闭 ---------------- */

static void pt_pb_build_params(pt_pb_seg_t *seg)
{
    const uint8_t *avcc;
    uint32_t avcc_size = 0;
    uint32_t out = 0;
    uint32_t pos;
    uint8_t nsps;
    uint8_t npps;
    uint8_t i;

    seg->param_len = 0U;
    avcc = MP4_video_codec_config(seg->mp4, &avcc_size);
    if (avcc == NULL || avcc_size < 7U) {
        return;
    }
    /* AVCDecoderConfigurationRecord：[0..4] 固定头，[5] SPS 数量，随后 SPS 列表，
     * 再 PPS 数量与 PPS 列表（见 mp4lib_write.c 写入侧布局）。 */
    pos = 5U;
    nsps = avcc[pos++] & 0x1FU;
    for (i = 0U; i < nsps; i++) {
        uint16_t nal_len;

        if (pos + 2U > avcc_size) {
            break;
        }
        nal_len = (uint16_t)((avcc[pos] << 8) | avcc[pos + 1U]);
        pos += 2U;
        if (pos + nal_len > avcc_size ||
            out + 4U + nal_len > sizeof(seg->param)) {
            break;
        }
        seg->param[out++] = 0x00;
        seg->param[out++] = 0x00;
        seg->param[out++] = 0x00;
        seg->param[out++] = 0x01;
        os_memcpy(seg->param + out, avcc + pos, nal_len);
        out += nal_len;
        pos += nal_len;
    }
    if (pos >= avcc_size) {
        seg->param_len = out;
        return;
    }
    npps = avcc[pos++];
    for (i = 0U; i < npps; i++) {
        uint16_t nal_len;

        if (pos + 2U > avcc_size) {
            break;
        }
        nal_len = (uint16_t)((avcc[pos] << 8) | avcc[pos + 1U]);
        pos += 2U;
        if (pos + nal_len > avcc_size ||
            out + 4U + nal_len > sizeof(seg->param)) {
            break;
        }
        seg->param[out++] = 0x00;
        seg->param[out++] = 0x00;
        seg->param[out++] = 0x00;
        seg->param[out++] = 0x01;
        os_memcpy(seg->param + out, avcc + pos, nal_len);
        out += nal_len;
        pos += nal_len;
    }
    seg->param_len = out;
}

static bool pt_pb_open_segment(pt_pb_seg_t *seg, uint32_t utc_start)
{
    pt_record_file_mode_t mode = PT_RECORD_FILE_EVENT;
    double fps;

    if (pt_sd_storage_find_segment(utc_start, seg->path, sizeof(seg->path),
                                   &mode) != BK_OK) {
        LOGW("segment %u not found\n", (unsigned int)utc_start);
        return false;
    }
    seg->mp4 = MP4_open_input_file(seg->path, 1, MP4_MEM_PSRAM);
    if (seg->mp4 == NULL) {
        LOGE("open mp4 failed: %s\n", seg->path);
        seg->path[0] = '\0';
        return false;
    }
    seg->utc_start = utc_start;
    seg->frames = MP4_video_frames(seg->mp4);
    fps = MP4_video_frame_rate(seg->mp4);
    seg->fps = (fps > 0.0) ? fps : 20.0;
    pt_pb_build_params(seg);
    pt_sd_storage_acquire_file(seg->path);
    LOGI("open segment: utc=%u frames=%u fps=%u.%u param=%u\n",
         (unsigned int)utc_start, (unsigned int)seg->frames,
         (unsigned int)seg->fps, (unsigned int)(seg->fps * 10) % 10,
         (unsigned int)seg->param_len);
    return true;
}

static void pt_pb_close_segment(pt_pb_seg_t *seg)
{
    if (seg->mp4 != NULL) {
        (void)MP4_close_input_file(seg->mp4);
        seg->mp4 = NULL;
    }
    if (seg->path[0] != '\0') {
        pt_sd_storage_release_file(seg->path);
        seg->path[0] = '\0';
    }
    seg->frames = 0U;
    seg->next_sample = 0U;
}

static uint32_t pt_pb_seg_end(const pt_pb_seg_t *seg)
{
    if (seg->fps <= 0.0) {
        return seg->utc_start;
    }
    return seg->utc_start + (uint32_t)((double)seg->frames / seg->fps);
}

static uint32_t pt_pb_align_sample(const pt_pb_seg_t *seg, uint32_t target)
{
    uint32_t sample;
    uint32_t aligned;

    if (target <= seg->utc_start) {
        return 0U;
    }
    sample = (uint32_t)((double)(target - seg->utc_start) * seg->fps);
    if (sample >= seg->frames) {
        sample = (seg->frames > 0U) ? seg->frames - 1U : 0U;
    }
    aligned = MP4_find_prev_video_sync_sample(seg->mp4, sample);
    return (aligned < seg->frames) ? aligned : sample;
}

/* ---------------- AVCC → Annex-B ---------------- */

/* 4 字节长度前缀原位替换为 4 字节起始码；尺寸不变。 */
static bool pt_pb_avcc_to_annexb(uint8_t *buf, uint32_t len)
{
    uint32_t pos = 0U;

    if (len < 4U) {
        return false;
    }
    while (pos + 4U <= len) {
        uint32_t nal_len = ((uint32_t)buf[pos] << 24) |
                           ((uint32_t)buf[pos + 1U] << 16) |
                           ((uint32_t)buf[pos + 2U] << 8) |
                           (uint32_t)buf[pos + 3U];

        if (nal_len == 0U || pos + 4U + nal_len > len) {
            return false;
        }
        buf[pos] = 0x00;
        buf[pos + 1U] = 0x00;
        buf[pos + 2U] = 0x00;
        buf[pos + 3U] = 0x01;
        pos += 4U + nal_len;
    }
    return pos == len;
}

/* ---------------- 发送 ---------------- */

static uint32_t pt_pb_throttle_delay(const pt_pb_seg_t *seg, uint32_t sample)
{
    uint64_t expect;
    uint64_t elapsed;

    if (sample <= seg->play_start_sample) {
        return 0U;
    }
    expect = (uint64_t)((double)(sample - seg->play_start_sample) * 1000.0 / seg->fps);
    elapsed = (uint64_t)pt_pb_now_ms() - seg->throttle_base_ms;
    if (expect > elapsed) {
        return (uint32_t)(expect - elapsed);
    }
    return 0U;
}

/* 发送一段内的下一个样本；返回 false 表示段结束或不可恢复错误。 */
static bool pt_pb_send_sample(pt_pb_seg_t *seg, uint8_t *buf)
{
    uint32_t sample = seg->next_sample;
    uint32_t size = 0;
    uint8_t *raw = buf + PT_PB_PARAM_MAX;
    uint8_t *frame_ptr;
    uint32_t out_len;
    uint32_t n;
    uint32_t delay;
    bool is_idr;
    frame_buffer_t fv;

    if (sample >= seg->frames) {
        return false;
    }
    /* 读前先取样本大小，避免 buffer 不足被静默截断。 */
    if (MP4_set_video_read_index(seg->mp4, sample, &size) != 0) {
        LOGW("read index failed at sample %u\n", (unsigned int)sample);
        return false;
    }
    if (size == 0U || size > PT_PB_SAMPLE_MAX) {
        LOGW("sample %u size %u out of range\n", (unsigned int)sample,
             (unsigned int)size);
        return false;
    }
    n = MP4_read_next_video_sample(seg->mp4, raw, PT_PB_SAMPLE_MAX);
    if (n == 0U) {
        LOGW("read sample %u failed\n", (unsigned int)sample);
        return false;
    }
    if (!pt_pb_avcc_to_annexb(raw, n)) {
        /* 样本损坏：跳过该帧，不中断整段。 */
        LOGW("sample %u convert failed\n", (unsigned int)sample);
        seg->next_sample = sample + 1U;
        return true;
    }
    is_idr = ((raw[4] & 0x1FU) == 0x05U);   /* AVCC 首 NAL 头在偏移 4 */

    if (is_idr && seg->param_len > 0U) {
        /* 段独立 SPS/PPS 前缀拼在样本之前。输出起点必须是 4 字节
         * 对齐的 buf（分片层按字拷贝），故先把样本後移 param_len 再写前缀。 */
        os_memmove(buf + seg->param_len, raw, n);
        os_memcpy(buf, seg->param, seg->param_len);
        frame_ptr = buf;
        out_len = seg->param_len + n;
    } else {
        frame_ptr = raw;
        out_len = n;
    }

    delay = pt_pb_throttle_delay(seg, sample);
    if (delay > 0U) {
        rtos_delay_milliseconds(delay);
    }

    os_memset(&fv, 0, sizeof(fv));
    fv.fmt = PIXEL_FMT_H264;
    fv.frame = frame_ptr;
    fv.length = out_len;
    fv.size = out_len;
    fv.sequence = seg->sequence++;
    fv.h264_type = is_idr ? 0U : 1U;
    (void)ntwk_trans_video_send((uint8_t *)&fv, out_len, IMAGE_H264);

    seg->next_sample = sample + 1U;
    seg->utc_last = seg->utc_start + (uint32_t)((double)sample / seg->fps);
    s_pb.utc_current = seg->utc_last;   /* 供进度 / 状态上报 */
    return true;
}

static void pt_pb_begin_play(pt_pb_seg_t *seg, uint32_t start_sample)
{
    seg->next_sample = start_sample;
    seg->play_start_sample = start_sample;
    seg->throttle_base_ms = pt_pb_now_ms();
    seg->utc_last = seg->utc_start + (uint32_t)((double)start_sample / seg->fps);
}

/* 当前段播完，按当天范围自动接力下一段。 */
static void pt_pb_advance(pt_pb_seg_t *seg, uint8_t *frame_buf)
{
    uint32_t cur_end = pt_pb_seg_end(seg);
    uint32_t cur_day = seg->utc_start / PT_PB_SEEK_WINDOW_SEC;
    uint32_t next = 0U;

    (void)frame_buf;
    if (!pt_pb_find_neighbor(seg->utc_start, true, &next) ||
        (next / PT_PB_SEEK_WINDOW_SEC) != cur_day) {
        /* 当天无更多可播段：保持暂停（非报错）。 */
        s_pb.utc_current = cur_end;
        s_pb.paused = true;
        pt_pb_notify_u32("doorbell.notify.playback.paused", "utc", s_pb.utc_current);
        pt_pb_close_segment(seg);
        return;
    }

    pt_pb_close_segment(seg);
    if (!pt_pb_open_segment(seg, next)) {
        s_pb.paused = true;
        pt_pb_close_segment(seg);
        pt_pb_notify_u32("doorbell.notify.playback.paused", "utc", s_pb.utc_current);
        return;
    }
    pt_pb_begin_play(seg, 0U);
    s_pb.utc_current = next;
    if (next > cur_end + PT_PB_GAP_TOL_SEC) {
        pt_pb_notify_gap(cur_end, next, next);
    }
    pt_pb_notify_segment_switch(next, pt_pb_seg_end(seg));
}

/* SEEK：唯一定位 / 起播入口。 */
static void pt_pb_do_seek(pt_pb_seg_t *seg, uint32_t target, uint8_t *frame_buf)
{
    bool paused_mode = s_pb.paused;
    uint32_t prev = 0U;
    uint32_t next = 0U;
    uint32_t gap_begin = 0U;
    bool need_gap = false;

    pt_pb_close_segment(seg);

    if (pt_pb_find_neighbor(target, false, &prev) &&
        pt_pb_open_segment(seg, prev)) {
        uint32_t end = pt_pb_seg_end(seg);

        if (target < end) {
            uint32_t start = pt_pb_align_sample(seg, target);

            pt_pb_begin_play(seg, start);
            s_pb.utc_current = seg->utc_start +
                               (uint32_t)((double)start / seg->fps);
            pt_pb_notify_u32("doorbell.notify.playback.ready", "utc", s_pb.utc_current);
            if (paused_mode) {
                (void)pt_pb_send_sample(seg, frame_buf);   /* 定格一帧 */
            }
            return;
        }
        gap_begin = end;
        need_gap = true;
        pt_pb_close_segment(seg);
    }

    if (pt_pb_find_neighbor(target, true, &next) &&
        pt_pb_open_segment(seg, next)) {
        pt_pb_begin_play(seg, 0U);
        s_pb.utc_current = next;
        if (need_gap) {
            pt_pb_notify_gap(gap_begin, next, next);
        }
        pt_pb_notify_u32("doorbell.notify.playback.ready", "utc", s_pb.utc_current);
        if (paused_mode) {
            (void)pt_pb_send_sample(seg, frame_buf);
        }
        return;
    }

    /* 无更多可播段：保持暂停。 */
    s_pb.paused = true;
    pt_pb_notify_u32("doorbell.notify.playback.paused", "utc", s_pb.utc_current);
}

/* ---------------- 发送线程 ---------------- */

static void pt_pb_thread(void *arg)
{
    uint8_t *frame_buf = NULL;
    pt_pb_seg_t *seg = NULL;
    uint32_t last_progress_ms;

    (void)arg;
    /* 转换 buffer 约 450KB，超出 AP PSRAM 堆（约 388KB），改从 PSRAM UNCODED slab 申请。 */
    frame_buf = (uint8_t *)bk_frame_buffer_malloc(MEM_SLAB_HEAP_UNCODED, PT_PB_BUF_SIZE);
    seg = (pt_pb_seg_t *)psram_malloc(sizeof(pt_pb_seg_t));
    if (frame_buf == NULL || seg == NULL) {
        LOGE("playback buffer alloc failed\n");
        s_pb.start_ok = false;
        if (s_pb.start_sem != NULL) {
            (void)rtos_set_semaphore(&s_pb.start_sem);
        }
        goto exit;
    }
    os_memset(seg, 0, sizeof(*seg));
    /* buffer 就绪后再让 START 应答返回成功。 */
    s_pb.start_ok = true;
    if (s_pb.start_sem != NULL) {
        (void)rtos_set_semaphore(&s_pb.start_sem);
    }
    last_progress_ms = pt_pb_now_ms();

    while (!s_pb.stop_req) {
        if (s_pb.seek_req) {
            uint32_t target = s_pb.seek_target;

            s_pb.seek_req = false;
            pt_pb_do_seek(seg, target, frame_buf);
            last_progress_ms = pt_pb_now_ms();
        }
        if (s_pb.stop_req) {
            break;
        }
        if (s_pb.pause_req) {
            s_pb.pause_req = false;
            s_pb.paused = true;
            pt_pb_notify_u32("doorbell.notify.playback.paused", "utc", s_pb.utc_current);
        }
        if (s_pb.resume_req) {
            s_pb.resume_req = false;
            s_pb.paused = false;
            if (seg->mp4 != NULL) {
                seg->play_start_sample = seg->next_sample;
                seg->throttle_base_ms = pt_pb_now_ms();
            }
        }
        /* SD 拔出：结束当前会话，上报错误。 */
        if (seg->mp4 != NULL && !pt_sd_storage_is_ready()) {
            LOGE("SD removed during playback\n");
            pt_pb_close_segment(seg);
            s_pb.paused = true;
            (void)doorbell_jsonrpc_send_notify("doorbell.notify.playback.error", NULL);
            continue;
        }
        if (s_pb.paused || seg->mp4 == NULL) {
            rtos_delay_milliseconds(PT_PB_TICK_MS);
            continue;
        }
        if (seg->next_sample >= seg->frames) {
            pt_pb_advance(seg, frame_buf);
        } else if (!pt_pb_send_sample(seg, frame_buf)) {
            pt_pb_advance(seg, frame_buf);
        }
        if (pt_pb_now_ms() - last_progress_ms >= PT_PB_PROGRESS_MS) {
            last_progress_ms = pt_pb_now_ms();
            if (!s_pb.paused) {
                pt_pb_notify_u32("doorbell.notify.playback.progress", "utc",
                                 s_pb.utc_current);
            }
        }
    }

exit:
    if (seg != NULL) {
        pt_pb_close_segment(seg);
        psram_free(seg);
    }
    if (frame_buf != NULL) {
        bk_frame_buffer_free(frame_buf);
    }
    /* 收尾由发送线程退出路径完成。 */
    bk_wifi_set_wifi_media_mode(false);
    s_pb.session_active = false;
    s_pb.thread = NULL;
    if (s_pb.exit_sem != NULL) {
        (void)rtos_set_semaphore(&s_pb.exit_sem);
    }
    rtos_delete_thread(NULL);
}

static bk_err_t pt_pb_thread_start(void)
{
    /* 清掉上一次会话可能残留的退出/启动信号。 */
    while (rtos_get_semaphore(&s_pb.exit_sem, 0) == BK_OK) {
    }
    while (rtos_get_semaphore(&s_pb.start_sem, 0) == BK_OK) {
    }
    s_pb.stop_req = false;
    s_pb.seek_req = false;
    s_pb.pause_req = false;
    s_pb.resume_req = false;
    s_pb.paused = false;
    s_pb.utc_current = 0U;
    s_pb.start_ok = false;
    ntwk_trans_chan_abort(NTWK_TRANS_CHAN_VIDEO, false);
    bk_wifi_set_wifi_media_mode(true);
    s_pb.session_active = true;
    if (rtos_create_thread(&s_pb.thread, BEKEN_DEFAULT_WORKER_PRIORITY, "pt_pb",
                           pt_pb_thread, PT_PB_THREAD_STACK, NULL) != BK_OK) {
        s_pb.session_active = false;
        bk_wifi_set_wifi_media_mode(false);
        LOGE("create playback thread failed\n");
        return BK_FAIL;
    }
    /* 等发送线程完成 buffer 分配再回 START，避免分配失败仍上报成功。 */
    if (rtos_get_semaphore(&s_pb.start_sem, PT_PB_STOP_WAIT_MS) != BK_OK ||
        !s_pb.start_ok) {
        LOGE("playback thread start failed\n");
        pt_playback_service_stop();
        return BK_FAIL;
    }
    return BK_OK;
}

void pt_playback_service_stop(void)
{
    if (!s_pb.session_active) {
        return;
    }
    s_pb.stop_req = true;
    s_pb.seek_req = false;
    /* 先打断阻塞中的发送，再等待线程退出。 */
    ntwk_trans_chan_abort(NTWK_TRANS_CHAN_VIDEO, true);
    (void)rtos_get_semaphore(&s_pb.exit_sem, PT_PB_STOP_WAIT_MS);
    s_pb.session_active = false;
    LOGI("playback stopped\n");
}

bool pt_playback_service_is_active(void)
{
    return s_pb.session_active;
}

/* ---------------- 命令分发 ---------------- */

/* QUERY_DAYS: result = { "days": [YYYYMMDD, ...] }。 */
static void pt_pb_handle_query_days(cJSON *id)
{
    uint32_t *days;
    size_t count = 0U;
    size_t i;
    cJSON *result;
    cJSON *arr;

    if (!pt_sd_storage_is_ready()) {
        pt_pb_reply(id, EVT_STATUS_NOT_READY, NULL);
        return;
    }
    days = (uint32_t *)psram_malloc(PT_PB_DAYS_MAX * sizeof(uint32_t));
    if (days == NULL) {
        pt_pb_reply(id, EVT_STATUS_ERROR, NULL);
        return;
    }
    (void)pt_sd_storage_query_days(days, PT_PB_DAYS_MAX, &count);

    result = cJSON_CreateObject();
    arr = cJSON_CreateArray();
    if (result == NULL || arr == NULL) {
        cJSON_Delete(result);
        cJSON_Delete(arr);
        psram_free(days);
        pt_pb_reply(id, EVT_STATUS_ERROR, NULL);
        return;
    }
    for (i = 0U; i < count; i++) {
        cJSON_AddItemToArray(arr, cJSON_CreateNumber((double)days[i]));
    }
    cJSON_AddItemToObject(result, "days", arr);
    psram_free(days);
    pt_pb_reply(id, EVT_STATUS_OK, result);
}

/* QUERY_RANGE: params = { "start": u32, "end": u32 };
 * result = { "segments": [utc_start, ...] }。 */
static void pt_pb_handle_query_range(cJSON *id, cJSON *params)
{
    cJSON *js = params ? cJSON_GetObjectItem(params, "start") : NULL;
    cJSON *je = params ? cJSON_GetObjectItem(params, "end") : NULL;
    uint32_t begin;
    uint32_t end;
    uint32_t *list;
    size_t count = 0U;
    size_t i;
    cJSON *result;
    cJSON *arr;

    if (js == NULL || je == NULL || !cJSON_IsNumber(js) || !cJSON_IsNumber(je)) {
        pt_pb_reply(id, EVT_STATUS_INVALID_PARAM, NULL);
        return;
    }
    begin = (uint32_t)js->valuedouble;
    end = (uint32_t)je->valuedouble;
    if (end < begin || (end - begin) > PT_PB_RANGE_MAX_SEC) {
        pt_pb_reply(id, EVT_STATUS_INVALID_PARAM, NULL);
        return;
    }
    if (!pt_sd_storage_is_ready()) {
        pt_pb_reply(id, EVT_STATUS_NOT_READY, NULL);
        return;
    }
    list = pt_pb_collect_utc(begin, end, &count);
    if (list == NULL) {
        pt_pb_reply(id, EVT_STATUS_ERROR, NULL);
        return;
    }

    result = cJSON_CreateObject();
    arr = cJSON_CreateArray();
    if (result == NULL || arr == NULL) {
        cJSON_Delete(result);
        cJSON_Delete(arr);
        psram_free(list);
        pt_pb_reply(id, EVT_STATUS_ERROR, NULL);
        return;
    }
    for (i = 0U; i < count; i++) {
        cJSON_AddItemToArray(arr, cJSON_CreateNumber((double)list[i]));
    }
    cJSON_AddItemToObject(result, "segments", arr);
    psram_free(list);
    pt_pb_reply(id, EVT_STATUS_OK, result);
}

static void pt_pb_handle_start(cJSON *id)
{
    uint8_t status;

    if (s_pb.session_active) {
        status = EVT_STATUS_OK;                 /* 幂等 */
    } else if (doorbell_preview_is_on()) {
        status = EVT_STATUS_BUSY;               /* 与直播互斥 */
    } else if (!pt_sd_storage_is_ready()) {
        status = EVT_STATUS_NOT_READY;
    } else if (pt_pb_thread_start() != BK_OK) {
        status = EVT_STATUS_ERROR;
    } else {
        status = EVT_STATUS_OK;
    }
    pt_pb_reply(id, status, NULL);
}

/* SEEK: params = { "utc": u32 }。 */
static void pt_pb_handle_seek(cJSON *id, cJSON *params)
{
    cJSON *ju = params ? cJSON_GetObjectItem(params, "utc") : NULL;
    uint32_t target;

    if (ju == NULL || !cJSON_IsNumber(ju)) {
        pt_pb_reply(id, EVT_STATUS_INVALID_PARAM, NULL);
        return;
    }
    if (!s_pb.session_active) {
        pt_pb_reply(id, EVT_STATUS_ERROR, NULL);
        return;
    }
    target = (uint32_t)ju->valuedouble;
    s_pb.seek_target = target;
    s_pb.seek_req = true;
    pt_pb_reply(id, EVT_STATUS_OK, NULL);
}

/* GET_STATUS: result = { "state": "idle"|"playing"|"paused", "utc": u32 }。 */
static void pt_pb_handle_get_status(cJSON *id)
{
    const char *state;
    cJSON *result;

    if (!s_pb.session_active) {
        state = "idle";
    } else if (s_pb.paused) {
        state = "paused";
    } else {
        state = "playing";
    }
    result = cJSON_CreateObject();
    if (result == NULL) {
        pt_pb_reply(id, EVT_STATUS_ERROR, NULL);
        return;
    }
    cJSON_AddStringToObject(result, "state", state);
    cJSON_AddNumberToObject(result, "utc", (double)s_pb.utc_current);
    pt_pb_reply(id, EVT_STATUS_OK, result);
}

void pt_playback_service_cmd_query_days(void *params, void *id)
{
    (void)params;
    pt_pb_handle_query_days((cJSON *)id);
}

void pt_playback_service_cmd_query_range(void *params, void *id)
{
    pt_pb_handle_query_range((cJSON *)id, (cJSON *)params);
}

void pt_playback_service_cmd_start(void *params, void *id)
{
    (void)params;
    pt_pb_handle_start((cJSON *)id);
}

void pt_playback_service_cmd_seek(void *params, void *id)
{
    pt_pb_handle_seek((cJSON *)id, (cJSON *)params);
}

void pt_playback_service_cmd_pause(void *params, void *id)
{
    cJSON *json_id = (cJSON *)id;

    (void)params;
    if (!s_pb.session_active) {
        pt_pb_reply(json_id, EVT_STATUS_ERROR, NULL);
    } else {
        s_pb.pause_req = true;
        pt_pb_reply(json_id, EVT_STATUS_OK, NULL);
    }
}

void pt_playback_service_cmd_resume(void *params, void *id)
{
    cJSON *json_id = (cJSON *)id;

    (void)params;
    if (!s_pb.session_active) {
        pt_pb_reply(json_id, EVT_STATUS_ERROR, NULL);
    } else {
        s_pb.resume_req = true;
        pt_pb_reply(json_id, EVT_STATUS_OK, NULL);
    }
}

void pt_playback_service_cmd_stop(void *params, void *id)
{
    cJSON *json_id = (cJSON *)id;

    (void)params;
    if (!s_pb.session_active) {
        pt_pb_reply(json_id, EVT_STATUS_ALREADY, NULL);
    } else {
        pt_playback_service_stop();
        pt_pb_reply(json_id, EVT_STATUS_OK, NULL);
    }
}

void pt_playback_service_cmd_get_status(void *params, void *id)
{
    (void)params;
    pt_pb_handle_get_status((cJSON *)id);
}

/* ---------------- 生命周期 ---------------- */

bk_err_t pt_playback_service_init(void)
{
    if (s_pb.initialized) {
        return BK_OK;
    }
    os_memset(&s_pb, 0, sizeof(s_pb));
    if (rtos_init_semaphore(&s_pb.exit_sem, 1) != BK_OK) {
        return BK_FAIL;
    }
    if (rtos_init_semaphore(&s_pb.start_sem, 1) != BK_OK) {
        (void)rtos_deinit_semaphore(&s_pb.exit_sem);
        s_pb.exit_sem = NULL;
        return BK_FAIL;
    }
    s_pb.initialized = true;
    LOGI("playback service ready\n");
    return BK_OK;
}

bk_err_t pt_playback_service_deinit(void)
{
    if (!s_pb.initialized) {
        return BK_OK;
    }
    pt_playback_service_stop();
    if (s_pb.exit_sem != NULL) {
        (void)rtos_deinit_semaphore(&s_pb.exit_sem);
        s_pb.exit_sem = NULL;
    }
    if (s_pb.start_sem != NULL) {
        (void)rtos_deinit_semaphore(&s_pb.start_sem);
        s_pb.start_sem = NULL;
    }
    os_memset(&s_pb, 0, sizeof(s_pb));
    return BK_OK;
}
