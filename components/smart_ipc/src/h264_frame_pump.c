#include "h264_frame_pump.h"

#include <os/os.h>
#include <common/avdk_pixel_types.h>
#include <driver/aon_rtc.h>

#include "h264_stream_hub.h"
#include "mds_img_manager.h"

#if CONFIG_BK_H264E_DEBUG_SEI
#include "components/bk_encode/bk_h264_debug_sei.h"
#if CONFIG_L2_CACHE_ENABLE || CONFIG_DCACHE
#include "cache.h"
#endif
#endif

#define TAG "h264-pump"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

typedef struct
{
    volatile bool running;
    volatile bool stop_requested;
    beken_thread_t thread;
    beken_semaphore_t stopped_sem;
} h264_frame_pump_context_t;

static h264_frame_pump_context_t s_pump;

static bool h264_frame_has_idr(const uint8_t *data, uint32_t length)
{
    uint32_t pos = 0U;

    while (data != NULL && pos + 4U < length)
    {
        uint32_t prefix = 0U;
        if (data[pos] == 0U && data[pos + 1U] == 0U &&
            data[pos + 2U] == 0U && data[pos + 3U] == 1U)
        {
            prefix = 4U;
        }
        else if (data[pos] == 0U && data[pos + 1U] == 0U &&
                 data[pos + 2U] == 1U)
        {
            prefix = 3U;
        }
        if (prefix != 0U && pos + prefix < length)
        {
            if ((data[pos + prefix] & 0x1FU) == 5U)
            {
                return true;
            }
            pos += prefix + 1U;
        }
        else
        {
            pos++;
        }
    }
    return false;
}

static void h264_frame_pump_entry(beken_thread_arg_t arg)
{
    (void)arg;
    s_pump.running = true;

    while (!s_pump.stop_requested)
    {
        frame_buffer_t *frame =
            (frame_buffer_t *)bk_encoded_complete_data_request(50U);
        if (frame == NULL)
        {
            continue;
        }

#if CONFIG_BK_H264E_DEBUG_SEI
        if (frame->fmt == PIXEL_FMT_H264 && frame->length > 0U)
        {
            uint32_t new_length = bk_h264_debug_sei_append(
                frame->frame, frame->length, frame->size, frame->sequence);
            if (new_length > frame->length)
            {
                frame->length = new_length;
#if CONFIG_L2_CACHE_ENABLE || CONFIG_DCACHE
                flush_dcache(frame->frame, (long)new_length);
#endif
            }
        }
#endif

        if (frame->fmt == PIXEL_FMT_H264 && frame->frame != NULL &&
            frame->length > 0U)
        {
            bk_err_t ret = h264_stream_hub_publish(
                frame->frame,
                frame->length,
                frame->sequence,
                bk_aon_rtc_get_ms(),
                h264_frame_has_idr(frame->frame, frame->length));
            if (ret != BK_OK && ret != BK_ERR_BUSY)
            {
                LOGW("publish failed: %d seq=%u len=%u\n",
                     ret, frame->sequence, frame->length);
            }
        }
        (void)bk_encoded_data_free_request((uint8_t *)frame);
    }

    s_pump.running = false;
    s_pump.thread = NULL;
    rtos_set_semaphore(&s_pump.stopped_sem);
    rtos_delete_thread(NULL);
}

bk_err_t h264_frame_pump_start(void)
{
    bk_err_t ret;

    if (s_pump.running || s_pump.thread != NULL)
    {
        return BK_OK;
    }
    if (!h264_stream_hub_is_ready())
    {
        return BK_ERR_STATE;
    }
    s_pump.stop_requested = false;
    if (rtos_init_semaphore(&s_pump.stopped_sem, 1) != BK_OK)
    {
        return BK_FAIL;
    }
    ret = rtos_create_hsram_thread(
        &s_pump.thread,
        BEKEN_DEFAULT_WORKER_PRIORITY,
        "h264_pump",
        h264_frame_pump_entry,
        4096,
        0);
    if (ret != BK_OK)
    {
        rtos_deinit_semaphore(&s_pump.stopped_sem);
        s_pump.stopped_sem = NULL;
        return ret;
    }

    while (!s_pump.running && s_pump.thread != NULL)
    {
        rtos_delay_milliseconds(1U);
    }
    LOGI("started\n");
    return BK_OK;
}

bk_err_t h264_frame_pump_stop(void)
{
    if (s_pump.thread == NULL && !s_pump.running)
    {
        return BK_OK;
    }
    s_pump.stop_requested = true;
    rtos_get_semaphore(&s_pump.stopped_sem, BEKEN_NEVER_TIMEOUT);
    if (s_pump.stopped_sem != NULL)
    {
        rtos_deinit_semaphore(&s_pump.stopped_sem);
        s_pump.stopped_sem = NULL;
    }
    LOGI("stopped\n");
    return BK_OK;
}

bool h264_frame_pump_is_running(void)
{
    return s_pump.running;
}
