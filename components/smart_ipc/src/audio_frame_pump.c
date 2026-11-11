#include "audio_frame_pump.h"

#include <common/bk_include.h>
#include <components/log.h>
#include <driver/aon_rtc.h>
#include <os/mem.h>
#include <os/os.h>

#include "audio_stream_hub.h"
#include "doorbell_audio_device.h"
#include "network_transfer.h"

#define TAG "audio-pump"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

/* 16 kHz, 16-bit, mono PCM: 32 bytes per millisecond, 640 bytes per 20 ms. */
#define AUDIO_FRAME_PUMP_BYTES_PER_MS (32U)
#define AUDIO_FRAME_PUMP_FRAME_BYTES  (640U)
#define AUDIO_FRAME_PUMP_FRAME_SAMPLES (AUDIO_FRAME_PUMP_FRAME_BYTES / 2U)
#define AUDIO_FRAME_PUMP_STACK        (4096U)
#define AUDIO_FRAME_PUMP_STOP_TIMEOUT_MS (2000U)

#if CONFIG_DOORBELL_AUDIO_SHARED_CAPTURE

/* Only the always-on capture path relies on audio_record. */
#include <audio_record.h>

typedef struct
{
    audio_record_t *record;
    beken_thread_t thread;
    volatile bool running;
    volatile bool stop_requested;
    beken_semaphore_t stopped_sem;
} audio_frame_pump_context_t;

static audio_frame_pump_context_t s_pump;
/* Kept out of the thread stack: both buffer the same fixed 20 ms frame. */
static uint8_t s_pump_frame[AUDIO_FRAME_PUMP_FRAME_BYTES];
static int16_t s_pump_talk_out[AUDIO_FRAME_PUMP_FRAME_SAMPLES];

/*
 * The record frame arrives with no timestamp, so the start time of each split
 * chunk is back-dated from "now" using its byte count. This keeps every chunk
 * aligned to the AON clock used by the video hub, which is what recording uses
 * to sync the two tracks.
 */
static void audio_frame_pump_publish(const uint8_t *data, uint32_t length,
                                     uint64_t now_ms)
{
    uint32_t offset = 0U;

    while (offset < length)
    {
        uint32_t chunk = length - offset;
        uint64_t chunk_start_ms;

        if (chunk > AUDIO_STREAM_HUB_CHUNK_MAX)
        {
            chunk = AUDIO_STREAM_HUB_CHUNK_MAX;
        }
        chunk_start_ms = now_ms -
                         (uint64_t)(length - offset) / AUDIO_FRAME_PUMP_BYTES_PER_MS;
        (void)audio_stream_hub_publish(data + offset, chunk, chunk_start_ms);
        offset += chunk;
    }
}

static void audio_frame_pump_entry(beken_thread_arg_t arg)
{
    (void)arg;
    s_pump.running = true;

    while (!s_pump.stop_requested)
    {
        int read_len = audio_record_read_data(s_pump.record,
                                              (char *)s_pump_frame,
                                              sizeof(s_pump_frame));

        if (read_len <= 0)
        {
            if (s_pump.stop_requested)
            {
                break;
            }
            rtos_delay_milliseconds(5U);
            continue;
        }

        audio_frame_pump_publish(s_pump_frame, (uint32_t)read_len,
                                 bk_aon_rtc_get_ms());

        /* Uplink only exists during a talk session; the mic itself stays on. */
        if (doorbell_audio_is_talking())
        {
            int out_len = doorbell_audio_talk_process(
                (const int16_t *)s_pump_frame,
                s_pump_talk_out,
                (uint32_t)read_len / sizeof(int16_t));

            if (out_len > 0)
            {
                (void)ntwk_trans_audio_send((uint8_t *)s_pump_talk_out,
                                            (uint32_t)out_len,
                                            AUDIO_ENC_TYPE_PCM);
            }
        }
    }

    s_pump.running = false;
    s_pump.thread = NULL;
    rtos_set_semaphore(&s_pump.stopped_sem);
    rtos_delete_thread(NULL);
}

bk_err_t audio_frame_pump_start(void)
{
    audio_record_cfg_t cfg = DEFAULT_AUDIO_RECORD_CONFIG();
    bk_err_t ret;

    if (s_pump.running || s_pump.thread != NULL)
    {
        return BK_OK;
    }

    ret = audio_stream_hub_init(AUDIO_STREAM_HUB_DEFAULT_CHUNKS);
    if (ret != BK_OK)
    {
        LOGE("hub init failed: %d\n", ret);
        return ret;
    }

    cfg.sampRate = 16000;
    cfg.frame_size = AUDIO_FRAME_PUMP_FRAME_BYTES;
    cfg.pool_size = AUDIO_FRAME_PUMP_FRAME_BYTES * 4U;
    s_pump.record = audio_record_create(AUDIO_RECORD_ONBOARD_MIC, &cfg);
    if (s_pump.record == NULL)
    {
        LOGE("record create failed\n");
        (void)audio_stream_hub_deinit();
        return BK_FAIL;
    }

    ret = audio_record_open(s_pump.record);
    if (ret != BK_OK)
    {
        LOGE("record open failed: %d\n", ret);
        (void)audio_record_destroy(s_pump.record);
        s_pump.record = NULL;
        (void)audio_stream_hub_deinit();
        return ret;
    }

    s_pump.stop_requested = false;
    if (rtos_init_semaphore(&s_pump.stopped_sem, 1) != BK_OK)
    {
        (void)audio_record_destroy(s_pump.record);
        s_pump.record = NULL;
        (void)audio_stream_hub_deinit();
        return BK_FAIL;
    }

    ret = rtos_create_hsram_thread(
        &s_pump.thread,
        BEKEN_DEFAULT_WORKER_PRIORITY,
        "audio_pump",
        audio_frame_pump_entry,
        AUDIO_FRAME_PUMP_STACK,
        0);
    if (ret != BK_OK)
    {
        rtos_deinit_semaphore(&s_pump.stopped_sem);
        s_pump.stopped_sem = NULL;
        (void)audio_record_destroy(s_pump.record);
        s_pump.record = NULL;
        (void)audio_stream_hub_deinit();
        return ret;
    }

    while (!s_pump.running && s_pump.thread != NULL)
    {
        rtos_delay_milliseconds(1U);
    }
    LOGI("started\n");
    return BK_OK;
}

bk_err_t audio_frame_pump_stop(void)
{
    if (s_pump.thread == NULL)
    {
        return BK_OK;
    }

    s_pump.stop_requested = true;
    if (rtos_get_semaphore(&s_pump.stopped_sem,
                           AUDIO_FRAME_PUMP_STOP_TIMEOUT_MS) != BK_OK)
    {
        /* Keep the resources for a later retry instead of freeing them under
         * the still running capture thread. */
        LOGE("stop timeout\n");
        return BK_ERR_TIMEOUT;
    }

    if (s_pump.record != NULL)
    {
        (void)audio_record_close(s_pump.record);
        (void)audio_record_destroy(s_pump.record);
        s_pump.record = NULL;
    }
    (void)audio_stream_hub_deinit();
    if (s_pump.stopped_sem != NULL)
    {
        (void)rtos_deinit_semaphore(&s_pump.stopped_sem);
        s_pump.stopped_sem = NULL;
    }
    s_pump.stop_requested = false;

    LOGI("stopped\n");
    return BK_OK;
}
#else
bk_err_t audio_frame_pump_start(void)
{
    /* Always-on capture is disabled for this project. */
    return BK_ERR_STATE;
}

bk_err_t audio_frame_pump_stop(void)
{
    /* Nothing to stop when always-on capture is disabled. */
    return BK_OK;
}
#endif /* CONFIG_DOORBELL_AUDIO_SHARED_CAPTURE */
