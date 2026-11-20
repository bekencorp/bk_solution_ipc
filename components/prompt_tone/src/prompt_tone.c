#include "prompt_tone.h"

#include <stdint.h>

#include <common/bk_include.h>
#include <components/bk_audio/audio_pipeline/audio_pipeline.h>
#include <components/bk_audio/audio_streams/onboard_speaker_stream_v2.h>
#include <components/bk_audio/audio_streams/raw_stream.h>
#include <components/log.h>
#include <driver/gpio_types.h>
#include <os/os.h>
#include <os/str.h>

#include "audio_output.h"
#include "prompt_tone_data.h"

#define TAG "prompt_tone"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define PROMPT_TONE_TASK_STACK       4096
#define PROMPT_TONE_PA_GPIO          GPIO_55
#define PROMPT_TONE_PA_ON_LEVEL      1
#define PROMPT_TONE_PA_ON_DELAY_MS   2
#define PROMPT_TONE_DRAIN_MS         60
#define PROMPT_TONE_WAIT_STEP_MS     10
#define PROMPT_TONE_QUEUE_DEPTH      3
#define PROMPT_TONE_BITS             16
#define PROMPT_TONE_CHANNELS         1
/* Speaker arbitration timeouts.  A one-shot tone gives up immediately, the
 * siren loop waits for a running tone to finish, and the loop stop wait is
 * bounded so the policy layer never blocks on a wedged DAC. */
#define PROMPT_TONE_TONE_ACQUIRE_MS  500
#define PROMPT_TONE_SIREN_ACQUIRE_MS 3000
#define PROMPT_TONE_LOOP_STOP_MS     500
#define PROMPT_TONE_LOOP_GAP_MS      200
#define PROMPT_TONE_LOOP_STEP_MS     20
/* Longer than the speaker ring (~81 ms at 16 kHz mono 16 bit) so that the
 * tail of the last fragment is really played out before the device closes. */
#define PROMPT_TONE_LOOP_DRAIN_MS    120

typedef struct {
    const uint8_t *data;
    uint32_t size;
    uint32_t sample_rate;
    const char *name;
} prompt_tone_desc_t;

typedef struct {
    audio_pipeline_handle_t pipeline;
    audio_element_handle_t raw_stream;
    audio_element_handle_t speaker;
    bool started;
} prompt_tone_device_t;

typedef struct {
    beken_thread_t thread;
    beken_mutex_t lock;
    volatile bool initialized;
    volatile bool busy;
    volatile bool stop_requested;
    prompt_tone_id_t queue[PROMPT_TONE_QUEUE_DEPTH];
    uint8_t queue_head;
    uint8_t queue_tail;
    uint8_t queue_count;
} prompt_tone_ctx_t;

/* Looping session (siren).  One device is opened for the whole session and the
 * PCM fragment is fed repeatedly with a short silent gap in between. */
typedef struct {
    beken_thread_t thread;
    beken_mutex_t lock;          /* serializes loop start / stop */
    volatile bool active;
    volatile bool stop_requested;
    prompt_tone_id_t tone;
    uint32_t max_ms;
    prompt_tone_device_t *dev;
} prompt_tone_loop_ctx_t;

static prompt_tone_ctx_t s_prompt_tone;
static prompt_tone_loop_ctx_t s_prompt_tone_loop;
/* Devices reachable from the volume callback.  Cleared before the device is
 * closed so that a gain update can never touch a deinitialized element. */
static prompt_tone_device_t *s_active_tone_dev;
static prompt_tone_device_t *s_active_loop_dev;

static void prompt_tone_tone_request_stop(void *arg);
static void prompt_tone_siren_request_stop(void *arg);
static void prompt_tone_tone_apply_gain(void *arg, float gain_db);
static void prompt_tone_siren_apply_gain(void *arg, float gain_db);

static const audio_output_client_t s_tone_client = {
    .request_stop = prompt_tone_tone_request_stop,
    .apply_gain = prompt_tone_tone_apply_gain,
    .arg = NULL,
};

static const audio_output_client_t s_siren_client = {
    .request_stop = prompt_tone_siren_request_stop,
    .apply_gain = prompt_tone_siren_apply_gain,
    .arg = NULL,
};

static const prompt_tone_desc_t s_tones[PROMPT_TONE_COUNT] = {
    [PROMPT_TONE_BEEP] = {
        .data = prompt_tone_beep_pcm,
        .size = 40640U,
        .sample_rate = 8000U,
        .name = "beep",
    },
    [PROMPT_TONE_SIREN] = {
        .data = prompt_tone_siren_pcm,
        .size = 47960U,
        .sample_rate = 16000U,
        .name = "siren",
    },
    [PROMPT_TONE_TONE1] = {
        .data = prompt_tone_tone1_pcm,
        .size = 63112U,
        .sample_rate = 16000U,
        .name = "tone1",
    },
    [PROMPT_TONE_TONE2] = {
        .data = prompt_tone_tone2_pcm,
        .size = 55682U,
        .sample_rate = 16000U,
        .name = "tone2",
    },
};

static prompt_tone_ctx_t s_prompt_tone;

static void prompt_tone_device_close(prompt_tone_device_t *dev)
{
    if (dev == NULL) {
        return;
    }

    if (dev->pipeline != NULL) {
        if (dev->started) {
            (void)audio_pipeline_stop(dev->pipeline);
            (void)audio_pipeline_wait_for_stop(dev->pipeline);
            dev->started = false;
        }
        (void)audio_pipeline_unlink(dev->pipeline);
        if (dev->speaker != NULL) {
            (void)audio_pipeline_unregister(dev->pipeline, dev->speaker);
        }
        if (dev->raw_stream != NULL) {
            (void)audio_pipeline_unregister(dev->pipeline, dev->raw_stream);
        }
        (void)audio_pipeline_deinit(dev->pipeline);
        dev->pipeline = NULL;
    }

    if (dev->speaker != NULL) {
        (void)audio_element_deinit(dev->speaker);
        dev->speaker = NULL;
    }
    if (dev->raw_stream != NULL) {
        (void)audio_element_deinit(dev->raw_stream);
        dev->raw_stream = NULL;
    }
}

static bk_err_t prompt_tone_device_open(prompt_tone_device_t *dev,
                                            uint32_t sample_rate)
{
    uint32_t frame_size = sample_rate * (PROMPT_TONE_BITS / 8U) *
                          PROMPT_TONE_CHANNELS * 20U / 1000U;
    audio_pipeline_cfg_t pipeline_cfg = DEFAULT_AUDIO_PIPELINE_CONFIG();
    raw_stream_cfg_t raw_cfg = RAW_STREAM_CFG_DEFAULT();
    onboard_speaker_stream_cfg_t speaker_cfg =
        ONBOARD_SPEAKER_STREAM_CFG_DEFAULT();
    aud_dac_source_t source = AUD_DAC_SOURCE_CALL;
    const char *link_tag[] = {"prompt_raw", "prompt_speaker"};

    os_memset(dev, 0, sizeof(*dev));

    dev->pipeline = audio_pipeline_init(&pipeline_cfg);
    if (dev->pipeline == NULL) {
        LOGE("pipeline init failed\r\n");
        return BK_FAIL;
    }

    raw_cfg.type = AUDIO_STREAM_WRITER;
    raw_cfg.output_port_type = PORT_TYPE_RB;
    raw_cfg.out_block_size = frame_size;
    raw_cfg.out_block_num = 2;
    dev->raw_stream = raw_stream_init(&raw_cfg);
    if (dev->raw_stream == NULL) {
        LOGE("raw stream init failed\r\n");
        goto fail;
    }

    speaker_cfg.chl_num = PROMPT_TONE_CHANNELS;
    for (int i = 0; i < AUD_DAC_SOURCE_MAX; i++) {
        speaker_cfg.sample_rate[i] = sample_rate;
        speaker_cfg.frame_size[i] = frame_size;
    }
    speaker_cfg.dac_source_bitmap = (1U << source);
    speaker_cfg.main_dac_source = source;
    speaker_cfg.bits = PROMPT_TONE_BITS;
    speaker_cfg.dig_gain = audio_output_get_dig_gain_db();
    speaker_cfg.ana_gain = AUDIO_OUTPUT_ANA_GAIN_DB;
    speaker_cfg.pa_ctrl_en = true;
    speaker_cfg.pa_ctrl_gpio = PROMPT_TONE_PA_GPIO;
    speaker_cfg.pa_on_level = PROMPT_TONE_PA_ON_LEVEL;
    speaker_cfg.pa_on_delay = PROMPT_TONE_PA_ON_DELAY_MS;
    speaker_cfg.pa_off_delay = 0;
    speaker_cfg.multi_in_port_num = 0;
    speaker_cfg.multi_out_port_num = 0;

    dev->speaker = onboard_speaker_stream_init(&speaker_cfg);
    if (dev->speaker == NULL) {
        LOGE("speaker stream init failed\r\n");
        goto fail;
    }

    if (audio_pipeline_register(dev->pipeline, dev->raw_stream,
                                "prompt_raw") != BK_OK ||
        audio_pipeline_register(dev->pipeline, dev->speaker,
                                "prompt_speaker") != BK_OK) {
        LOGE("pipeline register failed\r\n");
        goto fail;
    }

    if (audio_pipeline_link(dev->pipeline, link_tag, 2) != BK_OK) {
        LOGE("pipeline link failed\r\n");
        goto fail;
    }

    if (audio_pipeline_run(dev->pipeline) != BK_OK) {
        LOGE("pipeline run failed\r\n");
        goto fail;
    }

    dev->started = true;
    return BK_OK;

fail:
    prompt_tone_device_close(dev);
    return BK_FAIL;
}

static void prompt_tone_set_active_dev(prompt_tone_device_t **slot,
                                       prompt_tone_device_t *dev)
{
    if (rtos_lock_mutex(&s_prompt_tone.lock) != BK_OK) {
        return;
    }
    *slot = dev;
    (void)rtos_unlock_mutex(&s_prompt_tone.lock);
}

static void prompt_tone_apply_gain(prompt_tone_device_t *dev, float gain_db)
{
    audio_element_handle_t speaker = NULL;

    if (dev == NULL || rtos_lock_mutex(&s_prompt_tone.lock) != BK_OK) {
        return;
    }
    speaker = dev->speaker;
    /* Keep the lock across the call so that prompt_tone_device_close() cannot
     * release the element while the gain is being written. */
    if (speaker != NULL) {
        (void)onboard_speaker_stream_set_digital_gain(speaker, gain_db);
    }
    (void)rtos_unlock_mutex(&s_prompt_tone.lock);
}

static void prompt_tone_tone_apply_gain(void *arg, float gain_db)
{
    (void)arg;
    prompt_tone_apply_gain(s_active_tone_dev, gain_db);
}

static void prompt_tone_siren_apply_gain(void *arg, float gain_db)
{
    (void)arg;
    prompt_tone_apply_gain(s_active_loop_dev, gain_db);
}

static void prompt_tone_tone_request_stop(void *arg)
{
    (void)arg;
    /* Preempted by talk: drop the queued tones and the current fragment.
     * Never blocks, the arbitration lock is not held across callbacks. */
    (void)prompt_tone_stop();
}

static void prompt_tone_siren_request_stop(void *arg)
{
    (void)arg;
    /* Only raise the flag: the loop thread owns the device teardown. */
    s_prompt_tone_loop.stop_requested = true;
}

static bk_err_t prompt_tone_play_one(prompt_tone_id_t tone)
{
    const prompt_tone_desc_t *desc = &s_tones[tone];
    prompt_tone_device_t dev;
    uint32_t offset = 0;
    uint32_t frame_size = desc->sample_rate * (PROMPT_TONE_BITS / 8U) *
                          PROMPT_TONE_CHANNELS * 20U / 1000U;
    bk_err_t result;

    if (audio_output_owner() == AUDIO_OUTPUT_USER_SIREN) {
        LOGW("drop %s, siren owns speaker\r\n", desc->name);
        return BK_OK;
    }

    /* Talk wins: the tone is silently dropped, keeping the asynchronous API. */
    result = audio_output_acquire(AUDIO_OUTPUT_USER_TONE, &s_tone_client,
                                  PROMPT_TONE_TONE_ACQUIRE_MS);
    if (result != BK_OK) {
        LOGW("drop %s, speaker busy\r\n", desc->name);
        return BK_OK;
    }

    result = prompt_tone_device_open(&dev, desc->sample_rate);
    if (result != BK_OK) {
        audio_output_release(AUDIO_OUTPUT_USER_TONE);
        return result;
    }

    prompt_tone_set_active_dev(&s_active_tone_dev, &dev);
    LOGI("play %s, rate=%u, bytes=%u\r\n", desc->name,
         (unsigned int)desc->sample_rate, (unsigned int)desc->size);

    while (offset < desc->size && !s_prompt_tone.stop_requested) {
        uint32_t remaining = desc->size - offset;
        uint32_t chunk = remaining < frame_size ? remaining : frame_size;
        int written = raw_stream_write(dev.raw_stream,
                                       (char *)(desc->data + offset),
                                       (int)chunk);
        if (written <= 0) {
            LOGE("raw stream write failed, ret=%d\r\n", written);
            result = BK_FAIL;
            break;
        }
        offset += (uint32_t)written;
    }

    if (!s_prompt_tone.stop_requested && result == BK_OK) {
        rtos_delay_milliseconds(PROMPT_TONE_DRAIN_MS);
    }

    prompt_tone_set_active_dev(&s_active_tone_dev, NULL);
    prompt_tone_device_close(&dev);
    audio_output_release(AUDIO_OUTPUT_USER_TONE);

    LOGI("%s %s\r\n", desc->name, result == BK_OK ? "finished" : "failed");
    return result;
}

static void prompt_tone_task(void *arg)
{
    (void)arg;

    for (;;) {
        prompt_tone_id_t tone;

        if (rtos_lock_mutex(&s_prompt_tone.lock) != BK_OK) {
            rtos_delay_milliseconds(PROMPT_TONE_WAIT_STEP_MS);
            continue;
        }

        if (s_prompt_tone.queue_count == 0) {
            s_prompt_tone.thread = NULL;
            s_prompt_tone.busy = false;
            s_prompt_tone.stop_requested = false;
            (void)rtos_unlock_mutex(&s_prompt_tone.lock);
            break;
        }

        tone = s_prompt_tone.queue[s_prompt_tone.queue_head];
        s_prompt_tone.queue_head =
            (s_prompt_tone.queue_head + 1U) % PROMPT_TONE_QUEUE_DEPTH;
        s_prompt_tone.queue_count--;
        (void)rtos_unlock_mutex(&s_prompt_tone.lock);

        (void)prompt_tone_play_one(tone);

        if (rtos_lock_mutex(&s_prompt_tone.lock) == BK_OK) {
            if (s_prompt_tone.stop_requested) {
                s_prompt_tone.queue_head = 0;
                s_prompt_tone.queue_tail = 0;
                s_prompt_tone.queue_count = 0;
                s_prompt_tone.stop_requested = false;
            }
            (void)rtos_unlock_mutex(&s_prompt_tone.lock);
        }
    }

    rtos_delete_thread(NULL);
}

static void prompt_tone_loop_delay(uint32_t delay_ms)
{
    uint32_t waited = 0;

    while (!s_prompt_tone_loop.stop_requested && waited < delay_ms) {
        uint32_t step = delay_ms - waited;

        if (step > PROMPT_TONE_LOOP_STEP_MS) {
            step = PROMPT_TONE_LOOP_STEP_MS;
        }
        rtos_delay_milliseconds(step);
        waited += step;
    }
}

static void prompt_tone_loop_task(void *arg)
{
    prompt_tone_device_t dev;
    const prompt_tone_desc_t *desc;
    prompt_tone_id_t tone;
    uint32_t max_ms;
    uint32_t frame_size;
    uint32_t start_ms;
    uint32_t offset = 0;

    (void)arg;

    tone   = s_prompt_tone_loop.tone;
    max_ms = s_prompt_tone_loop.max_ms;
    desc   = &s_tones[tone];
    frame_size = desc->sample_rate * (PROMPT_TONE_BITS / 8U) *
                 PROMPT_TONE_CHANNELS * 20U / 1000U;

    if (prompt_tone_device_open(&dev, desc->sample_rate) != BK_OK) {
        goto out;
    }

    prompt_tone_set_active_dev(&s_active_loop_dev, &dev);
    LOGI("loop %s, rate=%u, max=%u ms\r\n", desc->name,
         (unsigned int)desc->sample_rate, (unsigned int)max_ms);

    start_ms = rtos_get_time();
    for (;;) {
        uint32_t remaining;
        uint32_t chunk;
        int written;

        if (s_prompt_tone_loop.stop_requested) {
            break;
        }
        /* Only leave between fragments, never in the middle of one, so the
         * last fragment always plays to its end. */
        if (offset == 0u && (uint32_t)(rtos_get_time() - start_ms) >= max_ms) {
            break;
        }

        remaining = desc->size - offset;
        chunk = remaining < frame_size ? remaining : frame_size;
        written = raw_stream_write(dev.raw_stream,
                                   (char *)(desc->data + offset),
                                   (int)chunk);
        if (written <= 0) {
            LOGE("loop write failed, ret=%d\r\n", written);
            break;
        }
        offset += (uint32_t)written;
        if (offset >= desc->size) {
            offset = 0;
            if ((uint32_t)(rtos_get_time() - start_ms) >= max_ms) {
                /* Last fragment finished: stop right away, no trailing gap. */
                break;
            }
            /* Fragment finished: leave a short gap, the ring drains to silence. */
            prompt_tone_loop_delay(PROMPT_TONE_LOOP_GAP_MS);
        }
    }

    if (!s_prompt_tone_loop.stop_requested) {
        /* Let the speaker ring drain before closing the device, otherwise the
         * tail of the last fragment is dropped and the siren sounds cut off. */
        rtos_delay_milliseconds(PROMPT_TONE_LOOP_DRAIN_MS);
    }

    prompt_tone_set_active_dev(&s_active_loop_dev, NULL);
    prompt_tone_device_close(&dev);

out:
    audio_output_release(AUDIO_OUTPUT_USER_SIREN);
    LOGI("loop %s stopped\r\n", desc->name);
    (void)rtos_lock_mutex(&s_prompt_tone_loop.lock);
    s_prompt_tone_loop.active = false;
    s_prompt_tone_loop.thread = NULL;
    s_prompt_tone_loop.stop_requested = false;
    (void)rtos_unlock_mutex(&s_prompt_tone_loop.lock);
    rtos_delete_thread(NULL);
}

bk_err_t prompt_tone_loop_start(prompt_tone_id_t tone, uint32_t max_ms)
{
    bk_err_t ret;

    if (!s_prompt_tone.initialized) {
        return BK_FAIL;
    }
    if (tone < 0 || tone >= PROMPT_TONE_COUNT || max_ms == 0U) {
        return BK_ERR_PARAM;
    }
    if (rtos_lock_mutex(&s_prompt_tone_loop.lock) != BK_OK) {
        return BK_FAIL;
    }
    if (s_prompt_tone_loop.active) {
        (void)rtos_unlock_mutex(&s_prompt_tone_loop.lock);
        return BK_ERR_BUSY;
    }

    /* Talk never yields, a running tone finishes first. */
    ret = audio_output_acquire(AUDIO_OUTPUT_USER_SIREN, &s_siren_client,
                               PROMPT_TONE_SIREN_ACQUIRE_MS);
    if (ret != BK_OK) {
        (void)rtos_unlock_mutex(&s_prompt_tone_loop.lock);
        LOGW("loop start rejected, speaker busy\r\n");
        return BK_ERR_BUSY;
    }

    s_prompt_tone_loop.tone = tone;
    s_prompt_tone_loop.max_ms = max_ms;
    s_prompt_tone_loop.stop_requested = false;
    s_prompt_tone_loop.active = true;

    ret = rtos_create_thread(&s_prompt_tone_loop.thread,
                             BEKEN_DEFAULT_WORKER_PRIORITY,
                             "prompt_loop",
                             (beken_thread_function_t)prompt_tone_loop_task,
                             PROMPT_TONE_TASK_STACK,
                             NULL);
    if (ret != BK_OK) {
        LOGE("loop thread create failed, ret=%d\r\n", ret);
        s_prompt_tone_loop.thread = NULL;
        s_prompt_tone_loop.active = false;
        (void)rtos_unlock_mutex(&s_prompt_tone_loop.lock);
        audio_output_release(AUDIO_OUTPUT_USER_SIREN);
        return BK_FAIL;
    }

    (void)rtos_unlock_mutex(&s_prompt_tone_loop.lock);
    return BK_OK;
}

bk_err_t prompt_tone_loop_stop(void)
{
    uint32_t start_ms;

    if (!s_prompt_tone.initialized) {
        return BK_FAIL;
    }
    if (rtos_lock_mutex(&s_prompt_tone_loop.lock) != BK_OK) {
        return BK_FAIL;
    }

    s_prompt_tone_loop.stop_requested = true;
    if (!s_prompt_tone_loop.active && s_prompt_tone_loop.thread == NULL) {
        s_prompt_tone_loop.stop_requested = false;
        (void)rtos_unlock_mutex(&s_prompt_tone_loop.lock);
        return BK_OK;
    }

    start_ms = rtos_get_time();
    while (s_prompt_tone_loop.thread != NULL) {
        if ((uint32_t)(rtos_get_time() - start_ms) >=
            PROMPT_TONE_LOOP_STOP_MS) {
            LOGW("loop stop timeout\r\n");
            (void)rtos_unlock_mutex(&s_prompt_tone_loop.lock);
            return BK_ERR_TIMEOUT;
        }
        /* Release the lock so that the exiting thread can update the state. */
        (void)rtos_unlock_mutex(&s_prompt_tone_loop.lock);
        rtos_delay_milliseconds(PROMPT_TONE_WAIT_STEP_MS);
        if (rtos_lock_mutex(&s_prompt_tone_loop.lock) != BK_OK) {
            return BK_FAIL;
        }
    }

    s_prompt_tone_loop.stop_requested = false;
    (void)rtos_unlock_mutex(&s_prompt_tone_loop.lock);
    return BK_OK;
}

bool prompt_tone_loop_is_active(void)
{
    return s_prompt_tone_loop.active;
}

bk_err_t prompt_tone_init(void)
{
    bk_err_t ret;

    if (s_prompt_tone.initialized) {
        return BK_OK;
    }
    if (prompt_tone_beep_pcm_size !=
            s_tones[PROMPT_TONE_BEEP].size ||
        prompt_tone_siren_pcm_size !=
            s_tones[PROMPT_TONE_SIREN].size ||
        prompt_tone_tone1_pcm_size !=
            s_tones[PROMPT_TONE_TONE1].size ||
        prompt_tone_tone2_pcm_size !=
            s_tones[PROMPT_TONE_TONE2].size) {
        LOGE("PCM data size mismatch\r\n");
        return BK_FAIL;
    }

    os_memset(&s_prompt_tone, 0, sizeof(s_prompt_tone));
    ret = rtos_init_mutex(&s_prompt_tone.lock);
    if (ret != BK_OK) {
        LOGE("mutex init failed, ret=%d\r\n", ret);
        return ret;
    }

    os_memset(&s_prompt_tone_loop, 0, sizeof(s_prompt_tone_loop));
    ret = rtos_init_mutex(&s_prompt_tone_loop.lock);
    if (ret != BK_OK) {
        LOGE("loop mutex init failed, ret=%d\r\n", ret);
        (void)rtos_deinit_mutex(&s_prompt_tone.lock);
        s_prompt_tone.lock = NULL;
        return ret;
    }

    (void)audio_output_init();
    (void)audio_output_register_client(AUDIO_OUTPUT_USER_TONE, &s_tone_client);
    (void)audio_output_register_client(AUDIO_OUTPUT_USER_SIREN,
                                       &s_siren_client);

    s_prompt_tone.initialized = true;
    return BK_OK;
}

bk_err_t prompt_tone_play(prompt_tone_id_t tone)
{
    bk_err_t ret;
    bool start_worker;

    if (!s_prompt_tone.initialized) {
        return BK_FAIL;
    }
    if (tone < 0 || tone >= PROMPT_TONE_COUNT) {
        return BK_ERR_PARAM;
    }
    if (rtos_lock_mutex(&s_prompt_tone.lock) != BK_OK) {
        return BK_FAIL;
    }

    if (s_prompt_tone.stop_requested ||
        s_prompt_tone.queue_count >= PROMPT_TONE_QUEUE_DEPTH) {
        (void)rtos_unlock_mutex(&s_prompt_tone.lock);
        return BK_ERR_BUSY;
    }

    s_prompt_tone.queue[s_prompt_tone.queue_tail] = tone;
    s_prompt_tone.queue_tail =
        (s_prompt_tone.queue_tail + 1U) % PROMPT_TONE_QUEUE_DEPTH;
    s_prompt_tone.queue_count++;
    s_prompt_tone.busy = true;
    start_worker = (s_prompt_tone.thread == NULL);
    ret = BK_OK;

    if (start_worker) {
        ret = rtos_create_thread(&s_prompt_tone.thread,
                                 BEKEN_DEFAULT_WORKER_PRIORITY,
                                 "prompt_tone",
                                 (beken_thread_function_t)prompt_tone_task,
                                 PROMPT_TONE_TASK_STACK,
                                 NULL);
        if (ret != BK_OK) {
            s_prompt_tone.thread = NULL;
            s_prompt_tone.busy = false;
            s_prompt_tone.queue_head = 0;
            s_prompt_tone.queue_tail = 0;
            s_prompt_tone.queue_count = 0;
        }
    }

    (void)rtos_unlock_mutex(&s_prompt_tone.lock);
    return ret;
}

bk_err_t prompt_tone_stop(void)
{
    if (!s_prompt_tone.initialized) {
        return BK_FAIL;
    }
    if (rtos_lock_mutex(&s_prompt_tone.lock) != BK_OK) {
        return BK_FAIL;
    }

    s_prompt_tone.queue_head = 0;
    s_prompt_tone.queue_tail = 0;
    s_prompt_tone.queue_count = 0;
    s_prompt_tone.stop_requested = (s_prompt_tone.thread != NULL);
    if (s_prompt_tone.thread == NULL) {
        s_prompt_tone.busy = false;
    }
    (void)rtos_unlock_mutex(&s_prompt_tone.lock);
    return BK_OK;
}

bk_err_t prompt_tone_wait_idle(uint32_t timeout_ms)
{
    uint32_t start_ms;

    if (!s_prompt_tone.initialized) {
        return BK_FAIL;
    }

    start_ms = rtos_get_time();
    while (s_prompt_tone.busy) {
        if ((uint32_t)(rtos_get_time() - start_ms) >= timeout_ms) {
            return BK_ERR_TIMEOUT;
        }
        rtos_delay_milliseconds(PROMPT_TONE_WAIT_STEP_MS);
    }
    return BK_OK;
}

bool prompt_tone_is_busy(void)
{
    return s_prompt_tone.busy;
}

const char *prompt_tone_name(prompt_tone_id_t tone)
{
    if (tone < 0 || tone >= PROMPT_TONE_COUNT) {
        return "unknown";
    }
    return s_tones[tone].name;
}
