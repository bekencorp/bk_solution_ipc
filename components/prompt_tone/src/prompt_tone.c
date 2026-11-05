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

#include "prompt_tone_data.h"

#define TAG "prompt_tone"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#if defined(CONFIG_INTEGRATION_DOORBELL) && defined(CONFIG_VOICE_SERVICE) && \
    CONFIG_DOORBELL_AUDIO_SHARED_CAPTURE
/*
 * Implemented in doorbell_common. Declared locally to avoid a hard component
 * dependency: prompt_tone is also built by projects without the doorbell.
 */
bool doorbell_audio_is_talking(void);
#endif

#define PROMPT_TONE_TASK_STACK       4096
#define PROMPT_TONE_PA_GPIO          GPIO_55
#define PROMPT_TONE_PA_ON_LEVEL      1
#define PROMPT_TONE_PA_ON_DELAY_MS   2
#define PROMPT_TONE_DRAIN_MS         60
#define PROMPT_TONE_WAIT_STEP_MS     10
#define PROMPT_TONE_QUEUE_DEPTH      3
#define PROMPT_TONE_BITS             16
#define PROMPT_TONE_CHANNELS         1
#define PROMPT_TONE_DIG_GAIN_DB      (-16.0f)
#define PROMPT_TONE_ANA_GAIN_DB      4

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
    speaker_cfg.dig_gain = PROMPT_TONE_DIG_GAIN_DB;
    speaker_cfg.ana_gain = PROMPT_TONE_ANA_GAIN_DB;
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

static bk_err_t prompt_tone_play_one(prompt_tone_id_t tone)
{
    const prompt_tone_desc_t *desc = &s_tones[tone];
    prompt_tone_device_t dev;
    uint32_t offset = 0;
    uint32_t frame_size = desc->sample_rate * (PROMPT_TONE_BITS / 8U) *
                          PROMPT_TONE_CHANNELS * 20U / 1000U;
    bk_err_t result;

#if defined(CONFIG_INTEGRATION_DOORBELL) && defined(CONFIG_VOICE_SERVICE) && \
    CONFIG_DOORBELL_AUDIO_SHARED_CAPTURE
    /* The talk session owns the DAC while active: talk wins, the tone is dropped. */
    if (doorbell_audio_is_talking()) {
        LOGW("drop %s, talk session active\r\n", desc->name);
        return BK_OK;
    }
#endif

    result = prompt_tone_device_open(&dev, desc->sample_rate);

    if (result == BK_OK) {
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
        prompt_tone_device_close(&dev);
    }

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
