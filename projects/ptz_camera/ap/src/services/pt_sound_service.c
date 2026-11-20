#include "pt_sound_service.h"

#include <common/bk_include.h>
#include <components/log.h>
#include <driver/aon_rtc.h>
#include <os/mem.h>
#include <os/os.h>

#include "audio_output.h"
#include "audio_stream_hub.h"
#include "device_cloud.h"
#include "doorbell_audio_device.h"
#include "pt_settings.h"
#include "pt_siren.h"

#define TAG "pt_snd"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define PT_SOUND_TICK_MS             (1000U)
#define PT_SOUND_MAX_CHUNKS_PER_TICK (60U)
#define PT_SOUND_QUIET_HOLD_TICKS    (5U)
#define PT_SOUND_EVENT_GAP_MS        (10000U)
#define PT_SOUND_THRESHOLD_HIGH      (200000ULL)
#define PT_SOUND_THRESHOLD_LOW       (4000000ULL)
#define PT_SOUND_THREAD_STACK        (3072U)

typedef struct {
    beken_thread_t thread;
    volatile bool running;
    bool initialized;
    beken_mutex_t lock;
    bool enabled;
    uint8_t sensitivity;
    bool report_active;
    uint8_t quiet_ticks;
    uint64_t last_start_ms;
    uint64_t last_stop_ms;
} pt_sound_service_ctx_t;

static pt_sound_service_ctx_t s_sound;

#if CONFIG_DOORBELL_AUDIO_SHARED_CAPTURE

static uint8_t s_sound_chunk[AUDIO_STREAM_HUB_CHUNK_MAX];

static uint64_t pt_sound_service_threshold(uint8_t sensitivity)
{
    return (sensitivity == PT_SOUND_SENS_HIGH) ? PT_SOUND_THRESHOLD_HIGH
                                               : PT_SOUND_THRESHOLD_LOW;
}

static bool pt_sound_service_muted(void)
{
    return doorbell_audio_is_talking() ||
           audio_output_owner() != AUDIO_OUTPUT_USER_NONE;
}

static bool pt_sound_service_drain(audio_stream_hub_reader_t reader,
                                   bool measure, uint64_t threshold,
                                   bool *stale)
{
    uint64_t sum = 0U;
    uint64_t count = 0U;
    uint32_t chunks = 0U;
    uint32_t length = 0U;
    bk_err_t ret = BK_FAIL;

    while (chunks < PT_SOUND_MAX_CHUNKS_PER_TICK) {
        uint32_t samples;
        const int16_t *pcm;
        uint32_t i;

        ret = audio_stream_hub_reader_read(reader, s_sound_chunk,
                                           sizeof(s_sound_chunk), &length);
        if (ret != BK_OK) {
            break;
        }
        samples = length / sizeof(int16_t);
        pcm = (const int16_t *)s_sound_chunk;
        if (measure) {
            for (i = 0U; i < samples; i++) {
                int32_t sample = pcm[i];
                sum += (uint64_t)(sample * sample);
            }
            count += samples;
        }
        chunks++;
    }

    if (ret == BK_ERR_STATE) {
        *stale = true;
    }
    if (count == 0U) {
        return false;
    }
    // LOGI("[sound] msq=%llu thr=%llu loud=%d chunks=%u\r\n",
    //      (unsigned long long)(sum / count), (unsigned long long)threshold,
    //      ((sum / count) >= threshold) ? 1 : 0, chunks);
    return (sum / count) >= threshold;
}

static void pt_sound_service_report(bool start)
{
    bk_err_t ret = device_cloud_publish_sound_event(start);

    LOGI("sound event %s ret=%d\r\n", start ? "start" : "stop", ret);
}

static void pt_sound_service_tick(audio_stream_hub_reader_t *reader)
{
    uint64_t now_ms;
    bool enabled;
    bool muted;
    bool loud;
    uint8_t sensitivity;
    int report = 0;

    if (rtos_lock_mutex(&s_sound.lock) != BK_OK) {
        return;
    }
    enabled = s_sound.enabled;
    if (!enabled && *reader != NULL) {
        audio_stream_hub_reader_close(*reader);
        *reader = NULL;
    }
    sensitivity = s_sound.sensitivity;
    (void)rtos_unlock_mutex(&s_sound.lock);

    if (enabled) {
        uint64_t threshold = pt_sound_service_threshold(sensitivity);
        bool stale = false;

        muted = pt_sound_service_muted();
        if (*reader == NULL) {
            *reader = audio_stream_hub_reader_open();
            if (*reader != NULL) {
                (void)audio_stream_hub_reader_seek(*reader, bk_aon_rtc_get_ms());
            }
        }
        loud = (*reader != NULL) ?
                   pt_sound_service_drain(*reader, !muted, threshold, &stale) : false;
        if (stale) {
            audio_stream_hub_reader_close(*reader);
            *reader = NULL;
        }
    } else {
        loud = false;
    }

    if (rtos_lock_mutex(&s_sound.lock) != BK_OK) {
        return;
    }
    now_ms = bk_aon_rtc_get_ms();

    if (loud) {
        s_sound.quiet_ticks = 0U;
        if (!s_sound.report_active &&
            (now_ms - s_sound.last_stop_ms) >= PT_SOUND_EVENT_GAP_MS) {
            s_sound.report_active = true;
            s_sound.last_start_ms = now_ms;
            report = 1;
        }
    } else {
        if (s_sound.quiet_ticks < PT_SOUND_QUIET_HOLD_TICKS) {
            s_sound.quiet_ticks++;
        }
        if (s_sound.report_active &&
            s_sound.quiet_ticks >= PT_SOUND_QUIET_HOLD_TICKS &&
            (now_ms - s_sound.last_start_ms) >= PT_SOUND_EVENT_GAP_MS) {
            s_sound.report_active = false;
            s_sound.last_stop_ms = now_ms;
            report = 2;
        }
    }

    (void)rtos_unlock_mutex(&s_sound.lock);

    if (report != 0) {
        pt_sound_service_report(report == 1);
        if (report == 1) {
            /* Sound linkage: same siren policy as the motion one, it is a
             * no-op while another session is already playing. */
            pt_siren_on_sound();
        }
    }
}

static void pt_sound_service_task(beken_thread_arg_t arg)
{
    audio_stream_hub_reader_t reader = NULL;

    (void)arg;

    while (s_sound.running) {
        rtos_delay_milliseconds(PT_SOUND_TICK_MS);
        if (!s_sound.running) {
            break;
        }
        pt_sound_service_tick(&reader);
    }

    if (reader != NULL) {
        audio_stream_hub_reader_close(reader);
    }
    s_sound.thread = NULL;
    rtos_delete_thread(NULL);
}

bk_err_t pt_sound_service_init(void)
{
    if (s_sound.initialized) {
        return BK_OK;
    }

    os_memset(&s_sound, 0, sizeof(s_sound));
    if (rtos_init_mutex(&s_sound.lock) != BK_OK) {
        return BK_FAIL;
    }

    s_sound.enabled = pt_settings_get_u8(PT_SLOT_SOUND_ENABLE) != 0;
    s_sound.sensitivity = pt_settings_get_u8(PT_SLOT_SOUND_SENS);
    if (s_sound.sensitivity > PT_SOUND_SENS_HIGH) {
        s_sound.sensitivity = PT_SOUND_SENS_LOW;
    }
    s_sound.initialized = true;

    s_sound.running = true;
    if (rtos_create_thread(&s_sound.thread,
                           BEKEN_DEFAULT_WORKER_PRIORITY,
                           "pt_sound",
                           (beken_thread_function_t)pt_sound_service_task,
                           PT_SOUND_THREAD_STACK,
                           NULL) != BK_OK) {
        s_sound.running = false;
        s_sound.initialized = false;
        rtos_deinit_mutex(&s_sound.lock);
        return BK_FAIL;
    }

    LOGI("ready enabled=%u sens=%u\r\n",
         s_sound.enabled ? 1U : 0U, (unsigned int)s_sound.sensitivity);
    return BK_OK;
}

#else

bk_err_t pt_sound_service_init(void)
{
    if (s_sound.initialized) {
        return BK_OK;
    }

    os_memset(&s_sound, 0, sizeof(s_sound));
    if (rtos_init_mutex(&s_sound.lock) != BK_OK) {
        return BK_FAIL;
    }

    s_sound.enabled = pt_settings_get_u8(PT_SLOT_SOUND_ENABLE) != 0;
    s_sound.sensitivity = pt_settings_get_u8(PT_SLOT_SOUND_SENS);
    if (s_sound.sensitivity > PT_SOUND_SENS_HIGH) {
        s_sound.sensitivity = PT_SOUND_SENS_LOW;
    }
    s_sound.initialized = true;
    return BK_OK;
}

#endif

void pt_sound_service_deinit(void)
{
    if (!s_sound.initialized) {
        return;
    }

    s_sound.running = false;
    for (int i = 0; i < 40 && s_sound.thread != NULL; i++) {
        rtos_delay_milliseconds(50);
    }
    if (s_sound.thread != NULL) {
        LOGW("thread still exiting, keep mutex\r\n");
        return;
    }
    if (s_sound.lock != NULL) {
        (void)rtos_deinit_mutex(&s_sound.lock);
    }
    os_memset(&s_sound, 0, sizeof(s_sound));
}

bk_err_t pt_sound_service_get_enabled(bool *enabled)
{
    if (enabled == NULL) {
        return BK_ERR_PARAM;
    }
    if (!s_sound.initialized) {
        return BK_ERR_STATE;
    }
    if (rtos_lock_mutex(&s_sound.lock) != BK_OK) {
        return BK_FAIL;
    }
    *enabled = s_sound.enabled;
    (void)rtos_unlock_mutex(&s_sound.lock);
    return BK_OK;
}

bk_err_t pt_sound_service_set_enabled(bool enabled, bool *final_enabled)
{
    bool stopped = false;

    if (!s_sound.initialized) {
        return BK_ERR_STATE;
    }
    if (rtos_lock_mutex(&s_sound.lock) != BK_OK) {
        return BK_FAIL;
    }
    if (!enabled && s_sound.report_active) {
        s_sound.report_active = false;
        s_sound.quiet_ticks = 0U;
        s_sound.last_stop_ms = bk_aon_rtc_get_ms();
        stopped = true;
    }
    s_sound.enabled = enabled;
    if (final_enabled != NULL) {
        *final_enabled = enabled;
    }
    (void)rtos_unlock_mutex(&s_sound.lock);

    if (stopped) {
#if CONFIG_DOORBELL_AUDIO_SHARED_CAPTURE
        pt_sound_service_report(false);
#endif
    }

    (void)pt_settings_set_u8(PT_SLOT_SOUND_ENABLE, enabled ? 1U : 0U);
    LOGI("enabled=%u\r\n", enabled ? 1U : 0U);
    return BK_OK;
}

bk_err_t pt_sound_service_get_sensitivity(uint8_t *level)
{
    if (level == NULL) {
        return BK_ERR_PARAM;
    }
    if (!s_sound.initialized) {
        return BK_ERR_STATE;
    }
    if (rtos_lock_mutex(&s_sound.lock) != BK_OK) {
        return BK_FAIL;
    }
    *level = s_sound.sensitivity;
    (void)rtos_unlock_mutex(&s_sound.lock);
    return BK_OK;
}

bk_err_t pt_sound_service_set_sensitivity(uint8_t level, uint8_t *final_level)
{
    if (level > PT_SOUND_SENS_HIGH) {
        return BK_ERR_PARAM;
    }
    if (!s_sound.initialized) {
        return BK_ERR_STATE;
    }
    if (rtos_lock_mutex(&s_sound.lock) != BK_OK) {
        return BK_FAIL;
    }
    s_sound.sensitivity = level;
    if (final_level != NULL) {
        *final_level = level;
    }
    (void)rtos_unlock_mutex(&s_sound.lock);

    (void)pt_settings_set_u8(PT_SLOT_SOUND_SENS, level);
    LOGI("sensitivity=%u\r\n", (unsigned int)level);
    return BK_OK;
}
