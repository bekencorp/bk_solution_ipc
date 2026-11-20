#include "pt_siren.h"

#include <stdbool.h>
#include <stdint.h>

#include <components/log.h>
#include <os/os.h>

#include "audio_output.h"
#include "prompt_tone.h"
#include "pt_settings.h"

#define TAG "pt_siren"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)

static beken_mutex_t s_siren_lock;
static volatile bool s_initialized;
/* True while the running loop session was started by a local linkage (motion
 * or sound detection), false for a manual session. */
static bool s_auto;

/* Session length shared by the manual and the motion session.  The stored
 * value is clamped here so a corrupted slot can never stop the siren from
 * playing.  A long window keeps the speaker busy for a long time, check the
 * PA thermal and power budget before raising PT_SIREN_MAX_SEC. */
static uint32_t pt_siren_duration_ms(void)
{
    uint32_t sec = pt_settings_get_u8(PT_SLOT_SIREN_DURATION);

    if (sec < PT_SIREN_MIN_SEC) {
        sec = PT_SIREN_MIN_SEC;
    }
    if (sec > PT_SIREN_MAX_SEC) {
        sec = PT_SIREN_MAX_SEC;
    }
    return sec * 1000u;
}

bk_err_t pt_siren_get_duration(uint16_t *sec)
{
    if (sec == NULL) {
        return BK_ERR_PARAM;
    }
    *sec = (uint16_t)(pt_siren_duration_ms() / 1000u);
    return BK_OK;
}

bk_err_t pt_siren_set_duration(uint16_t sec)
{
    bk_err_t ret;

    if (sec < PT_SIREN_MIN_SEC || sec > PT_SIREN_MAX_SEC) {
        LOGW("reject duration=%u, out of [%u,%u]\r\n", (unsigned int)sec,
             (unsigned int)PT_SIREN_MIN_SEC, (unsigned int)PT_SIREN_MAX_SEC);
        return BK_ERR_PARAM;
    }
    ret = pt_settings_set_u8(PT_SLOT_SIREN_DURATION, (uint8_t)sec);
    LOGI("set siren duration: request=%u ret=%d\r\n", (unsigned int)sec, ret);
    return ret;
}

bk_err_t pt_siren_init(void)
{
    if (s_initialized) {
        return BK_OK;
    }
    if (rtos_init_mutex(&s_siren_lock) != BK_OK) {
        return BK_FAIL;
    }
    s_auto = false;
    s_initialized = true;
    return BK_OK;
}

bk_err_t pt_siren_set(bool on)
{
    bk_err_t ret;
    if (!s_initialized) {
        return BK_FAIL;
    }
    if (rtos_lock_mutex(&s_siren_lock) != BK_OK) {
        return BK_FAIL;
    }

    if (!on) {
        if (prompt_tone_loop_is_active()) {
            (void)prompt_tone_loop_stop();
            LOGI("siren stopped by APP\r\n");
        }
        s_auto = false;
        (void)rtos_unlock_mutex(&s_siren_lock);
        return BK_OK;
    }

    if (audio_output_owner() == AUDIO_OUTPUT_USER_TALK) {
        (void)rtos_unlock_mutex(&s_siren_lock);
        LOGW("rejected, talk owns speaker\r\n");
        return BK_ERR_BUSY;
    }

    if (prompt_tone_loop_is_active()) {
        if (!s_auto) {
            /* Manual already playing: keep the original window. */
            (void)rtos_unlock_mutex(&s_siren_lock);
            return BK_OK;
        }
        /* Manual takes over the motion session and restarts the window. */
        (void)prompt_tone_loop_stop();
    }
    s_auto = false;

    ret = prompt_tone_loop_start(PROMPT_TONE_SIREN, pt_siren_duration_ms());
    (void)rtos_unlock_mutex(&s_siren_lock);

    if (ret == BK_ERR_BUSY) {
        return BK_ERR_BUSY;
    }
    if (ret != BK_OK) {
        LOGW("manual start failed: %d\r\n", ret);
        return BK_FAIL;
    }
    LOGI("manual siren started\r\n");
    return BK_OK;
}

bk_err_t pt_siren_get(bool *on)
{
    if (on == NULL) {
        return BK_ERR_PARAM;
    }
    if (!s_initialized) {
        return BK_FAIL;
    }
    *on = prompt_tone_loop_is_active();
    return BK_OK;
}

/* Shared local linkage trigger: starts a session only when nothing is playing,
 * so overlapping motion/sound events never extend or restart the window. */
static void pt_siren_start_local(const char *source)
{
    bk_err_t ret;

    if (!s_initialized) {
        return;
    }
    /* Already playing (manual or the other local trigger) or talking. */
    if (prompt_tone_loop_is_active() ||
        audio_output_owner() == AUDIO_OUTPUT_USER_TALK) {
        return;
    }
    if (rtos_lock_mutex(&s_siren_lock) != BK_OK) {
        return;
    }
    if (prompt_tone_loop_is_active()) {
        (void)rtos_unlock_mutex(&s_siren_lock);
        return;
    }

    s_auto = false;
    ret = prompt_tone_loop_start(PROMPT_TONE_SIREN, pt_siren_duration_ms());
    if (ret == BK_OK) {
        s_auto = true;
        LOGI("%s siren started\r\n", source);
    } else if (ret != BK_ERR_BUSY) {
        LOGW("%s siren start failed: %d\r\n", source, ret);
    }
    (void)rtos_unlock_mutex(&s_siren_lock);
}

void pt_siren_on_motion(void)
{
    /* The motion path checks the alarmSound switch in its caller. */
    pt_siren_start_local("motion");
}

void pt_siren_on_sound(void)
{
    /* Sound linkage reuses the shared alarmSound switch. */
    if (pt_settings_get_u8(PT_SLOT_ALARM_SOUND) == 0) {
        LOGI("sound siren skipped, alarmSound off\r\n");
        return;
    }
    pt_siren_start_local("sound");
}

void pt_siren_auto_stop(void)
{
    if (!s_initialized) {
        return;
    }
    if (rtos_lock_mutex(&s_siren_lock) != BK_OK) {
        return;
    }
    if (s_auto) {
        (void)prompt_tone_loop_stop();
        s_auto = false;
        LOGI("motion siren stopped\r\n");
    }
    (void)rtos_unlock_mutex(&s_siren_lock);
}
