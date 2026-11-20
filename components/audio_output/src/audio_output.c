#include "audio_output.h"

#include <common/bk_include.h>
#include <components/log.h>
#include <os/mem.h>
#include <os/os.h>

#define TAG "audio_out"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define AUDIO_OUTPUT_WAIT_STEP_MS  10
#define AUDIO_OUTPUT_GAIN_ANCHOR   80.0f
#define AUDIO_OUTPUT_ANCHOR_DB     (-16.0f)
#define AUDIO_OUTPUT_DB_PER_STEP   0.5f
/* Same threshold as BK_AUD_DAC_DIG_GAIN_DB_SILENCE: the speaker stream turns
 * this into a hard DAC mute. */
#define AUDIO_OUTPUT_SILENCE_DB    (-100.0f)

static beken_mutex_t s_lock;
static beken_mutex_t s_acquire_lock;
static volatile bool s_initialized;

static audio_output_user_t s_owner = AUDIO_OUTPUT_USER_NONE;
static audio_output_client_t s_owner_client;
/* Last registered client of every user, kept after release so that
 * audio_output_stop_all() can also flush a queued but not yet started
 * session. */
static audio_output_client_t s_clients[AUDIO_OUTPUT_USER_TALK + 1];
static uint8_t s_volume = AUDIO_OUTPUT_DEFAULT_VOLUME;

static bool audio_output_valid_user(audio_output_user_t user)
{
    return user == AUDIO_OUTPUT_USER_SIREN ||
           user == AUDIO_OUTPUT_USER_TONE ||
           user == AUDIO_OUTPUT_USER_TALK;
}

static float audio_output_volume_to_gain(uint8_t volume)
{
    if (volume == 0U) {
        return AUDIO_OUTPUT_SILENCE_DB;
    }
    return AUDIO_OUTPUT_ANCHOR_DB +
           ((float)volume - AUDIO_OUTPUT_GAIN_ANCHOR) * AUDIO_OUTPUT_DB_PER_STEP;
}

bk_err_t audio_output_init(void)
{
    if (s_initialized) {
        return BK_OK;
    }

    if (rtos_init_mutex(&s_lock) != BK_OK) {
        LOGE("init lock failed\r\n");
        return BK_FAIL;
    }
    if (rtos_init_mutex(&s_acquire_lock) != BK_OK) {
        LOGE("init acquire lock failed\r\n");
        (void)rtos_deinit_mutex(&s_lock);
        s_lock = NULL;
        return BK_FAIL;
    }

    s_owner = AUDIO_OUTPUT_USER_NONE;
    os_memset(&s_owner_client, 0, sizeof(s_owner_client));
    os_memset(s_clients, 0, sizeof(s_clients));
    s_volume = AUDIO_OUTPUT_DEFAULT_VOLUME;
    s_initialized = true;
    LOGI("ready, default volume=%u\r\n", (unsigned int)s_volume);
    return BK_OK;
}

bk_err_t audio_output_register_client(audio_output_user_t user,
                                      const audio_output_client_t *client)
{
    if (!audio_output_valid_user(user) || client == NULL) {
        return BK_ERR_PARAM;
    }
    if (audio_output_init() != BK_OK) {
        return BK_FAIL;
    }
    if (rtos_lock_mutex(&s_lock) != BK_OK) {
        return BK_FAIL;
    }
    s_clients[user] = *client;
    (void)rtos_unlock_mutex(&s_lock);
    return BK_OK;
}

bk_err_t audio_output_acquire(audio_output_user_t user,
                              const audio_output_client_t *client,
                              uint32_t timeout_ms)
{
    uint32_t start_ms;
    bool stop_sent = false;

    if (!audio_output_valid_user(user)) {
        return BK_ERR_PARAM;
    }
    if (audio_output_init() != BK_OK) {
        return BK_FAIL;
    }
    if (rtos_lock_mutex(&s_acquire_lock) != BK_OK) {
        return BK_FAIL;
    }

    start_ms = rtos_get_time();

    for (;;) {
        audio_output_user_t owner;
        audio_output_client_t victim;
        bool preempt;

        if (rtos_lock_mutex(&s_lock) != BK_OK) {
            (void)rtos_unlock_mutex(&s_acquire_lock);
            return BK_FAIL;
        }

        if (client != NULL) {
            s_clients[user] = *client;
        }

        owner = s_owner;
        if (owner == AUDIO_OUTPUT_USER_NONE) {
            s_owner = user;
            s_owner_client = (client != NULL) ? *client : s_clients[user];
            (void)rtos_unlock_mutex(&s_lock);
            (void)rtos_unlock_mutex(&s_acquire_lock);
            LOGI("acquired by user=%d\r\n", (int)user);
            return BK_OK;
        }
        if (owner == user) {
            (void)rtos_unlock_mutex(&s_lock);
            (void)rtos_unlock_mutex(&s_acquire_lock);
            return BK_OK;
        }

        /* Talk never yields: it can last for minutes, waiting is pointless. */
        if (owner == AUDIO_OUTPUT_USER_TALK) {
            (void)rtos_unlock_mutex(&s_lock);
            (void)rtos_unlock_mutex(&s_acquire_lock);
            LOGW("user=%d rejected, talk owns speaker\r\n", (int)user);
            return BK_ERR_BUSY;
        }

        preempt = (user > owner);
        victim = s_owner_client;
        (void)rtos_unlock_mutex(&s_lock);

        if (preempt && !stop_sent) {
            if (victim.request_stop != NULL) {
                /* Outside the arbitration lock by design. */
                victim.request_stop(victim.arg);
            }
            stop_sent = true;
            LOGI("user=%d preempts user=%d\r\n", (int)user, (int)owner);
        }

        if ((uint32_t)(rtos_get_time() - start_ms) >= timeout_ms) {
            (void)rtos_unlock_mutex(&s_acquire_lock);
            LOGW("user=%d acquire timeout after %u ms\r\n",
                 (int)user, (unsigned int)timeout_ms);
            return BK_ERR_BUSY;
        }
        rtos_delay_milliseconds(AUDIO_OUTPUT_WAIT_STEP_MS);
    }
}

bk_err_t audio_output_release(audio_output_user_t user)
{
    if (!audio_output_valid_user(user)) {
        return BK_ERR_PARAM;
    }
    if (!s_initialized) {
        return BK_OK;
    }
    if (rtos_lock_mutex(&s_lock) != BK_OK) {
        return BK_FAIL;
    }

    if (s_owner == user) {
        s_owner = AUDIO_OUTPUT_USER_NONE;
        os_memset(&s_owner_client, 0, sizeof(s_owner_client));
        LOGI("released by user=%d\r\n", (int)user);
    }
    (void)rtos_unlock_mutex(&s_lock);
    return BK_OK;
}

void audio_output_stop_all(uint32_t timeout_ms)
{
    audio_output_client_t clients[AUDIO_OUTPUT_USER_TALK + 1];
    uint32_t start_ms;
    int user;

    if (!s_initialized) {
        return;
    }
    if (rtos_lock_mutex(&s_lock) != BK_OK) {
        return;
    }
    os_memcpy(clients, s_clients, sizeof(clients));
    (void)rtos_unlock_mutex(&s_lock);

    for (user = AUDIO_OUTPUT_USER_TONE;
         user <= AUDIO_OUTPUT_USER_TALK; user++) {
        if (clients[user].request_stop != NULL) {
            clients[user].request_stop(clients[user].arg);
        }
    }

    start_ms = rtos_get_time();
    while (audio_output_owner() != AUDIO_OUTPUT_USER_NONE) {
        if ((uint32_t)(rtos_get_time() - start_ms) >= timeout_ms) {
            LOGW("stop_all timeout, owner=%d\r\n",
                 (int)audio_output_owner());
            break;
        }
        rtos_delay_milliseconds(AUDIO_OUTPUT_WAIT_STEP_MS);
    }
}

bool audio_output_is_owner(audio_output_user_t user)
{
    return audio_output_owner() == user;
}

audio_output_user_t audio_output_owner(void)
{
    audio_output_user_t owner;

    if (!s_initialized || rtos_lock_mutex(&s_lock) != BK_OK) {
        return AUDIO_OUTPUT_USER_NONE;
    }
    owner = s_owner;
    (void)rtos_unlock_mutex(&s_lock);
    return owner;
}

bk_err_t audio_output_set_volume(uint8_t volume)
{
    audio_output_user_t owner;
    audio_output_client_t client;
    float gain_db;

    if (volume > 100U) {
        return BK_ERR_PARAM;
    }
    if (audio_output_init() != BK_OK) {
        return BK_FAIL;
    }
    if (rtos_lock_mutex(&s_lock) != BK_OK) {
        return BK_FAIL;
    }
    s_volume = volume;
    owner = s_owner;
    client = s_owner_client;
    gain_db = audio_output_volume_to_gain(volume);
    (void)rtos_unlock_mutex(&s_lock);

    /* Callbacks always run outside the arbitration lock. */
    if (owner != AUDIO_OUTPUT_USER_NONE && client.apply_gain != NULL) {
        client.apply_gain(client.arg, gain_db);
    }
    LOGI("volume=%u gain=%.1f dB owner=%d\r\n",
         (unsigned int)volume, gain_db, (int)owner);
    return BK_OK;
}

uint8_t audio_output_get_volume(void)
{
    uint8_t volume;

    if (!s_initialized || rtos_lock_mutex(&s_lock) != BK_OK) {
        return AUDIO_OUTPUT_DEFAULT_VOLUME;
    }
    volume = s_volume;
    (void)rtos_unlock_mutex(&s_lock);
    return volume;
}

float audio_output_get_dig_gain_db(void)
{
    return audio_output_volume_to_gain(audio_output_get_volume());
}
