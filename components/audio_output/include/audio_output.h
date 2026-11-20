#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Local speaker arbitration (control plane only).
 *
 * The onboard speaker stream is a single-instance resource: only one pipeline
 * can own the DAC/PA at a time.  This component serializes the users, applies
 * priority based preemption and keeps the shared speaker volume.  It does not
 * touch the DAC, the PA or any audio data path, and it does not replace the
 * per-user pipelines.
 */

/* Speaker users; a larger value means a higher priority.  A prompt tone must
 * never interrupt a running siren, so SIREN outranks TONE. */
typedef enum {
    AUDIO_OUTPUT_USER_NONE  = 0,
    AUDIO_OUTPUT_USER_TONE  = 1,   /* one-shot prompt tone */
    AUDIO_OUTPUT_USER_SIREN = 2,   /* manual / motion siren loop */
    AUDIO_OUTPUT_USER_TALK  = 3,   /* two-way talk downlink */
} audio_output_user_t;

#define AUDIO_OUTPUT_DEFAULT_VOLUME   80
#define AUDIO_OUTPUT_ANA_GAIN_DB      4

typedef struct {
    /* Called by the requesting thread when a higher priority user preempts the
     * current owner, or by audio_output_stop_all().  Implementation rules:
     * only set a stop flag; do not block and do not call
     * audio_output_release() (the TALK client is the only exception: TALK is
     * never preempted, so its request_stop is only used by stop_all, where a
     * synchronous teardown that also releases the ownership is allowed). */
    void (*request_stop)(void *arg);
    /* Apply a new digital gain to the currently open pipeline.  Optional. */
    void (*apply_gain)(void *arg, float gain_db);
    void *arg;
} audio_output_client_t;

/* Idempotent.  Every producer calls it from its own init; consumers that only
 * need the volume (e.g. early settings restore) rely on ap_main. */
bk_err_t audio_output_init(void);

/* Remember a client without acquiring the speaker, so that
 * audio_output_stop_all() can also flush a session that has not started yet
 * (for example a queued prompt tone). */
bk_err_t audio_output_register_client(audio_output_user_t user,
                                      const audio_output_client_t *client);

/* Take exclusive ownership of the speaker.
 * - free: acquire immediately;
 * - same user: idempotent BK_OK, no nesting count;
 * - current owner TALK: return BK_ERR_BUSY immediately;
 * - current owner lower priority: call its request_stop and wait up to
 *   timeout_ms for the release;
 * - current owner higher priority: wait up to timeout_ms without preempting. */
bk_err_t audio_output_acquire(audio_output_user_t user,
                              const audio_output_client_t *client,
                              uint32_t timeout_ms);
bk_err_t audio_output_release(audio_output_user_t user);

/* Lifecycle operation only (privacy mode / factory reset / whole AV stop).
 * Not a business API: closing alarmSound must use pt_siren_auto_stop() and
 * setState(false) must use pt_siren_set(false).
 * Calls every registered client's request_stop, then waits (bounded) until the
 * owner is released.  Must not be called from a request_stop callback. */
void audio_output_stop_all(uint32_t timeout_ms);

bool audio_output_is_owner(audio_output_user_t user);
audio_output_user_t audio_output_owner(void);

/* Shared volume for prompt tone / siren / talk downlink, 0..100.
 * 80 maps exactly to the old fixed -16 dB digital gain. */
bk_err_t audio_output_set_volume(uint8_t volume);
uint8_t  audio_output_get_volume(void);
float    audio_output_get_dig_gain_db(void);

#ifdef __cplusplus
}
#endif
