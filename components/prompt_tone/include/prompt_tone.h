#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PROMPT_TONE_BEEP = 0,
    PROMPT_TONE_SIREN,
    PROMPT_TONE_TONE1,
    PROMPT_TONE_TONE2,
    PROMPT_TONE_COUNT,
} prompt_tone_id_t;

bk_err_t prompt_tone_init(void);
bk_err_t prompt_tone_play(prompt_tone_id_t tone);
bk_err_t prompt_tone_stop(void);
bk_err_t prompt_tone_wait_idle(uint32_t timeout_ms);
bool prompt_tone_is_busy(void);
const char *prompt_tone_name(prompt_tone_id_t tone);

bk_err_t prompt_tone_loop_start(prompt_tone_id_t tone, uint32_t max_ms);

bk_err_t prompt_tone_loop_stop(void);
bool prompt_tone_loop_is_active(void);

#ifdef __cplusplus
}
#endif
