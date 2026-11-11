#pragma once

#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Always-on microphone pump: owns the audio_stream_hub and keeps the capture
 * pipeline running so recording, playback and future dB detection share one
 * mic stream. Idempotent.
 */
bk_err_t audio_frame_pump_start(void);

/*
 * Stop the microphone capture and release the record/hub resources. Called
 * when the camera turns off (for example image privacy mode). Idempotent.
 */
bk_err_t audio_frame_pump_stop(void);

#ifdef __cplusplus
}
#endif
