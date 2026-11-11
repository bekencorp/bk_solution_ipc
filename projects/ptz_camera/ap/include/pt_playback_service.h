#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * SD card recording playback service.
 *
 * Data path: read MP4 -> demux H264 ES (AVCC) -> convert to Annex-B ->
 * assemble frame_buffer_t -> ntwk_trans_video_send (VIDEO channel).
 * Playback reuses neither the live streaming send thread nor the H264
 * Stream Hub.
 */

bk_err_t pt_playback_service_init(void);
bk_err_t pt_playback_service_deinit(void);

/*
 * Playback command entry points (registered to the playback_* callbacks of
 * ipc_device_control_ops_t respectively).
 * params / id are cJSON handles from JSON-RPC (carried as void* to avoid
 * introducing a cJSON dependency in this public header). Command replies
 * and event reports are handled inside this module.
 */
void pt_playback_service_cmd_query_days(void *params, void *id);
void pt_playback_service_cmd_query_range(void *params, void *id);
void pt_playback_service_cmd_start(void *params, void *id);
void pt_playback_service_cmd_seek(void *params, void *id);
void pt_playback_service_cmd_set_speed(void *params, void *id);
void pt_playback_service_cmd_set_audio(void *params, void *id);
void pt_playback_service_cmd_pause(void *params, void *id);
void pt_playback_service_cmd_resume(void *params, void *id);
void pt_playback_service_cmd_stop(void *params, void *id);
void pt_playback_service_cmd_get_status(void *params, void *id);

/* Whether a playback session is active (used by doorbell.preview.start for live-stream mutual exclusion). */
bool pt_playback_service_is_active(void);

/* Reject new playback sessions during formatting, so a stopped session is not reopened by the client. */
void pt_playback_service_set_format_gate(bool enabled);
/* Stop playback and release resources; returns an error if waiting for the thread to exit times out, in which case the caller must not touch the SD card. */
bk_err_t pt_playback_service_stop(void);

#ifdef __cplusplus
}
#endif
