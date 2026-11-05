#ifndef __DOORBELL_RPC_INTERNAL_H__
#define __DOORBELL_RPC_INTERNAL_H__

#include "doorbell_jsonrpc.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Handler signature: params/id are borrowed from the parsed request root
 * and MUST NOT be deleted by the handler. */
typedef bk_err_t (*db_rpc_handler_t)(cJSON *params, cJSON *id);

typedef struct
{
    const char *method;
    db_rpc_handler_t fn;
} db_rpc_entry_t;

/* true while a playback session holds the VIDEO channel. */
bool doorbell_rpc_playback_active(void);

/* ---- domain handlers ---- */

/* doorbell_rpc_core.c */
bk_err_t doorbell_rpc_service_set_type(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_session_set_keepalive(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_misc_ping(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_record_get_mode(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_record_set_mode(cJSON *params, cJSON *id);

/* doorbell_rpc_preview.c */
bk_err_t doorbell_rpc_preview_start(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_preview_stop(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_preview_get_status(cJSON *params, cJSON *id);

/* doorbell_rpc_media.c */
bk_err_t doorbell_rpc_device_get_supported_cameras(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_device_get_supported_lcds(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_device_get_supported_mics(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_device_get_supported_speakers(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_camera_turn_on(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_camera_turn_off(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_camera_get_status(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_audio_turn_on(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_audio_turn_off(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_audio_get_status(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_audio_set_acoustics(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_lcd_turn_on(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_lcd_turn_off(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_lcd_get_status(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_image_capture(cJSON *params, cJSON *id);

/* doorbell_rpc_device.c */
bk_err_t doorbell_rpc_sensor_get_human_detection(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_sensor_set_human_detection(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_sensor_get_smart_light(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_sensor_set_smart_light(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_sensor_get_alarm_sound(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_sensor_set_alarm_sound(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_image_get_3dnr(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_image_set_3dnr(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_ptz_move(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_ptz_stop(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_ptz_home(cJSON *params, cJSON *id);

/* doorbell_rpc_playback.c */
bk_err_t doorbell_rpc_playback_query_days(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_playback_query_range(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_playback_start(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_playback_seek(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_playback_pause(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_playback_resume(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_playback_stop(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_playback_get_status(cJSON *params, cJSON *id);

#ifdef __cplusplus
}
#endif

#endif /* __DOORBELL_RPC_INTERNAL_H__ */
