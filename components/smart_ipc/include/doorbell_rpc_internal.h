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

/* true while image privacy mode forbids live/recorded video. */
bool doorbell_rpc_privacy_enabled(void);

/* ---- domain handlers ---- */

/* doorbell_rpc_core.c */
bk_err_t doorbell_rpc_service_set_type(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_misc_ping(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_record_get_mode(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_record_set_mode(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_record_get_enable(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_record_set_enable(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_storage_delete_clips(cJSON *params, cJSON *id);

/* doorbell_rpc_preview.c */
bk_err_t doorbell_rpc_preview_start(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_preview_stop(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_preview_get_status(cJSON *params, cJSON *id);

/* doorbell_rpc_media.c */
bk_err_t doorbell_rpc_audio_turn_on(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_audio_turn_off(cJSON *params, cJSON *id);

/* doorbell_rpc_device.c */
bk_err_t doorbell_rpc_sensor_get_smart_light(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_sensor_set_smart_light(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_sensor_get_alarm_sound(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_sensor_set_alarm_sound(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_ptz_move(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_ptz_stop(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_ptz_home(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_ptz_get_follow(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_ptz_set_follow(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_storage_get_info(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_storage_format(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_ptz_get_presets(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_ptz_set_preset(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_ptz_delete_preset(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_ptz_goto_preset(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_ptz_get_cruise(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_ptz_set_cruise(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_ptz_calibrate(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_motion_get_detection(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_motion_set_detection(cJSON *params, cJSON *id);

/* doorbell_rpc_system.c */
bk_err_t doorbell_rpc_device_reboot(cJSON *params, cJSON *id);

/* doorbell_rpc_image.c */
bk_err_t doorbell_rpc_image_get_night_vision(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_image_set_night_vision(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_image_get_osd(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_image_set_osd(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_image_get_flip(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_image_set_flip(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_image_get_anti_flicker(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_image_set_anti_flicker(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_image_get_privacy(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_image_set_privacy(cJSON *params, cJSON *id);

/* doorbell_rpc_playback.c */
bk_err_t doorbell_rpc_playback_query_days(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_playback_query_range(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_playback_start(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_playback_seek(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_playback_set_speed(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_playback_set_audio(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_playback_pause(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_playback_resume(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_playback_stop(cJSON *params, cJSON *id);
bk_err_t doorbell_rpc_playback_get_status(cJSON *params, cJSON *id);

#ifdef __cplusplus
}
#endif

#endif /* __DOORBELL_RPC_INTERNAL_H__ */
