#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    IPC_DEVICE_CTRL_OK = 0,
    IPC_DEVICE_CTRL_ERROR = 1,
    IPC_DEVICE_CTRL_ALREADY = 2,
    IPC_DEVICE_CTRL_UNSUPPORTED = 3,
    IPC_DEVICE_CTRL_INVALID_PARAM = 4,
    IPC_DEVICE_CTRL_BUSY = 5,
    IPC_DEVICE_CTRL_NOT_READY = 6,
    IPC_DEVICE_CTRL_PRIVACY = 7,
} ipc_device_ctrl_status_t;

typedef enum {
    IPC_PTZ_DIR_UP = 1,
    IPC_PTZ_DIR_DOWN = 2,
    IPC_PTZ_DIR_LEFT = 3,
    IPC_PTZ_DIR_RIGHT = 4,
} ipc_ptz_direction_t;

typedef enum {
    IPC_RECORD_MODE_EVENT = 0,
    IPC_RECORD_MODE_CONTINUOUS = 1,
} ipc_record_mode_t;

/* Values match the persisted protocol enum stored in PT_SLOT_NIGHT_VISION */
typedef enum {
    IPC_NIGHT_VISION_AUTO = 0,
    IPC_NIGHT_VISION_ON = 1,
    IPC_NIGHT_VISION_OFF = 2,
} ipc_night_vision_t;

/* Values match the persisted protocol enum stored in PT_SLOT_ANTI_FLICKER */
typedef enum {
    IPC_ANTI_FLICKER_OFF = 0,
    IPC_ANTI_FLICKER_50HZ = 1,
    IPC_ANTI_FLICKER_60HZ = 2,
} ipc_anti_flicker_t;

/* Values match the persisted protocol enum stored in PT_SLOT_FLIP_ENABLE */
typedef enum {
    IPC_IMAGE_FLIP_OFF = 0,
    IPC_IMAGE_FLIP_180 = 1,
    IPC_IMAGE_FLIP_MIRROR = 2,
} ipc_image_flip_t;

#define IPC_PTZ_PRESET_MAX          4
#define IPC_PTZ_CRUISE_WINDOW_MAX   4

/* Preset slot snapshot. Coordinates live on the device only; the APP just
 * passes the slot index and never caches pan/tilt. */
typedef struct {
    uint8_t  used;   /* 0 empty / 1 stored */
    uint16_t pan;    /* motor pan steps, 0..4050 */
    uint16_t tilt;   /* motor tilt steps, 0..1100 */
} ipc_ptz_preset_t;

typedef struct {
    ipc_device_ctrl_status_t (*get_smart_light)(bool *enabled);
    ipc_device_ctrl_status_t (*set_smart_light)(bool enabled,
                                                 bool *final_enabled);
    /* Night vision mode: auto follows ambient luminance, on forces the IR
     * path, off forces the color/day path. */
    ipc_device_ctrl_status_t (*get_night_vision)(ipc_night_vision_t *mode);
    ipc_device_ctrl_status_t (*set_night_vision)(ipc_night_vision_t mode,
                                                 ipc_night_vision_t *final_mode);
    /* Timestamp watermark burned into the encoded video (live + recording). */
    ipc_device_ctrl_status_t (*get_osd)(bool *enabled);
    ipc_device_ctrl_status_t (*set_osd)(bool enabled, bool *final_enabled);
    /* Image orientation: off, 180-degree flip or left-right mirror.
     * PTZ directions follow the selected mode. */
    ipc_device_ctrl_status_t (*get_flip)(ipc_image_flip_t *mode);
    ipc_device_ctrl_status_t (*set_flip)(ipc_image_flip_t mode,
                                         ipc_image_flip_t *final_mode);
    /* AE anti-flicker frequency; takes effect on the running ISP. */
    ipc_device_ctrl_status_t (*get_anti_flicker)(ipc_anti_flicker_t *mode);
    ipc_device_ctrl_status_t (*set_anti_flicker)(ipc_anti_flicker_t mode,
                                                 ipc_anti_flicker_t *final_mode);
    /* Image privacy: sensor, encoder and microphone are off while it is on. */
    ipc_device_ctrl_status_t (*get_privacy)(bool *enabled);
    ipc_device_ctrl_status_t (*set_privacy)(bool enabled,
                                            bool *final_enabled);
    /* Live preview, two-way audio and playback are rejected while privacy is
     * on. */
    bool (*privacy_enabled)(void);
    ipc_device_ctrl_status_t (*ptz_move)(ipc_ptz_direction_t direction,
                                         uint8_t speed,
                                         uint16_t duration_ms);
    ipc_device_ctrl_status_t (*ptz_stop)(void);
    ipc_device_ctrl_status_t (*ptz_home)(void);
    /* Preset points: device-owned coordinates, APP only uses the slot index. */
    ipc_device_ctrl_status_t (*ptz_get_presets)(ipc_ptz_preset_t *presets,
                                                uint8_t *count);
    ipc_device_ctrl_status_t (*ptz_set_preset)(uint8_t index,
                                               ipc_ptz_preset_t *saved);
    ipc_device_ctrl_status_t (*ptz_delete_preset)(uint8_t index);
    /* Asynchronous, result is accepted before the motor starts. */
    ipc_device_ctrl_status_t (*ptz_goto_preset)(uint8_t index);
    /* Cruise: windows are local time of day in minutes (0..1439); an all-zero
     * list means all day. mode: 0 panorama / 1 preset. */
    ipc_device_ctrl_status_t (*ptz_get_cruise)(
        bool *enabled, uint8_t *mode,
        uint16_t windows[IPC_PTZ_CRUISE_WINDOW_MAX][2]);
    ipc_device_ctrl_status_t (*ptz_set_cruise)(
        bool enabled, uint8_t mode,
        const uint16_t windows[IPC_PTZ_CRUISE_WINDOW_MAX][2]);
    /* Asynchronous: rebuilds the zero point, then returns to the saved
     * position. No status query by design. */
    ipc_device_ctrl_status_t (*ptz_calibrate)(void);
    /* Master switch for auto-follow. Disabling it stops the motor immediately
     * and clears the follow state. */
    ipc_device_ctrl_status_t (*get_follow)(bool *enabled);
    ipc_device_ctrl_status_t (*set_follow)(bool enabled, bool *final_enabled);
    ipc_device_ctrl_status_t (*get_alarm_sound)(bool *enabled);
    ipc_device_ctrl_status_t (*set_alarm_sound)(bool enabled,
                                                 bool *final_enabled);
    ipc_device_ctrl_status_t (*get_siren)(bool *enabled);
    ipc_device_ctrl_status_t (*set_siren)(bool enabled, bool *final_enabled);
    ipc_device_ctrl_status_t (*get_speaker_volume)(uint8_t *volume);
    ipc_device_ctrl_status_t (*set_speaker_volume)(uint8_t volume,
                                                   uint8_t *final_volume);
    ipc_device_ctrl_status_t (*get_sound_detection)(bool *enabled);
    ipc_device_ctrl_status_t (*set_sound_detection)(bool enabled,
                                                    bool *final_enabled);
    ipc_device_ctrl_status_t (*get_sound_sensitivity)(uint8_t *level);
    ipc_device_ctrl_status_t (*set_sound_sensitivity)(uint8_t level,
                                                      uint8_t *final_level);
    /* Record mode (served by ipc.config.set field record.mode). */
    ipc_device_ctrl_status_t (*get_record_mode)(ipc_record_mode_t *mode);
    ipc_device_ctrl_status_t (*set_record_mode)(ipc_record_mode_t mode,
                                                ipc_record_mode_t *final_mode);
    /* Master record switch (served by ipc.config.set field record.enable). */
    ipc_device_ctrl_status_t (*get_record_enable)(bool *enabled);
    ipc_device_ctrl_status_t (*set_record_enable)(bool enabled,
                                                  bool *final_enabled);
    /* Asynchronous delete of finalized clips. utc_list holds utc_start values;
     * the day of each clip is derived from its timestamp. Returns once accepted. */
    ipc_device_ctrl_status_t (*delete_record_clips)(const uint32_t *utc_list,
                                                     uint32_t count,
                                                     uint32_t *out_count);
    void (*cmd_disconnected)(void);
    /* Playback: one entry per command. params/id are the cJSON handles of the
     * JSON-RPC request (see doorbell_jsonrpc.h); the implementation is
     * responsible for responses and event notifications (including
     * variable-length lists). */
    void (*playback_query_days)(void *params, void *id);
    void (*playback_query_range)(void *params, void *id);
    void (*playback_start)(void *params, void *id);
    void (*playback_seek)(void *params, void *id);
    void (*playback_set_speed)(void *params, void *id);
    void (*playback_set_audio)(void *params, void *id);
    void (*playback_pause)(void *params, void *id);
    void (*playback_resume)(void *params, void *id);
    void (*playback_stop)(void *params, void *id);
    void (*playback_get_status)(void *params, void *id);
    /* Whether a playback session is active (used by ipc.preview.start for
     * live-stream mutual exclusion). */
    bool (*playback_active)(void);
    /* Download: one entry per command; params/id are the cJSON handles of the
     * JSON-RPC request and the implementation replies. */
    void (*download_start)(void *params, void *id);
    void (*download_stop)(void *params, void *id);
    /* Whether a download session is active (used by preview.start / format). */
    bool (*download_active)(void);
    /* Query SD card status, capacity and format progress. */
    void (*storage_get_info)(void *params, void *id);
    /* SD card format: the implementation handles async execution, the command
     * response and the result notification. */
    void (*storage_format)(void *params, void *id);
    /* Device reboot: the implementation handles the response and the async
     * graceful shutdown. */
    void (*device_reboot)(void *params, void *id);
    /* Motion detection cloud-alarm switch; off keeps local record/follow */
    ipc_device_ctrl_status_t (*get_motion_detection)(bool *enabled);
    ipc_device_ctrl_status_t (*set_motion_detection)(bool enabled,
                                                     bool *final_enabled);
} ipc_device_control_ops_t;

bk_err_t ipc_device_control_register(const ipc_device_control_ops_t *ops);
void ipc_device_control_cmd_disconnected(void);

/* Access the registered ops (may be NULL before registration). */
const ipc_device_control_ops_t *ipc_device_control_get_ops(void);

#ifdef __cplusplus
}
#endif
