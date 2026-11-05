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
    /* 180-degree image flip (mirror + vflip); PTZ directions follow it. */
    ipc_device_ctrl_status_t (*get_flip)(bool *enabled);
    ipc_device_ctrl_status_t (*set_flip)(bool enabled, bool *final_enabled);
    /* AE anti-flicker frequency; takes effect on the running ISP. */
    ipc_device_ctrl_status_t (*get_anti_flicker)(ipc_anti_flicker_t *mode);
    ipc_device_ctrl_status_t (*set_anti_flicker)(ipc_anti_flicker_t mode,
                                                 ipc_anti_flicker_t *final_mode);
    ipc_device_ctrl_status_t (*ptz_move)(ipc_ptz_direction_t direction,
                                         uint8_t speed,
                                         uint16_t duration_ms);
    ipc_device_ctrl_status_t (*ptz_stop)(void);
    ipc_device_ctrl_status_t (*ptz_home)(void);
    /* Master switch for auto-follow. Disabling it stops the motor immediately
     * and clears the follow state. */
    ipc_device_ctrl_status_t (*get_follow)(bool *enabled);
    ipc_device_ctrl_status_t (*set_follow)(bool enabled, bool *final_enabled);
    ipc_device_ctrl_status_t (*get_alarm_sound)(bool *enabled);
    ipc_device_ctrl_status_t (*set_alarm_sound)(bool enabled,
                                                 bool *final_enabled);
    /* Record mode (handled by doorbell.record.getMode / setMode). */
    ipc_device_ctrl_status_t (*get_record_mode)(ipc_record_mode_t *mode);
    ipc_device_ctrl_status_t (*set_record_mode)(ipc_record_mode_t mode,
                                                ipc_record_mode_t *final_mode);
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
    /* Whether a playback session is active (used by doorbell.preview.start for
     * live-stream mutual exclusion). */
    bool (*playback_active)(void);
    /* SD 卡状态、容量和格式化进度查询。 */
    void (*storage_get_info)(void *params, void *id);
    /* SD 卡格式化：实现负责异步执行、命令应答和结果通知。 */
    void (*storage_format)(void *params, void *id);
    /* 设备重启：实现负责应答和异步优雅关机。 */
    void (*device_reboot)(void *params, void *id);
} ipc_device_control_ops_t;

bk_err_t ipc_device_control_register(const ipc_device_control_ops_t *ops);
void ipc_device_control_cmd_disconnected(void);

/* Access the registered ops (may be NULL before registration). */
const ipc_device_control_ops_t *ipc_device_control_get_ops(void);

#ifdef __cplusplus
}
#endif
