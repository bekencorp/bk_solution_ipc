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

typedef struct {
    ipc_device_ctrl_status_t (*get_human_detection)(bool *enabled);
    ipc_device_ctrl_status_t (*set_human_detection)(bool enabled,
                                                     bool *final_enabled);
    ipc_device_ctrl_status_t (*get_smart_light)(bool *enabled);
    ipc_device_ctrl_status_t (*set_smart_light)(bool enabled,
                                                 bool *final_enabled);
    ipc_device_ctrl_status_t (*ptz_move)(ipc_ptz_direction_t direction,
                                         uint8_t speed,
                                         uint16_t duration_ms);
    ipc_device_ctrl_status_t (*ptz_stop)(void);
    ipc_device_ctrl_status_t (*ptz_home)(void);
    ipc_device_ctrl_status_t (*get_alarm_sound)(bool *enabled);
    ipc_device_ctrl_status_t (*set_alarm_sound)(bool enabled,
                                                 bool *final_enabled);
    /* Session-level 3DNR pipeline selection. set_3dnr only updates the RAM
     * flag; the new pipeline is built at the next camera turn-on. */
    ipc_device_ctrl_status_t (*get_3dnr)(bool *enabled);
    ipc_device_ctrl_status_t (*set_3dnr)(bool enabled, bool *final_enabled);
    void (*cmd_disconnected)(void);
} ipc_device_control_ops_t;

bk_err_t ipc_device_control_register(const ipc_device_control_ops_t *ops);
void ipc_device_control_cmd_disconnected(void);

#ifdef __cplusplus
}
#endif
