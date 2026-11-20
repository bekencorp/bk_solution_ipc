#include <common/bk_include.h>
#include <os/os.h>

#include "cJSON.h"

#include "doorbell_devices.h"
#include "ipc_device_control.h"
#include "doorbell_rpc_internal.h"

#define TAG "db-rpc-preview"

/* Playback holds the VIDEO channel; preview must not run concurrently. */
bool doorbell_rpc_playback_active(void)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();

    return (ops != NULL && ops->playback_active != NULL && ops->playback_active());
}

/* Download holds the VIDEO channel; preview must not run concurrently. */
static bool doorbell_rpc_download_active(void)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();

    return (ops != NULL && ops->download_active != NULL && ops->download_active());
}

/* ipc.preview.start : start live uplink. */
bk_err_t doorbell_rpc_preview_start(cJSON *params, cJSON *id)
{
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_OK;

    (void)params;

    if (doorbell_rpc_privacy_enabled())
    {
        status = IPC_DEVICE_CTRL_PRIVACY;
    }
    else if (doorbell_preview_is_on())
    {
        status = IPC_DEVICE_CTRL_ALREADY;
    }
    else if (doorbell_rpc_playback_active())
    {
        status = IPC_DEVICE_CTRL_BUSY;
    }
    else if (doorbell_rpc_download_active())
    {
        status = IPC_DEVICE_CTRL_BUSY;
    }
    else if (!smart_ipc_h264_is_ready())
    {
        status = IPC_DEVICE_CTRL_NOT_READY;
    }
    else if (doorbell_video_transfer_turn_on() != BK_OK)
    {
        status = IPC_DEVICE_CTRL_ERROR;
    }

    return doorbell_rpc_send_ctrl_status(id, status, NULL);
}

/* ipc.preview.stop : stop live uplink. */
bk_err_t doorbell_rpc_preview_stop(cJSON *params, cJSON *id)
{
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_OK;

    (void)params;

    if (!doorbell_preview_is_on())
    {
        status = IPC_DEVICE_CTRL_ALREADY;
    }
    else if (doorbell_video_transfer_turn_off() != BK_OK)
    {
        status = IPC_DEVICE_CTRL_ERROR;
    }

    return doorbell_rpc_send_ctrl_status(id, status, NULL);
}

/* ipc.preview.getStatus : result = { "status": "on" | "off" }. */
bk_err_t doorbell_rpc_preview_get_status(cJSON *params, cJSON *id)
{
    (void)params;
    return doorbell_rpc_send_status(id, doorbell_preview_is_on() ? "on" : "off");
}
