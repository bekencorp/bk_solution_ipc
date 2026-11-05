#include <common/bk_include.h>
#include <os/str.h>
#include <os/os.h>

#include "cJSON.h"

#include "doorbell_rpc_internal.h"

#define TAG "db-rpc-img"
#define LOGD(...) BK_LOGD(TAG, ##__VA_ARGS__)

static const char *db_night_vision_name(ipc_night_vision_t mode)
{
    switch (mode)
    {
    case IPC_NIGHT_VISION_ON:
        return "on";
    case IPC_NIGHT_VISION_OFF:
        return "off";
    default:
        return "auto";
    }
}

static bool db_parse_night_vision(const char *text, ipc_night_vision_t *mode)
{
    if (os_strcmp(text, "auto") == 0)
    {
        *mode = IPC_NIGHT_VISION_AUTO;
        return true;
    }
    if (os_strcmp(text, "on") == 0)
    {
        *mode = IPC_NIGHT_VISION_ON;
        return true;
    }
    if (os_strcmp(text, "off") == 0)
    {
        *mode = IPC_NIGHT_VISION_OFF;
        return true;
    }
    return false;
}

/* ---- image.nightVision ---- */

/* doorbell.image.getNightVision -> {"mode": "auto"} */
bk_err_t doorbell_rpc_image_get_night_vision(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    ipc_night_vision_t mode = IPC_NIGHT_VISION_AUTO;
    cJSON *result;

    (void)params;

    if (ops != NULL && ops->get_night_vision != NULL)
    {
        status = ops->get_night_vision(&mode);
    }
    if (status != IPC_DEVICE_CTRL_OK)
    {
        return doorbell_rpc_send_ctrl_status(id, status, NULL);
    }

    result = cJSON_CreateObject();
    if (result == NULL)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_INTERNAL, "no mem", NULL);
    }
    cJSON_AddStringToObject(result, "mode", db_night_vision_name(mode));
    return doorbell_rpc_send_result(id, result);
}

/* doorbell.image.setNightVision : params {"mode": "on"} ->
 * result {"mode": "on", "effective": "immediate"} */
bk_err_t doorbell_rpc_image_set_night_vision(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    cJSON *mode_item = params ? cJSON_GetObjectItem(params, "mode") : NULL;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    ipc_night_vision_t mode;
    ipc_night_vision_t final_mode = IPC_NIGHT_VISION_AUTO;
    cJSON *result;

    if (mode_item == NULL || !cJSON_IsString(mode_item) ||
        !db_parse_night_vision(mode_item->valuestring, &mode))
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Invalid mode", NULL);
    }

    if (ops != NULL && ops->set_night_vision != NULL)
    {
        status = ops->set_night_vision(mode, &final_mode);
    }
    if (status != IPC_DEVICE_CTRL_OK && status != IPC_DEVICE_CTRL_ALREADY)
    {
        return doorbell_rpc_send_ctrl_status(id, status, NULL);
    }

    result = cJSON_CreateObject();
    if (result == NULL)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_INTERNAL, "no mem", NULL);
    }
    cJSON_AddStringToObject(result, "mode", db_night_vision_name(final_mode));
    cJSON_AddStringToObject(result, "effective", "immediate");
    LOGD("night vision set: %s\r\n", db_night_vision_name(final_mode));
    return doorbell_rpc_send_result(id, result);
}
