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

static const char *db_anti_flicker_name(ipc_anti_flicker_t mode)
{
    switch (mode)
    {
    case IPC_ANTI_FLICKER_50HZ:
        return "50hz";
    case IPC_ANTI_FLICKER_60HZ:
        return "60hz";
    default:
        return "off";
    }
}

static bool db_parse_anti_flicker(const char *text, ipc_anti_flicker_t *mode)
{
    if (os_strcmp(text, "off") == 0)
    {
        *mode = IPC_ANTI_FLICKER_OFF;
        return true;
    }
    if (os_strcmp(text, "50hz") == 0)
    {
        *mode = IPC_ANTI_FLICKER_50HZ;
        return true;
    }
    if (os_strcmp(text, "60hz") == 0)
    {
        *mode = IPC_ANTI_FLICKER_60HZ;
        return true;
    }
    return false;
}

static const char *db_image_flip_name(ipc_image_flip_t mode)
{
    switch (mode)
    {
    case IPC_IMAGE_FLIP_180:
        return "flip180";
    case IPC_IMAGE_FLIP_MIRROR:
        return "mirror";
    default:
        return "off";
    }
}

static bool db_parse_image_flip(const char *text, ipc_image_flip_t *mode)
{
    if (os_strcmp(text, "off") == 0)
    {
        *mode = IPC_IMAGE_FLIP_OFF;
        return true;
    }
    if (os_strcmp(text, "flip180") == 0)
    {
        *mode = IPC_IMAGE_FLIP_180;
        return true;
    }
    if (os_strcmp(text, "mirror") == 0)
    {
        *mode = IPC_IMAGE_FLIP_MIRROR;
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

/* ---- image.osd ---- */

/* doorbell.image.getOsd -> {"enabled": true} */
bk_err_t doorbell_rpc_image_get_osd(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    bool enabled = false;
    cJSON *result;

    (void)params;

    if (ops != NULL && ops->get_osd != NULL)
    {
        status = ops->get_osd(&enabled);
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
    cJSON_AddBoolToObject(result, "enabled", enabled);
    return doorbell_rpc_send_result(id, result);
}

/* doorbell.image.setOsd : params {"enabled": true} ->
 * result {"enabled": true, "effective": "immediate"} */
bk_err_t doorbell_rpc_image_set_osd(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    cJSON *enabled_item = params ? cJSON_GetObjectItem(params, "enabled") : NULL;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    bool enabled;
    bool final_enabled = false;
    cJSON *result;

    if (enabled_item == NULL || !cJSON_IsBool(enabled_item))
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Invalid enabled", NULL);
    }
    enabled = cJSON_IsTrue(enabled_item) ? true : false;

    if (ops != NULL && ops->set_osd != NULL)
    {
        status = ops->set_osd(enabled, &final_enabled);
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
    cJSON_AddBoolToObject(result, "enabled", final_enabled);
    cJSON_AddStringToObject(result, "effective", "immediate");
    LOGD("osd set: %u\r\n", (unsigned int)final_enabled);
    return doorbell_rpc_send_result(id, result);
}

/* ---- image.flip ---- */

/* doorbell.image.getFlip -> {"mode": "off"} */
bk_err_t doorbell_rpc_image_get_flip(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    ipc_image_flip_t mode = IPC_IMAGE_FLIP_OFF;
    cJSON *result;

    (void)params;

    if (ops != NULL && ops->get_flip != NULL)
    {
        status = ops->get_flip(&mode);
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
    cJSON_AddStringToObject(result, "mode", db_image_flip_name(mode));
    return doorbell_rpc_send_result(id, result);
}

/* doorbell.image.setFlip : params {"mode": "mirror"} ->
 * result {"mode": "mirror", "effective": "immediate"} */
bk_err_t doorbell_rpc_image_set_flip(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    cJSON *mode_item = params ? cJSON_GetObjectItem(params, "mode") : NULL;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    ipc_image_flip_t mode = IPC_IMAGE_FLIP_OFF;
    ipc_image_flip_t final_mode = IPC_IMAGE_FLIP_OFF;
    cJSON *result;

    if (mode_item == NULL || !cJSON_IsString(mode_item) ||
        !db_parse_image_flip(mode_item->valuestring, &mode))
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Invalid mode", NULL);
    }

    if (ops != NULL && ops->set_flip != NULL)
    {
        status = ops->set_flip(mode, &final_mode);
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
    cJSON_AddStringToObject(result, "mode", db_image_flip_name(final_mode));
    cJSON_AddStringToObject(result, "effective", "immediate");
    LOGD("flip set: %s\r\n", db_image_flip_name(final_mode));
    return doorbell_rpc_send_result(id, result);
}

/* ---- image.antiFlicker ---- */

/* doorbell.image.getAntiFlicker -> {"mode": "off"} */
bk_err_t doorbell_rpc_image_get_anti_flicker(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    ipc_anti_flicker_t mode = IPC_ANTI_FLICKER_OFF;
    cJSON *result;

    (void)params;

    if (ops != NULL && ops->get_anti_flicker != NULL)
    {
        status = ops->get_anti_flicker(&mode);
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
    cJSON_AddStringToObject(result, "mode", db_anti_flicker_name(mode));
    return doorbell_rpc_send_result(id, result);
}

/* doorbell.image.setAntiFlicker : params {"mode": "60hz"} ->
 * result {"mode": "60hz", "effective": "immediate"} */
bk_err_t doorbell_rpc_image_set_anti_flicker(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    cJSON *mode_item = params ? cJSON_GetObjectItem(params, "mode") : NULL;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    ipc_anti_flicker_t mode = IPC_ANTI_FLICKER_OFF;
    ipc_anti_flicker_t final_mode = IPC_ANTI_FLICKER_OFF;
    cJSON *result;

    if (mode_item == NULL || !cJSON_IsString(mode_item) ||
        !db_parse_anti_flicker(mode_item->valuestring, &mode))
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Invalid mode", NULL);
    }

    if (ops != NULL && ops->set_anti_flicker != NULL)
    {
        status = ops->set_anti_flicker(mode, &final_mode);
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
    cJSON_AddStringToObject(result, "mode", db_anti_flicker_name(final_mode));
    cJSON_AddStringToObject(result, "effective", "immediate");
    LOGD("anti-flicker set: %s\r\n", db_anti_flicker_name(final_mode));
    return doorbell_rpc_send_result(id, result);
}

/* ---- privacy ---- */

/* doorbell.image.getPrivacy -> {"enabled": false} */
bk_err_t doorbell_rpc_image_get_privacy(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    bool enabled = false;
    cJSON *result;

    (void)params;

    if (ops != NULL && ops->get_privacy != NULL)
    {
        status = ops->get_privacy(&enabled);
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
    cJSON_AddBoolToObject(result, "enabled", enabled);
    return doorbell_rpc_send_result(id, result);
}

/* doorbell.image.setPrivacy : params {"enabled": true} ->
 * result {"enabled": true}. The reply is sent after the capture pipeline has
 * been torn down or rebuilt. */
bk_err_t doorbell_rpc_image_set_privacy(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    cJSON *enabled_item = params ? cJSON_GetObjectItem(params, "enabled") : NULL;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    bool enabled;
    bool final_enabled = false;
    cJSON *result;

    if (enabled_item == NULL || !cJSON_IsBool(enabled_item))
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Invalid enabled", NULL);
    }
    enabled = cJSON_IsTrue(enabled_item) ? true : false;

    if (ops != NULL && ops->set_privacy != NULL)
    {
        status = ops->set_privacy(enabled, &final_enabled);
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
    cJSON_AddBoolToObject(result, "enabled", final_enabled);
    LOGD("privacy set: %u\r\n", (unsigned int)final_enabled);
    return doorbell_rpc_send_result(id, result);
}
