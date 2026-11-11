#include <common/bk_include.h>
#include <os/mem.h>
#include <os/str.h>
#include <os/os.h>

#include "cJSON.h"
#include "network_transfer.h"

#include "doorbell_jsonrpc.h"
#include "doorbell_rpc_internal.h"

#define TAG "db-rpc"

#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)
#define LOGD(...) BK_LOGD(TAG, ##__VA_ARGS__)

/* method-name -> handler dispatch table (exact match). Covers every opcode of
 * the legacy binary protocol; opcodes not applicable to this product still
 * answer with a JSON-RPC error instead of "method not found". */
static const db_rpc_entry_t s_rpc_table[] =
{
    /* core */
    { "doorbell.service.setType",             doorbell_rpc_service_set_type },
    { "doorbell.misc.ping",                   doorbell_rpc_misc_ping },
    { "doorbell.record.getMode",              doorbell_rpc_record_get_mode },
    { "doorbell.record.setMode",              doorbell_rpc_record_set_mode },
    { "doorbell.record.getEnable",            doorbell_rpc_record_get_enable },
    { "doorbell.record.setEnable",            doorbell_rpc_record_set_enable },
    /* storage */
    { "doorbell.storage.deleteClips",         doorbell_rpc_storage_delete_clips },
    /* preview */
    { "doorbell.preview.start",               doorbell_rpc_preview_start },
    { "doorbell.preview.stop",                doorbell_rpc_preview_stop },
    { "doorbell.preview.getStatus",           doorbell_rpc_preview_get_status },
    /* media: audio */
    { "doorbell.audio.turnOn",                doorbell_rpc_audio_turn_on },
    { "doorbell.audio.turnOff",               doorbell_rpc_audio_turn_off },
    /* sensor / ptz */
    { "doorbell.sensor.getSmartLight",        doorbell_rpc_sensor_get_smart_light },
    { "doorbell.sensor.setSmartLight",        doorbell_rpc_sensor_set_smart_light },
    { "doorbell.sensor.getAlarmSound",        doorbell_rpc_sensor_get_alarm_sound },
    { "doorbell.sensor.setAlarmSound",        doorbell_rpc_sensor_set_alarm_sound },
    { "doorbell.ptz.move",                    doorbell_rpc_ptz_move },
    { "doorbell.ptz.stop",                    doorbell_rpc_ptz_stop },
    { "doorbell.ptz.home",                    doorbell_rpc_ptz_home },
    { "doorbell.ptz.getFollow",               doorbell_rpc_ptz_get_follow },
    { "doorbell.ptz.setFollow",               doorbell_rpc_ptz_set_follow },
    { "doorbell.ptz.getPresets",              doorbell_rpc_ptz_get_presets },
    { "doorbell.ptz.setPreset",               doorbell_rpc_ptz_set_preset },
    { "doorbell.ptz.deletePreset",            doorbell_rpc_ptz_delete_preset },
    { "doorbell.ptz.gotoPreset",              doorbell_rpc_ptz_goto_preset },
    { "doorbell.ptz.getCruise",               doorbell_rpc_ptz_get_cruise },
    { "doorbell.ptz.setCruise",               doorbell_rpc_ptz_set_cruise },
    { "doorbell.ptz.calibrate",               doorbell_rpc_ptz_calibrate },
    /* motion detection */
    { "doorbell.motion.getDetection",         doorbell_rpc_motion_get_detection },
    { "doorbell.motion.setDetection",         doorbell_rpc_motion_set_detection },
    /* storage */
    { "doorbell.storage.getInfo",             doorbell_rpc_storage_get_info },
    { "doorbell.storage.format",              doorbell_rpc_storage_format },
    /* system */
    { "doorbell.device.reboot",               doorbell_rpc_device_reboot },
    /* image */
    { "doorbell.image.getNightVision",        doorbell_rpc_image_get_night_vision },
    { "doorbell.image.setNightVision",        doorbell_rpc_image_set_night_vision },
    { "doorbell.image.getOsd",                doorbell_rpc_image_get_osd },
    { "doorbell.image.setOsd",                doorbell_rpc_image_set_osd },
    { "doorbell.image.getFlip",               doorbell_rpc_image_get_flip },
    { "doorbell.image.setFlip",               doorbell_rpc_image_set_flip },
    { "doorbell.image.getAntiFlicker",        doorbell_rpc_image_get_anti_flicker },
    { "doorbell.image.setAntiFlicker",        doorbell_rpc_image_set_anti_flicker },
    { "doorbell.image.getPrivacy",            doorbell_rpc_image_get_privacy },
    { "doorbell.image.setPrivacy",            doorbell_rpc_image_set_privacy },
    /* playback */
    { "doorbell.playback.queryDays",          doorbell_rpc_playback_query_days },
    { "doorbell.playback.queryRange",         doorbell_rpc_playback_query_range },
    { "doorbell.playback.start",              doorbell_rpc_playback_start },
    { "doorbell.playback.seek",               doorbell_rpc_playback_seek },
    { "doorbell.playback.setSpeed",           doorbell_rpc_playback_set_speed },
    { "doorbell.playback.setAudio",           doorbell_rpc_playback_set_audio },
    { "doorbell.playback.pause",              doorbell_rpc_playback_pause },
    { "doorbell.playback.resume",             doorbell_rpc_playback_resume },
    { "doorbell.playback.stop",               doorbell_rpc_playback_stop },
    { "doorbell.playback.getStatus",          doorbell_rpc_playback_get_status },
};

/* Serializes access to the shared control-channel TX buffer (see
 * doorbell_jsonrpc_init()). */
static beken_mutex_t s_tx_lock = NULL;

bk_err_t doorbell_jsonrpc_init(void)
{
    if (s_tx_lock != NULL)
    {
        return BK_OK;
    }
    if (rtos_init_mutex(&s_tx_lock) != BK_OK)
    {
        s_tx_lock = NULL;
        return BK_FAIL;
    }
    return BK_OK;
}

static cJSON *db_rpc_new_msg(void)
{
    cJSON *root = cJSON_CreateObject();

    if (root != NULL)
    {
        cJSON_AddStringToObject(root, "jsonrpc", "2.0");
    }
    return root;
}

/* Serialize @p root, send over the JSON-framed control channel, then free. */
static bk_err_t db_rpc_send_json(cJSON *root)
{
    char *text;
    uint32_t len;
    int ret;

    if (root == NULL)
    {
        return BK_FAIL;
    }

    text = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);

    if (text == NULL)
    {
        LOGE("%s: print failed\n", __func__);
        return BK_FAIL;
    }

    len = (uint32_t)os_strlen(text);
    /* Log outgoing JSON so CLI loopback self-test (no network send) can still
     * observe result/error responses on the serial console. */
    LOGI("TX: %s\n", text);
    /* The control-channel TX buffer is shared and not re-entrant; responses
     * (CTRL RX thread) and playback notifications (worker threads) can race. */
    if (s_tx_lock != NULL)
    {
        (void)rtos_lock_mutex(&s_tx_lock);
    }
    ret = ntwk_trans_ctrl_send((uint8_t *)text, len);
    if (s_tx_lock != NULL)
    {
        (void)rtos_unlock_mutex(&s_tx_lock);
    }
    cJSON_free(text);

    if (ret < 0)
    {
        LOGW("%s: ctrl_send failed, ret=%d\n", __func__, ret);
        return BK_FAIL;
    }
    return BK_OK;
}

static void db_rpc_attach_id(cJSON *root, cJSON *id)
{
    if (id != NULL)
    {
        cJSON_AddItemToObject(root, "id", cJSON_Duplicate(id, 1));
    }
    else
    {
        cJSON_AddNullToObject(root, "id");
    }
}

bk_err_t doorbell_rpc_send_result(cJSON *id, cJSON *result)
{
    cJSON *root = db_rpc_new_msg();

    if (root == NULL)
    {
        if (result != NULL)
        {
            cJSON_Delete(result);
        }
        return BK_FAIL;
    }

    if (result != NULL)
    {
        cJSON_AddItemToObject(root, "result", result);
    }
    else
    {
        cJSON_AddNullToObject(root, "result");
    }

    db_rpc_attach_id(root, id);
    return db_rpc_send_json(root);
}

bk_err_t doorbell_rpc_send_result_null(cJSON *id)
{
    return doorbell_rpc_send_result(id, NULL);
}

bk_err_t doorbell_rpc_send_status(cJSON *id, const char *status)
{
    cJSON *result = cJSON_CreateObject();

    if (result == NULL)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_INTERNAL, "no mem", NULL);
    }
    cJSON_AddStringToObject(result, "status", status ? status : "off");
    return doorbell_rpc_send_result(id, result);
}

bk_err_t doorbell_rpc_send_error(cJSON *id, int code, const char *message, cJSON *data)
{
    cJSON *root;
    cJSON *err;

    root = db_rpc_new_msg();
    if (root == NULL)
    {
        if (data != NULL)
        {
            cJSON_Delete(data);
        }
        return BK_FAIL;
    }

    err = cJSON_CreateObject();
    if (err == NULL)
    {
        if (data != NULL)
        {
            cJSON_Delete(data);
        }
        cJSON_Delete(root);
        return BK_FAIL;
    }

    cJSON_AddNumberToObject(err, "code", code);
    cJSON_AddStringToObject(err, "message", message ? message : "");
    if (data != NULL)
    {
        cJSON_AddItemToObject(err, "data", data);
    }

    cJSON_AddItemToObject(root, "error", err);
    db_rpc_attach_id(root, id);
    return db_rpc_send_json(root);
}

bk_err_t doorbell_rpc_send_ctrl_status(cJSON *id,
                                       ipc_device_ctrl_status_t status,
                                       cJSON *ok_result)
{
    int code;
    const char *message;

    switch (status)
    {
        case IPC_DEVICE_CTRL_OK:
        case IPC_DEVICE_CTRL_ALREADY:
            return doorbell_rpc_send_result(id, ok_result);

        case IPC_DEVICE_CTRL_UNSUPPORTED:
            code = DB_RPC_ERR_NOT_SUPPORT;
            message = "not supported";
            break;

        case IPC_DEVICE_CTRL_INVALID_PARAM:
            code = DB_RPC_ERR_PARAMS;
            message = "invalid params";
            break;

        case IPC_DEVICE_CTRL_BUSY:
            code = DB_RPC_ERR_BUSY;
            message = "busy";
            break;

        case IPC_DEVICE_CTRL_NOT_READY:
            code = DB_RPC_ERR_NOT_READY;
            message = "not ready";
            break;

        case IPC_DEVICE_CTRL_PRIVACY:
            code = DB_RPC_ERR_PRIVACY;
            message = "privacy mode";
            break;

        case IPC_DEVICE_CTRL_ERROR:
        default:
            code = DB_RPC_ERR_INTERNAL;
            message = "internal error";
            break;
    }

    if (ok_result != NULL)
    {
        cJSON_Delete(ok_result);
    }
    return doorbell_rpc_send_error(id, code, message, NULL);
}

bk_err_t doorbell_jsonrpc_send_notify(const char *method, void *params)
{
    cJSON *root = db_rpc_new_msg();

    if (root == NULL)
    {
        if (params != NULL)
        {
            cJSON_Delete((cJSON *)params);
        }
        return BK_FAIL;
    }

    cJSON_AddStringToObject(root, "method", method ? method : "");
    if (params != NULL)
    {
        cJSON_AddItemToObject(root, "params", (cJSON *)params);
    }
    return db_rpc_send_json(root);
}

static void db_rpc_dispatch_request(const char *method, cJSON *params, cJSON *id)
{
    uint32_t i;

    for (i = 0; i < sizeof(s_rpc_table) / sizeof(s_rpc_table[0]); i++)
    {
        if (os_strcmp(method, s_rpc_table[i].method) == 0)
        {
            s_rpc_table[i].fn(params, id);
            return;
        }
    }

    LOGW("%s: method not found: %s\n", __func__, method);
    /* Only answer method-not-found for requests (with id). Notifications
     * (no id) are silently ignored per JSON-RPC 2.0 semantics. */
    if (id != NULL)
    {
        doorbell_rpc_send_error(id, DB_RPC_ERR_METHOD, "method not found", NULL);
    }
}

void doorbell_jsonrpc_handle_cmd(const char *json, uint32_t length)
{
    cJSON *root;
    cJSON *method;
    cJSON *params;
    cJSON *id;

    if (json == NULL || length == 0)
    {
        LOGE("%s: empty json\n", __func__);
        return;
    }

    /* Log incoming JSON so APP requests (including malformed ones) can be
     * matched against the TX responses on the serial console. */
    LOGI("RX: %s\n", json);

    root = cJSON_Parse(json);
    if (root == NULL)
    {
        LOGE("%s: parse error\n", __func__);
        doorbell_rpc_send_error(NULL, DB_RPC_ERR_PARSE, "parse error", NULL);
        return;
    }

    method = cJSON_GetObjectItem(root, "method");
    if (method != NULL && cJSON_IsString(method))
    {
        params = cJSON_GetObjectItem(root, "params");
        id = cJSON_GetObjectItem(root, "id");
        LOGD("%s: method=%s%s\n", __func__, method->valuestring,
             id ? " (request)" : " (notify)");
        db_rpc_dispatch_request(method->valuestring, params, id);
    }
    else
    {
        /* No method field => this is a response from the peer (e.g. to our
         * notification). Nothing to do on the device side. */
        LOGD("%s: peer response, ignored\n", __func__);
    }

    cJSON_Delete(root);
}
