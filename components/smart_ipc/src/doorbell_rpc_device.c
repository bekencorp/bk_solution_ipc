#include <common/bk_include.h>
#include <os/mem.h>
#include <os/str.h>
#include <os/os.h>

#include "cJSON.h"

#include "doorbell_rpc_internal.h"

#define TAG "db-rpc-dev"
#define LOGD(...) BK_LOGD(TAG, ##__VA_ARGS__)

static cJSON *db_json_int(cJSON *obj, const char *key)
{
    cJSON *it = obj ? cJSON_GetObjectItem(obj, key) : NULL;
    return (it != NULL && cJSON_IsNumber(it)) ? it : NULL;
}

static const ipc_device_control_ops_t *db_rpc_ops(void)
{
    return ipc_device_control_get_ops();
}

/* ---- boolean switches: smart light / alarm sound ---- */

typedef ipc_device_ctrl_status_t (*db_rpc_get_bool_fn)(bool *enabled);
typedef ipc_device_ctrl_status_t (*db_rpc_set_bool_fn)(bool enabled, bool *final_enabled);

static bk_err_t db_rpc_send_bool(cJSON *id, ipc_device_ctrl_status_t status, bool enabled)
{
    cJSON *result;

    if (status != IPC_DEVICE_CTRL_OK && status != IPC_DEVICE_CTRL_ALREADY)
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

static bk_err_t db_rpc_get_bool(cJSON *params, cJSON *id, db_rpc_get_bool_fn fn)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    bool enabled = false;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;

    (void)params;

    if (ops != NULL && fn != NULL)
    {
        status = fn(&enabled);
    }
    return db_rpc_send_bool(id, status, enabled);
}

static bk_err_t db_rpc_set_bool(cJSON *params, cJSON *id, db_rpc_set_bool_fn fn)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    cJSON *enabled = params ? cJSON_GetObjectItem(params, "enabled") : NULL;
    bool final_enabled = false;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;

    if (enabled == NULL || (!cJSON_IsBool(enabled) && !cJSON_IsNumber(enabled)))
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Invalid enabled", NULL);
    }
    if (ops != NULL && fn != NULL)
    {
        status = fn(cJSON_IsTrue(enabled) || (cJSON_IsNumber(enabled) && enabled->valueint != 0),
                    &final_enabled);
    }
    return db_rpc_send_bool(id, status, final_enabled);
}

bk_err_t doorbell_rpc_sensor_get_smart_light(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    return db_rpc_get_bool(params, id, ops ? ops->get_smart_light : NULL);
}

bk_err_t doorbell_rpc_sensor_set_smart_light(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    return db_rpc_set_bool(params, id, ops ? ops->set_smart_light : NULL);
}

bk_err_t doorbell_rpc_sensor_get_alarm_sound(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    return db_rpc_get_bool(params, id, ops ? ops->get_alarm_sound : NULL);
}

bk_err_t doorbell_rpc_sensor_set_alarm_sound(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    return db_rpc_set_bool(params, id, ops ? ops->set_alarm_sound : NULL);
}

/* ---- motion detection ---- */

bk_err_t doorbell_rpc_motion_get_detection(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    return db_rpc_get_bool(params, id, ops ? ops->get_motion_detection : NULL);
}

bk_err_t doorbell_rpc_motion_set_detection(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    return db_rpc_set_bool(params, id, ops ? ops->set_motion_detection : NULL);
}

/* ---- ptz ---- */

static int db_parse_ptz_dir(const char *s, uint8_t *out)
{
    if (os_strcmp(s, "up") == 0)    { *out = IPC_PTZ_DIR_UP;    return BK_OK; }
    if (os_strcmp(s, "down") == 0)  { *out = IPC_PTZ_DIR_DOWN;  return BK_OK; }
    if (os_strcmp(s, "left") == 0)  { *out = IPC_PTZ_DIR_LEFT;  return BK_OK; }
    if (os_strcmp(s, "right") == 0) { *out = IPC_PTZ_DIR_RIGHT; return BK_OK; }
    return BK_FAIL;
}

/* doorbell.ptz.move : params = { direction, speed(1..100), durationMs }. */
bk_err_t doorbell_rpc_ptz_move(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    cJSON *dir = params ? cJSON_GetObjectItem(params, "direction") : NULL;
    cJSON *speed = db_json_int(params, "speed");
    cJSON *duration = db_json_int(params, "durationMs");
    uint8_t direction;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;

    if (dir == NULL || !cJSON_IsString(dir) ||
        db_parse_ptz_dir(dir->valuestring, &direction) != BK_OK)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Invalid direction", NULL);
    }
    if (speed == NULL || speed->valueint < 1 || speed->valueint > 100)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Invalid speed", NULL);
    }
    if (duration == NULL || duration->valueint < 1 || duration->valueint > 0xFFFF)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Invalid durationMs", NULL);
    }

    if (ops != NULL && ops->ptz_move != NULL)
    {
        status = ops->ptz_move((ipc_ptz_direction_t)direction,
                               (uint8_t)speed->valueint,
                               (uint16_t)duration->valueint);
    }
    return doorbell_rpc_send_ctrl_status(id, status, NULL);
}

/* doorbell.ptz.stop */
bk_err_t doorbell_rpc_ptz_stop(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;

    (void)params;

    if (ops != NULL && ops->ptz_stop != NULL)
    {
        status = ops->ptz_stop();
    }
    return doorbell_rpc_send_ctrl_status(id, status, NULL);
}

/* doorbell.ptz.home */
bk_err_t doorbell_rpc_ptz_home(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;

    (void)params;

    if (ops != NULL && ops->ptz_home != NULL)
    {
        status = ops->ptz_home();
    }
    return doorbell_rpc_send_ctrl_status(id, status, NULL);
}

/* doorbell.ptz.getFollow / setFollow : master switch for auto-follow */
bk_err_t doorbell_rpc_ptz_get_follow(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    return db_rpc_get_bool(params, id, ops ? ops->get_follow : NULL);
}

bk_err_t doorbell_rpc_ptz_set_follow(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    return db_rpc_set_bool(params, id, ops ? ops->set_follow : NULL);
}

/* doorbell.storage.getInfo: the project implementation handles the query and the response. */
bk_err_t doorbell_rpc_storage_get_info(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();

    if (ops == NULL || ops->storage_get_info == NULL)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_NOT_SUPPORT,
                                       "storage info not supported", NULL);
    }
    ops->storage_get_info(params, id);
    return BK_OK;
}

/* doorbell.storage.format: the project implementation handles async execution, the response, and the result notification. */
bk_err_t doorbell_rpc_storage_format(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();

    if (ops == NULL || ops->storage_format == NULL)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_NOT_SUPPORT,
                                       "storage format not supported", NULL);
    }
    ops->storage_format(params, id);
    return BK_OK;
}

/* ---- PTZ preset points ---- */

static bool db_rpc_parse_preset_index(cJSON *params, uint8_t *index)
{
    cJSON *item = params ? cJSON_GetObjectItem(params, "index") : NULL;

    if (item == NULL || !cJSON_IsNumber(item) ||
        item->valueint < 0 || item->valueint >= IPC_PTZ_PRESET_MAX)
    {
        return false;
    }
    *index = (uint8_t)item->valueint;
    return true;
}

/* doorbell.ptz.getPresets : result = { maxCount, presets: [{index,pan,tilt}] }.
 * Empty slots are omitted from the array. */
bk_err_t doorbell_rpc_ptz_get_presets(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    ipc_ptz_preset_t presets[IPC_PTZ_PRESET_MAX];
    uint8_t count = IPC_PTZ_PRESET_MAX;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    cJSON *result;
    cJSON *list;
    uint8_t i;

    (void)params;

    os_memset(presets, 0, sizeof(presets));
    if (ops != NULL && ops->ptz_get_presets != NULL)
    {
        status = ops->ptz_get_presets(presets, &count);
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
    list = cJSON_CreateArray();
    if (list == NULL)
    {
        cJSON_Delete(result);
        return doorbell_rpc_send_error(id, DB_RPC_ERR_INTERNAL, "no mem", NULL);
    }

    cJSON_AddNumberToObject(result, "maxCount", IPC_PTZ_PRESET_MAX);
    for (i = 0; i < count && i < IPC_PTZ_PRESET_MAX; i++)
    {
        cJSON *item;

        if (presets[i].used == 0)
        {
            continue;
        }
        item = cJSON_CreateObject();
        if (item == NULL)
        {
            break;
        }
        cJSON_AddNumberToObject(item, "index", i);
        cJSON_AddNumberToObject(item, "pan", presets[i].pan);
        cJSON_AddNumberToObject(item, "tilt", presets[i].tilt);
        cJSON_AddItemToArray(list, item);
    }
    cJSON_AddItemToObject(result, "presets", list);
    return doorbell_rpc_send_result(id, result);
}

/* doorbell.ptz.setPreset : params = { index },
 * result = { index, pan, tilt } (the position that was just stored). */
bk_err_t doorbell_rpc_ptz_set_preset(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    ipc_ptz_preset_t saved;
    uint8_t index;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    cJSON *result;

    if (!db_rpc_parse_preset_index(params, &index))
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS,
                                       "index must be 0..maxCount-1", NULL);
    }

    os_memset(&saved, 0, sizeof(saved));
    if (ops != NULL && ops->ptz_set_preset != NULL)
    {
        status = ops->ptz_set_preset(index, &saved);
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
    cJSON_AddNumberToObject(result, "index", index);
    cJSON_AddNumberToObject(result, "pan", saved.pan);
    cJSON_AddNumberToObject(result, "tilt", saved.tilt);
    return doorbell_rpc_send_result(id, result);
}

/* doorbell.ptz.deletePreset : params = { index }, result = { index }. */
bk_err_t doorbell_rpc_ptz_delete_preset(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    uint8_t index;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    cJSON *result;

    if (!db_rpc_parse_preset_index(params, &index))
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS,
                                       "index must be 0..maxCount-1", NULL);
    }

    if (ops != NULL && ops->ptz_delete_preset != NULL)
    {
        status = ops->ptz_delete_preset(index);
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
    cJSON_AddNumberToObject(result, "index", index);
    return doorbell_rpc_send_result(id, result);
}

/* doorbell.ptz.gotoPreset : params = { index }, result = { accepted: true }.
 * Asynchronous: the APP does not poll for completion. */
bk_err_t doorbell_rpc_ptz_goto_preset(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    uint8_t index;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    cJSON *result;

    if (!db_rpc_parse_preset_index(params, &index))
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS,
                                       "index must be 0..maxCount-1", NULL);
    }

    if (ops != NULL && ops->ptz_goto_preset != NULL)
    {
        status = ops->ptz_goto_preset(index);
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
    cJSON_AddBoolToObject(result, "accepted", true);
    return doorbell_rpc_send_result(id, result);
}

/* ---- PTZ cruise ---- */

static const char *db_rpc_cruise_mode_name(uint8_t mode)
{
    return (mode == 1) ? "preset" : "panorama";
}

static bool db_rpc_parse_hhmm(const char *text, uint16_t *minute)
{
    int hour;
    int minute_of_hour;

    if (text == NULL || os_strlen(text) != 5u || text[2] != ':')
    {
        return false;
    }
    if (text[0] < '0' || text[0] > '9' || text[1] < '0' || text[1] > '9' ||
        text[3] < '0' || text[3] > '9' || text[4] < '0' || text[4] > '9')
    {
        return false;
    }
    hour = (text[0] - '0') * 10 + (text[1] - '0');
    minute_of_hour = (text[3] - '0') * 10 + (text[4] - '0');
    if (hour > 23 || minute_of_hour > 59)
    {
        return false;
    }
    *minute = (uint16_t)(hour * 60 + minute_of_hour);
    return true;
}

static bk_err_t db_rpc_send_cruise(cJSON *id, bool enabled, uint8_t mode,
                                   const uint16_t windows[IPC_PTZ_CRUISE_WINDOW_MAX][2])
{
    cJSON *result;
    cJSON *list;
    uint8_t i;

    result = cJSON_CreateObject();
    if (result == NULL)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_INTERNAL, "no mem", NULL);
    }
    list = cJSON_CreateArray();
    if (list == NULL)
    {
        cJSON_Delete(result);
        return doorbell_rpc_send_error(id, DB_RPC_ERR_INTERNAL, "no mem", NULL);
    }

    cJSON_AddBoolToObject(result, "enabled", enabled);
    cJSON_AddStringToObject(result, "mode", db_rpc_cruise_mode_name(mode));
    for (i = 0; i < IPC_PTZ_CRUISE_WINDOW_MAX; i++)
    {
        cJSON *item;
        char start[6];
        char end[6];

        if (windows[i][0] == windows[i][1])
        {
            continue;
        }
        item = cJSON_CreateObject();
        if (item == NULL)
        {
            break;
        }
        os_snprintf(start, sizeof(start), "%02u:%02u",
                    (unsigned int)(windows[i][0] / 60u),
                    (unsigned int)(windows[i][0] % 60u));
        os_snprintf(end, sizeof(end), "%02u:%02u",
                    (unsigned int)(windows[i][1] / 60u),
                    (unsigned int)(windows[i][1] % 60u));
        cJSON_AddStringToObject(item, "start", start);
        cJSON_AddStringToObject(item, "end", end);
        cJSON_AddItemToArray(list, item);
    }
    cJSON_AddItemToObject(result, "windows", list);
    return doorbell_rpc_send_result(id, result);
}

/* doorbell.ptz.getCruise : result = { enabled, mode, windows }. */
bk_err_t doorbell_rpc_ptz_get_cruise(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    uint16_t windows[IPC_PTZ_CRUISE_WINDOW_MAX][2];
    bool enabled = false;
    uint8_t mode = 0;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;

    (void)params;

    os_memset(windows, 0, sizeof(windows));
    if (ops != NULL && ops->ptz_get_cruise != NULL)
    {
        status = ops->ptz_get_cruise(&enabled, &mode, windows);
    }
    if (status != IPC_DEVICE_CTRL_OK && status != IPC_DEVICE_CTRL_ALREADY)
    {
        return doorbell_rpc_send_ctrl_status(id, status, NULL);
    }
    return db_rpc_send_cruise(id, enabled, mode, windows);
}

/* doorbell.ptz.setCruise : params = { enabled, mode, windows },
 * result is the same shape as getCruise. An empty window list means all day. */
bk_err_t doorbell_rpc_ptz_set_cruise(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    cJSON *enabled = params ? cJSON_GetObjectItem(params, "enabled") : NULL;
    cJSON *mode = params ? cJSON_GetObjectItem(params, "mode") : NULL;
    cJSON *windows = params ? cJSON_GetObjectItem(params, "windows") : NULL;
    cJSON *item;
    uint16_t win[IPC_PTZ_CRUISE_WINDOW_MAX][2];
    uint8_t mode_value = 0;
    uint8_t count = 0;
    bool want;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;

    if (enabled == NULL || !cJSON_IsBool(enabled))
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS,
                                       "Invalid enabled", NULL);
    }
    want = cJSON_IsTrue(enabled);

    if (mode != NULL)
    {
        if (!cJSON_IsString(mode))
        {
            return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS,
                                           "Invalid mode", NULL);
        }
        if (os_strcmp(mode->valuestring, "panorama") == 0)
        {
            mode_value = 0;
        }
        else if (os_strcmp(mode->valuestring, "preset") == 0)
        {
            mode_value = 1;
        }
        else
        {
            return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS,
                                           "mode must be \"panorama\" or \"preset\"",
                                           NULL);
        }
    }

    os_memset(win, 0, sizeof(win));
    if (windows != NULL)
    {
        if (!cJSON_IsArray(windows))
        {
            return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS,
                                           "windows must be an array", NULL);
        }
        cJSON_ArrayForEach(item, windows)
        {
            cJSON *start = cJSON_GetObjectItem(item, "start");
            cJSON *end = cJSON_GetObjectItem(item, "end");

            if (count >= IPC_PTZ_CRUISE_WINDOW_MAX)
            {
                return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS,
                                               "too many windows", NULL);
            }
            if (start == NULL || !cJSON_IsString(start) ||
                end == NULL || !cJSON_IsString(end) ||
                !db_rpc_parse_hhmm(start->valuestring, &win[count][0]) ||
                !db_rpc_parse_hhmm(end->valuestring, &win[count][1]))
            {
                return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS,
                                               "window must be {\"start\":\"HH:MM\",\"end\":\"HH:MM\"}",
                                               NULL);
            }
            count++;
        }
    }

    if (ops != NULL && ops->ptz_set_cruise != NULL)
    {
        status = ops->ptz_set_cruise(want, mode_value, win);
    }
    if (status != IPC_DEVICE_CTRL_OK && status != IPC_DEVICE_CTRL_ALREADY)
    {
        return doorbell_rpc_send_ctrl_status(id, status, NULL);
    }
    /* Echo what is actually stored: a disable request may omit mode and
     * windows, in which case the device keeps the previous values. */
    if (ops != NULL && ops->ptz_get_cruise != NULL)
    {
        (void)ops->ptz_get_cruise(&want, &mode_value, win);
    }
    return db_rpc_send_cruise(id, want, mode_value, win);
}

/* doorbell.ptz.calibrate : fire-and-forget, result = { status: "accepted" }.
 * The device tracks the running state locally; conflicting commands answer BUSY. */
bk_err_t doorbell_rpc_ptz_calibrate(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;

    (void)params;

    if (ops != NULL && ops->ptz_calibrate != NULL)
    {
        status = ops->ptz_calibrate();
    }
    if (status != IPC_DEVICE_CTRL_OK && status != IPC_DEVICE_CTRL_ALREADY)
    {
        return doorbell_rpc_send_ctrl_status(id, status, NULL);
    }
    return doorbell_rpc_send_status(id, "accepted");
}
