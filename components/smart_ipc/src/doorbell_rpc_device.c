#include <common/bk_include.h>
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

/* doorbell.storage.getInfo：由项目实现负责查询和应答。 */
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

/* doorbell.storage.format：由项目实现负责异步执行、应答和结果通知。 */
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
