#include <common/bk_include.h>
#include <os/mem.h>
#include <os/str.h>
#include <os/os.h>

#include "cJSON.h"

#include "doorbell_rpc_internal.h"

static cJSON *db_json_int(cJSON *obj, const char *key)
{
    cJSON *it = obj ? cJSON_GetObjectItem(obj, key) : NULL;
    return (it != NULL && cJSON_IsNumber(it)) ? it : NULL;
}

static const ipc_device_control_ops_t *db_rpc_ops(void)
{
    return ipc_device_control_get_ops();
}

static int db_parse_ptz_dir(const char *s, uint8_t *out)
{
    if (os_strcmp(s, "up") == 0)    { *out = IPC_PTZ_DIR_UP;    return BK_OK; }
    if (os_strcmp(s, "down") == 0)  { *out = IPC_PTZ_DIR_DOWN;  return BK_OK; }
    if (os_strcmp(s, "left") == 0)  { *out = IPC_PTZ_DIR_LEFT;  return BK_OK; }
    if (os_strcmp(s, "right") == 0) { *out = IPC_PTZ_DIR_RIGHT; return BK_OK; }
    return BK_FAIL;
}

/* PTZ resource conflict: numeric code stays -32004, string code refines it to PTZ_BUSY. */
static bk_err_t db_rpc_send_ptz_busy(cJSON *id)
{
    cJSON *data = cJSON_CreateObject();

    if (data != NULL)
    {
        cJSON_AddStringToObject(data, "code", "PTZ_BUSY");
    }
    return doorbell_rpc_send_error(id, DB_RPC_ERR_BUSY, "ptz busy", data);
}

/* ipc.ptz.move : params = { direction, speed(1..100), durationMs }. */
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
    /* Keep in sync with ptz.move.durationMinMs/durationMaxMs in the capability table. */
    if (duration == NULL || duration->valueint < 100 || duration->valueint > 5000)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Invalid durationMs", NULL);
    }

    if (ops != NULL && ops->ptz_move != NULL)
    {
        status = ops->ptz_move((ipc_ptz_direction_t)direction,
                               (uint8_t)speed->valueint,
                               (uint16_t)duration->valueint);
    }
    if (status == IPC_DEVICE_CTRL_BUSY)
    {
        return db_rpc_send_ptz_busy(id);
    }
    return doorbell_rpc_send_ctrl_status(id, status, NULL);
}

/* ipc.ptz.stop */
bk_err_t doorbell_rpc_ptz_stop(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;

    (void)params;

    if (ops != NULL && ops->ptz_stop != NULL)
    {
        status = ops->ptz_stop();
    }
    if (status == IPC_DEVICE_CTRL_BUSY)
    {
        return db_rpc_send_ptz_busy(id);
    }
    return doorbell_rpc_send_ctrl_status(id, status, NULL);
}

/* ipc.ptz.home */
bk_err_t doorbell_rpc_ptz_home(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = db_rpc_ops();
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;

    (void)params;

    if (ops != NULL && ops->ptz_home != NULL)
    {
        status = ops->ptz_home();
    }
    if (status == IPC_DEVICE_CTRL_BUSY)
    {
        return db_rpc_send_ptz_busy(id);
    }
    return doorbell_rpc_send_ctrl_status(id, status, NULL);
}
