#include <common/bk_include.h>
#include <os/str.h>
#include <os/os.h>
#include <os/mem.h>

#include "cJSON.h"

#include "doorbell_comm.h"
#include "doorbell_cmd.h"
#include "doorbell_rpc_internal.h"

#define TAG "db-rpc-core"
#define LOGD(...) BK_LOGD(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

/* Max utc_start values accepted by one doorbell.storage.deleteClips request. */
#define DB_RPC_STORAGE_CLIPS_MAX   300U

/* true while image privacy mode forbids live/recorded video. */
bool doorbell_rpc_privacy_enabled(void)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();

    return (ops != NULL && ops->privacy_enabled != NULL) ? ops->privacy_enabled() : false;
}

/* doorbell.service.setType : select the data-stream transport service. */
bk_err_t doorbell_rpc_service_set_type(cJSON *params, cJSON *id)
{
    cJSON *service_type = params ? cJSON_GetObjectItem(params, "serviceType") : NULL;
    doorbell_msg_t msg = {0};

    if (service_type == NULL || !cJSON_IsString(service_type))
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Invalid serviceType", NULL);
    }

    if (os_strcmp(service_type->valuestring, "udp") == 0)
    {
        msg.event = DBEVT_LAN_UDP_SERVICE_START_REQUEST;
    }
    else if (os_strcmp(service_type->valuestring, "tcp") == 0)
    {
        msg.event = DBEVT_LAN_TCP_SERVICE_START_REQUEST;
    }
    else
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS,
                                       "serviceType must be \"udp\" or \"tcp\"", NULL);
    }

    LOGD("service.setType: %s\n", service_type->valuestring);
    doorbell_send_msg(&msg);
    return doorbell_rpc_send_result_null(id);
}

/* doorbell.misc.ping : liveness probe. */
bk_err_t doorbell_rpc_misc_ping(cJSON *params, cJSON *id)
{
    (void)params;
    return doorbell_rpc_send_result_null(id);
}

static const char *db_rpc_record_mode_name(ipc_record_mode_t mode)
{
    return (mode == IPC_RECORD_MODE_CONTINUOUS) ? "continuous" : "event";
}

/* doorbell.record.getMode : result = { "mode": "event" | "continuous" }. */
bk_err_t doorbell_rpc_record_get_mode(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    ipc_record_mode_t mode = IPC_RECORD_MODE_EVENT;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    cJSON *result;

    (void)params;

    if (ops != NULL && ops->get_record_mode != NULL)
    {
        status = ops->get_record_mode(&mode);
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
    cJSON_AddStringToObject(result, "mode", db_rpc_record_mode_name(mode));
    return doorbell_rpc_send_result(id, result);
}

/* doorbell.record.setMode : params = { "mode": "event" | "continuous" }. */
bk_err_t doorbell_rpc_record_set_mode(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    cJSON *mode = params ? cJSON_GetObjectItem(params, "mode") : NULL;
    ipc_record_mode_t want;
    ipc_record_mode_t final_mode = IPC_RECORD_MODE_EVENT;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    cJSON *result;

    if (mode == NULL || !cJSON_IsString(mode))
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Invalid mode", NULL);
    }
    if (os_strcmp(mode->valuestring, "continuous") == 0)
    {
        want = IPC_RECORD_MODE_CONTINUOUS;
    }
    else if (os_strcmp(mode->valuestring, "event") == 0)
    {
        want = IPC_RECORD_MODE_EVENT;
    }
    else
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS,
                                       "mode must be \"event\" or \"continuous\"", NULL);
    }

    if (ops != NULL && ops->set_record_mode != NULL)
    {
        status = ops->set_record_mode(want, &final_mode);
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
    cJSON_AddStringToObject(result, "mode", db_rpc_record_mode_name(final_mode));
    return doorbell_rpc_send_result(id, result);
}

/* doorbell.record.getEnable : result = { "enabled": bool }. */
bk_err_t doorbell_rpc_record_get_enable(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    bool enabled = true;
    cJSON *result;

    (void)params;

    if (ops != NULL && ops->get_record_enable != NULL)
    {
        status = ops->get_record_enable(&enabled);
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
    cJSON_AddBoolToObject(result, "enabled", enabled);
    return doorbell_rpc_send_result(id, result);
}

/* doorbell.record.setEnable : params = { "enabled": bool }. */
bk_err_t doorbell_rpc_record_set_enable(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    cJSON *item = params ? cJSON_GetObjectItem(params, "enabled") : NULL;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    bool want;
    bool final_enabled = true;
    cJSON *result;

    if (item == NULL || !cJSON_IsBool(item))
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Invalid enabled", NULL);
    }
    want = cJSON_IsTrue(item) ? true : false;

    if (ops != NULL && ops->set_record_enable != NULL)
    {
        status = ops->set_record_enable(want, &final_enabled);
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
    return doorbell_rpc_send_result(id, result);
}

/* doorbell.storage.deleteClips :
 * params = { "utcStarts": [utc_start, ...] },
 * result = { "accepted": true, "count": N }.
 * 只删除已 finalize 的片段，不停止录像；实际删除在 pt_state 任务中串行执行，
 * APP 随后重新查询 playback.queryRange 确认结果。 */
bk_err_t doorbell_rpc_storage_delete_clips(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    cJSON *jlist = params ? cJSON_GetObjectItem(params, "utcStarts") : NULL;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_UNSUPPORTED;
    cJSON *result;
    uint32_t *utc;
    uint32_t count = 0U;
    uint32_t accepted = 0U;
    int n;
    int i;

    if (doorbell_rpc_privacy_enabled())
    {
        return doorbell_rpc_send_ctrl_status(id, IPC_DEVICE_CTRL_PRIVACY, NULL);
    }

    if (jlist == NULL || !cJSON_IsArray(jlist))
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS,
                                       "utcStarts must be an array", NULL);
    }
    n = cJSON_GetArraySize(jlist);
    if (n < 1 || n > (int)DB_RPC_STORAGE_CLIPS_MAX)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS,
                                       "utcStarts size must be 1..300", NULL);
    }

    utc = (uint32_t *)psram_malloc((size_t)n * sizeof(uint32_t));
    if (utc == NULL)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_INTERNAL, "no mem", NULL);
    }
    for (i = 0; i < n; i++)
    {
        cJSON *item = cJSON_GetArrayItem(jlist, i);

        if (item == NULL || !cJSON_IsNumber(item) ||
            item->valuedouble < 1.0 || item->valuedouble > 4294967295.0)
        {
            psram_free(utc);
            return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS,
                                           "utcStarts must be positive", NULL);
        }
        utc[count++] = (uint32_t)item->valuedouble;
    }

    if (ops != NULL && ops->delete_record_clips != NULL)
    {
        status = ops->delete_record_clips(utc, count, &accepted);
    }
    psram_free(utc);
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
    cJSON_AddNumberToObject(result, "count", (double)accepted);
    return doorbell_rpc_send_result(id, result);
}
