#include <common/bk_include.h>
#include <os/mem.h>

#include "cJSON.h"

#include "doorbell_rpc_internal.h"

/* Max utc_start values accepted by one ipc.storage.deleteClips request. */
#define DB_RPC_STORAGE_CLIPS_MAX   300U

/* true while image privacy mode forbids live/recorded video. */
bool doorbell_rpc_privacy_enabled(void)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();

    return (ops != NULL && ops->privacy_enabled != NULL) ? ops->privacy_enabled() : false;
}

/* ipc.storage.deleteClips :
 * params = { "utcStarts": [utc_start, ...] },
 * result = { "accepted": true, "count": N }.
 * Only finalized clips are deleted; recording is not stopped. Actual deletes run serially in the
 * pt_state task; the APP then re-queries playback.queryRange to confirm the result. */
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

/* ipc.storage.startDownload : params/result are handled by the device, which
 * owns utc->file lookup, mutual exclusion and the offset session. */
bk_err_t doorbell_rpc_storage_download_start(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();

    if (ops == NULL || ops->download_start == NULL)
    {
        return doorbell_rpc_send_ctrl_status(id, IPC_DEVICE_CTRL_UNSUPPORTED, NULL);
    }
    ops->download_start(params, id);
    return BK_OK;
}

/* ipc.storage.stopDownload : idempotent, replies {"stopped": true}. */
bk_err_t doorbell_rpc_storage_download_stop(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();

    if (ops == NULL || ops->download_stop == NULL)
    {
        return doorbell_rpc_send_ctrl_status(id, IPC_DEVICE_CTRL_UNSUPPORTED, NULL);
    }
    ops->download_stop(params, id);
    return BK_OK;
}
