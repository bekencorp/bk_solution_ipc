#include <common/bk_include.h>

#include "cJSON.h"

#include "ipc_device_control.h"
#include "doorbell_rpc_internal.h"

#define TAG "db-rpc-pb"

/* Playback owns its own reply/notification path (see pt_playback_service.c):
 * each command is forwarded to the matching registered ops hook, and the
 * implementation sends the JSON-RPC response (and later the playback
 * notifications) itself. */
static bk_err_t db_rpc_playback_invoke(void (*fn)(void *params, void *id),
                                       cJSON *params, cJSON *id,
                                       bool allow_in_privacy)
{
    /* Playback is part of the camera path: privacy rejects it except for the
     * cleanup/status commands, which must always stay reachable. */
    if (!allow_in_privacy && doorbell_rpc_privacy_enabled())
    {
        return doorbell_rpc_send_ctrl_status(id, IPC_DEVICE_CTRL_PRIVACY, NULL);
    }

    if (fn == NULL)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_NOT_SUPPORT,
                                       "playback not supported", NULL);
    }

    fn(params, id);
    return BK_OK;
}

bk_err_t doorbell_rpc_playback_query_days(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    return db_rpc_playback_invoke(ops ? ops->playback_query_days : NULL,
                                  params, id, false);
}

bk_err_t doorbell_rpc_playback_query_range(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    return db_rpc_playback_invoke(ops ? ops->playback_query_range : NULL,
                                  params, id, false);
}

bk_err_t doorbell_rpc_playback_start(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    return db_rpc_playback_invoke(ops ? ops->playback_start : NULL,
                                  params, id, false);
}

bk_err_t doorbell_rpc_playback_seek(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    return db_rpc_playback_invoke(ops ? ops->playback_seek : NULL,
                                  params, id, false);
}

bk_err_t doorbell_rpc_playback_set_speed(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    return db_rpc_playback_invoke(ops ? ops->playback_set_speed : NULL,
                                  params, id, false);
}

bk_err_t doorbell_rpc_playback_set_audio(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    return db_rpc_playback_invoke(ops ? ops->playback_set_audio : NULL,
                                  params, id, false);
}

bk_err_t doorbell_rpc_playback_pause(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    return db_rpc_playback_invoke(ops ? ops->playback_pause : NULL,
                                  params, id, false);
}

bk_err_t doorbell_rpc_playback_resume(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    return db_rpc_playback_invoke(ops ? ops->playback_resume : NULL,
                                  params, id, false);
}

bk_err_t doorbell_rpc_playback_stop(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    return db_rpc_playback_invoke(ops ? ops->playback_stop : NULL,
                                  params, id, true);
}

bk_err_t doorbell_rpc_playback_get_status(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    return db_rpc_playback_invoke(ops ? ops->playback_get_status : NULL,
                                  params, id, true);
}
