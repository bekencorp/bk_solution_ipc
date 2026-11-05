#include <common/bk_include.h>
#include <os/str.h>
#include <os/os.h>

#include "cJSON.h"

#include "doorbell_comm.h"
#include "doorbell_cmd.h"
#include "doorbell_rpc_internal.h"

#define TAG "db-rpc-core"
#define LOGD(...) BK_LOGD(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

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

/* doorbell.session.setKeepAlive : params.intervalMs; 0 stops the keepalive. */
bk_err_t doorbell_rpc_session_set_keepalive(cJSON *params, cJSON *id)
{
    cJSON *interval = params ? cJSON_GetObjectItem(params, "intervalMs") : NULL;
    int ret = BK_OK;

    if (interval == NULL || !cJSON_IsNumber(interval) || interval->valueint < 0)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Invalid intervalMs", NULL);
    }

    if (interval->valueint > 0)
    {
        /* init is a no-op when the server context already exists. */
        doorbell_cmd_server_init();
        ret = doorbell_keep_alive_start_timer((uint32_t)interval->valueint);
        LOGD("session.setKeepAlive: %d ms\n", interval->valueint);
    }
    else
    {
        doorbell_keep_alive_stop_timer();
        doorbell_cmd_server_deinit();
        LOGD("session.setKeepAlive: stop\n");
    }

    if (ret != BK_OK)
    {
        LOGE("setKeepAlive failed: %d\n", ret);
        return doorbell_rpc_send_error(id, DB_RPC_ERR_INTERNAL, "keepalive failed", NULL);
    }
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
