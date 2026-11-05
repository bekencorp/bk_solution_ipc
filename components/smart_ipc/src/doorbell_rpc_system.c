#include <common/bk_include.h>

#include "cJSON.h"
#include "doorbell_rpc_internal.h"

bk_err_t doorbell_rpc_device_reboot(cJSON *params, cJSON *id)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();

    if (ops == NULL || ops->device_reboot == NULL)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_NOT_SUPPORT,
                                       "device reboot not supported", NULL);
    }
    ops->device_reboot(params, id);
    return BK_OK;
}
