#ifndef __DOORBELL_JSONRPC_H__
#define __DOORBELL_JSONRPC_H__

#include <stdint.h>
#include <common/bk_err.h>

#include "cJSON.h"
#include "ipc_device_control.h"

#ifdef __cplusplus
extern "C" {
#endif

/* JSON-RPC 2.0 standard error codes */
#define DB_RPC_ERR_PARSE        (-32700) /* JSON parse error            */
#define DB_RPC_ERR_INVALID_REQ  (-32600) /* invalid request             */
#define DB_RPC_ERR_METHOD       (-32601) /* method not found            */
#define DB_RPC_ERR_PARAMS       (-32602) /* invalid params              */
#define DB_RPC_ERR_INTERNAL     (-32603) /* internal error              */
/* doorbell private codes: capability / runtime state beyond support.   */
#define DB_RPC_ERR_NOT_SUPPORT  (-32003)
#define DB_RPC_ERR_BUSY         (-32004)
#define DB_RPC_ERR_NOT_READY    (-32005)
#define DB_RPC_ERR_PRIVACY      (-32006)

/**
 * @brief One-time init of the JSON-RPC transmit path (creates the TX mutex).
 *
 * The control channel TX buffer is shared and not re-entrant, so responses
 * (CTRL RX thread) and device notifications / playback events (worker
 * threads) must be serialized. Call once at control-channel bring-up.
 *
 * @return BK_OK on success.
 */
bk_err_t doorbell_jsonrpc_init(void);

/**
 * @brief Parse and dispatch one complete JSON-RPC 2.0 control message.
 *
 * The control channel is framed by the common ntwk_json layer
 * (CONFIG_NTWK_CTRL_CHAN_JSON), so @p json is already reassembled into a
 * complete, NUL-terminated JSON text before this function is called.
 *
 * @param json    Complete JSON-RPC 2.0 text (NUL-terminated).
 * @param length  Byte length of the text (excluding the trailing NUL).
 */
void doorbell_jsonrpc_handle_cmd(const char *json, uint32_t length);

/**
 * @brief Send a device-originated JSON-RPC notification (no id).
 *
 * @param method  Notification method name, e.g. "doorbell.notify.heartbeat".
 * @param params  Optional params object; ownership is transferred (deleted by
 *                the callee). May be NULL for no params.
 * @return BK_OK on success.
 */
bk_err_t doorbell_jsonrpc_send_notify(const char *method, void *params);

/* ---- response helpers (shared by the built-in and external handlers) ----
 * All helpers serialize and send one response over the control channel.
 * @p id is borrowed from the parsed request and is NOT deleted here. */

/* Send a success response. @p result ownership is transferred (deleted by the
 * helper); pass NULL to return "result": null. */
bk_err_t doorbell_rpc_send_result(cJSON *id, cJSON *result);

/* Convenience: "result": null. */
bk_err_t doorbell_rpc_send_result_null(cJSON *id);

/* Convenience: "result": { "status": <status> }. */
bk_err_t doorbell_rpc_send_status(cJSON *id, const char *status);

/* Send an error response. @p data ownership is transferred (deleted by the
 * helper); pass NULL for no data field. @p id may be NULL (-> null id). */
bk_err_t doorbell_rpc_send_error(cJSON *id, int code, const char *message, cJSON *data);

/* Map an ipc_device_ctrl_status_t to a JSON-RPC success/error response.
 * @p ok_result is the success "result" (ownership transferred; NULL -> null);
 * it is deleted when the status maps to an error. */
bk_err_t doorbell_rpc_send_ctrl_status(cJSON *id,
                                       ipc_device_ctrl_status_t status,
                                       cJSON *ok_result);

#ifdef __cplusplus
}
#endif

#endif /* __DOORBELL_JSONRPC_H__ */
