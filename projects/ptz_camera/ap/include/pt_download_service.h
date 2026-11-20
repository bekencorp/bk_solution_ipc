#ifndef __PT_DOWNLOAD_SERVICE_H__
#define __PT_DOWNLOAD_SERVICE_H__

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* True while a download session is active (accepted, not yet cleaned up). */
bool pt_download_service_is_active(void);

/* Idempotent, non-blocking: set stop and abort new VIDEO sends.
 * File/buffer cleanup is done by the download task. */
void pt_download_service_stop(void);

/* JSON-RPC handlers; params/id are borrowed cJSON handles. */
void pt_download_service_cmd_start(void *params, void *id);
void pt_download_service_cmd_stop(void *params, void *id);

#ifdef __cplusplus
}
#endif

#endif /* __PT_DOWNLOAD_SERVICE_H__ */
