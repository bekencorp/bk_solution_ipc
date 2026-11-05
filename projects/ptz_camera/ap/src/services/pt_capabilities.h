#pragma once

#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Register the local capability table and hook the capability fragment callback
 * into device_cloud. Failure is only logged and never blocks startup. */
bk_err_t pt_capabilities_register(void);

#ifdef __cplusplus
}
#endif
