#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <common/bk_err.h>

#include "device_cloud_types.h"

#ifdef __cplusplus
extern "C" {
#endif

bk_err_t device_cloud_init(void);
bk_err_t device_cloud_deinit(void);

bk_err_t device_cloud_register_event_cb(device_cloud_event_cb_t cb,
                                        void *user_data);

/* Register the capability fragment callback: the fragment is appended to the
 * lanPreviewReady reply when state=ready. May be called before
 * device_cloud_init(); it only stores the pointer. */
bk_err_t device_cloud_register_capabilities_cb(
    device_cloud_capabilities_cb_t cb);

bk_err_t device_cloud_set_provision_config(
    const device_cloud_provision_config_t *config);

bk_err_t device_cloud_wifi_set_config(
    const device_cloud_wifi_config_t *config);
bk_err_t device_cloud_wifi_connect(void);
bk_err_t device_cloud_wifi_disconnect(void);

bk_err_t device_cloud_start_provisioning_flow(
    const device_cloud_provision_config_t *config);
bool device_cloud_is_registered(void);
bool device_cloud_is_online(void);
bk_err_t device_cloud_start_from_saved_profile(void);
bk_err_t device_cloud_clear_saved_profile(void);

/* Video pipeline configuration (delivered once at registration, permanent):
 * 0 = stock, 1 = 3DNR */
bk_err_t device_cloud_save_video_3dnr(int enabled);
bk_err_t device_cloud_get_video_3dnr(int *enabled);

bk_err_t device_cloud_handle_binding_result(void);
bk_err_t device_cloud_connect_online(void);
bk_err_t device_cloud_disconnect(void);

bk_err_t device_cloud_request_upload_url(const char *ext,
                                         device_cloud_upload_url_cb_t cb,
                                         void *user_data);
bk_err_t device_cloud_upload_image(const void *image_data,
                                   uint32_t image_len,
                                   const char *ext,
                                   device_cloud_upload_done_cb_t cb,
                                   void *user_data);

#ifdef __cplusplus
}
#endif
