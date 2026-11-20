#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <common/bk_err.h>

#include "device_cloud_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*device_cloud_command_cb_t)(const void *payload, size_t len);
typedef void (*device_cloud_link_cb_t)(bool connected);

bk_err_t device_cloud_init(void);
bk_err_t device_cloud_deinit(void);

/* ipc.* commands are handled by command core; falls back to the legacy runtime handler
 * when not registered. */
bk_err_t device_cloud_register_command_cb(device_cloud_command_cb_t cb);
/* MQTT online/offline notification; the callback runs on the MQTT thread. */
bk_err_t device_cloud_register_link_cb(device_cloud_link_cb_t cb);
/* Publish to ipc/{product_id}/{device_uid}/{suffix}, where suffix is "result" or "state". */
bk_err_t device_cloud_publish_message(const char *suffix, const void *payload,
                                      size_t payload_len);
bk_err_t device_cloud_prepare_lan_preview(const char *session_id,
                                          const char *transport);
bk_err_t device_cloud_wait_publish_drained(uint32_t timeout_ms);

bk_err_t device_cloud_register_event_cb(device_cloud_event_cb_t cb,
                                        void *user_data);

bk_err_t device_cloud_set_provision_config(
    const device_cloud_provision_config_t *config);

bk_err_t device_cloud_wifi_set_config(
    const device_cloud_wifi_config_t *config);
bk_err_t device_cloud_wifi_connect(void);
bk_err_t device_cloud_wifi_disconnect(void);

/* Persist the network that the Wi-Fi backup module switched to. It becomes the
 * saved SSID/password used by the next boot and reconnect. */
bk_err_t device_cloud_wifi_apply_switched_network(const char *ssid,
                                                  const char *pwd);

bk_err_t device_cloud_start_provisioning_flow(
    const device_cloud_provision_config_t *config);
bool device_cloud_is_registered(void);
bool device_cloud_is_online(void);
bk_err_t device_cloud_start_from_saved_profile(void);
bk_err_t device_cloud_clear_saved_profile(void);
/* RAM-only clear used by the factory-reset worker: the caller erases the whole
 * AP ENV partition right before reboot, so no per-key ENV writes are needed. */
void device_cloud_prepare_factory_reset(void);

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

bk_err_t device_cloud_publish_sound_event(bool start);

#ifdef __cplusplus
}
#endif
