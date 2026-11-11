#include "device_cloud_internal.h"

#include <components/event.h>
#include <components/log.h>
#include <components/netif.h>
#include <modules/wifi.h>
#include <modules/wifi_types.h>
#include <os/mem.h>
#include <os/os.h>
#include <os/str.h>

#define TAG "dev_cloud_wifi"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define DEVICE_CLOUD_FLOW_TASK_STACK 4096

typedef struct {
    device_cloud_wifi_ready_cb_t callback;
} device_cloud_wifi_ready_task_arg_t;

static void device_cloud_wifi_ready_task(void *arg)
{
    device_cloud_wifi_ready_task_arg_t *task_arg = (device_cloud_wifi_ready_task_arg_t *)arg;
    device_cloud_wifi_ready_cb_t callback = task_arg->callback;
    bk_err_t ret;

    os_free(task_arg);
    ret = callback();

    if (ret != BK_OK) {
        LOGE("WiFi ready callback failed: %d\r\n", ret);
        device_cloud_emit_event(DEVICE_CLOUD_EVENT_ERROR, ret);
    }

    rtos_delete_thread(NULL);
}

static void device_cloud_start_wifi_ready_callback(device_cloud_wifi_ready_cb_t callback)
{
    device_cloud_wifi_ready_task_arg_t *task_arg;
    beken_thread_t thread = NULL;
    bk_err_t ret;

    if (callback == NULL) {
        return;
    }

    task_arg = os_malloc(sizeof(*task_arg));
    if (task_arg == NULL) {
        device_cloud_emit_event(DEVICE_CLOUD_EVENT_ERROR, BK_ERR_NO_MEM);
        return;
    }
    task_arg->callback = callback;

    ret = rtos_create_thread(&thread,
                             BEKEN_DEFAULT_WORKER_PRIORITY,
                             "dc_flow",
                             (beken_thread_function_t)device_cloud_wifi_ready_task,
                             DEVICE_CLOUD_FLOW_TASK_STACK,
                             task_arg);
    if (ret != BK_OK) {
        os_free(task_arg);
        LOGE("create WiFi ready task failed: %d\r\n", ret);
        device_cloud_emit_event(DEVICE_CLOUD_EVENT_ERROR, ret);
    }
}

static void device_cloud_handle_network_ready(void)
{
    device_cloud_wifi_ready_cb_t callback = s_device_cloud.wifi.ready_cb;

    s_device_cloud.wifi.ready_cb = NULL;
    device_cloud_emit_event(DEVICE_CLOUD_EVENT_WIFI_READY, BK_OK);
    device_cloud_start_wifi_ready_callback(callback);
}

static int device_cloud_wifi_event_cb(void *arg,
                                      event_module_t event_module,
                                      int event_id,
                                      void *event_data)
{
    (void)arg;
    (void)event_module;

    if (event_id == EVENT_WIFI_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *event = event_data;
        int reason = event ? event->disconnect_reason : BK_FAIL;

        if (s_device_cloud.wifi.connecting) {
            LOGW("WiFi connect attempt failed, waiting for auto reconnect, reason=%d\r\n",
                 reason);
        } else if (s_device_cloud.wifi.connected) {
            s_device_cloud.wifi.connected = false;
            g_cloud_mqtt.mqtt_connected = false;
            LOGW("WiFi disconnected, reason=%d\r\n", reason);
            device_cloud_emit_event(DEVICE_CLOUD_EVENT_WIFI_LOST, reason);
        }
    }

    return BK_OK;
}

static int device_cloud_netif_event_cb(void *arg,
                                       event_module_t event_module,
                                       int event_id,
                                       void *event_data)
{
    (void)arg;
    (void)event_module;

    if (event_id == EVENT_NETIF_GOT_IP4) {
        netif_event_got_ip4_t *event = event_data;

        if (event && event->netif_if == NETIF_IF_STA) {
            bool notify_ready = s_device_cloud.wifi.connecting || !s_device_cloud.wifi.connected;

            s_device_cloud.wifi.connecting = false;
            s_device_cloud.wifi.connected = true;
            LOGI("WiFi connected and got IPv4, ssid=%s\r\n", s_device_cloud.wifi.wifi_ssid);
            if (notify_ready) {
                device_cloud_handle_network_ready();
            }
        }
    }

    return BK_OK;
}

bk_err_t device_cloud_register_wifi_events(void)
{
    bk_err_t ret;

    if (s_device_cloud.wifi_events_registered) {
        return BK_OK;
    }

    ret = bk_event_register_cb(EVENT_MOD_WIFI, EVENT_ID_ALL, device_cloud_wifi_event_cb, NULL);
    if (ret != BK_OK) {
        return ret;
    }

    ret = bk_event_register_cb(EVENT_MOD_NETIF, EVENT_ID_ALL, device_cloud_netif_event_cb, NULL);
    if (ret != BK_OK) {
        (void)bk_event_unregister_cb(EVENT_MOD_WIFI, EVENT_ID_ALL,
                                     device_cloud_wifi_event_cb);
        return ret;
    }

    s_device_cloud.wifi_events_registered = true;
    return BK_OK;
}

void device_cloud_unregister_wifi_events(void)
{
    if (!s_device_cloud.wifi_events_registered) {
        return;
    }

    (void)bk_event_unregister_cb(EVENT_MOD_WIFI, EVENT_ID_ALL,
                                 device_cloud_wifi_event_cb);
    (void)bk_event_unregister_cb(EVENT_MOD_NETIF, EVENT_ID_ALL,
                                 device_cloud_netif_event_cb);
    s_device_cloud.wifi_events_registered = false;
}

bk_err_t device_cloud_wifi_set_config(const device_cloud_wifi_config_t *config)
{
    if (!config || config->ssid[0] == '\0') {
        return BK_ERR_PARAM;
    }

    /* A new Wi-Fi config means a new provisioning flow has started; clear the
     * cleared flag so the profile can be persisted again */
    g_cloud_profile_cleared = false;

    if (device_cloud_save_string(s_device_cloud.wifi.wifi_ssid,
                                 sizeof(s_device_cloud.wifi.wifi_ssid),
                                 config->ssid) != BK_OK ||
        device_cloud_save_string(s_device_cloud.wifi.wifi_password,
                                 sizeof(s_device_cloud.wifi.wifi_password),
                                 config->password) != BK_OK) {
        return BK_ERR_PARAM;
    }

    LOGI("WiFi config ready ssid=%s\r\n", s_device_cloud.wifi.wifi_ssid);
    return BK_OK;
}

bk_err_t device_cloud_wifi_connect_with_ready_cb(device_cloud_wifi_ready_cb_t ready_cb)
{
    bk_err_t ret;

    if (ready_cb == NULL) {
        return BK_ERR_PARAM;
    }
    if (s_device_cloud.wifi.connecting &&
        s_device_cloud.wifi.ready_cb != NULL &&
        s_device_cloud.wifi.ready_cb != ready_cb) {
        LOGW("another WiFi ready callback is pending\r\n");
        return BK_ERR_STATE;
    }

    s_device_cloud.wifi.ready_cb = ready_cb;
    ret = device_cloud_wifi_connect();
    if (ret != BK_OK && s_device_cloud.wifi.ready_cb == ready_cb) {
        s_device_cloud.wifi.ready_cb = NULL;
    }
    return ret;
}

bk_err_t device_cloud_wifi_connect(void)
{
    wifi_sta_config_t config = {0};
    bk_err_t ret;

    if (!s_device_cloud.initialized) {
        return BK_ERR_STATE;
    }
    if (s_device_cloud.wifi.connected) {
        LOGI("WiFi already connected, ssid=%s\r\n", s_device_cloud.wifi.wifi_ssid);
        device_cloud_handle_network_ready();
        return BK_OK;
    }
    if (s_device_cloud.wifi.connecting) {
        LOGI("WiFi connect already in progress\r\n");
        return BK_OK;
    }

    LOGI("start WiFi connect ssid=%s\r\n", s_device_cloud.wifi.wifi_ssid);
    os_strncpy(config.ssid, s_device_cloud.wifi.wifi_ssid, sizeof(config.ssid) - 1);
    os_strncpy(config.password, s_device_cloud.wifi.wifi_password, sizeof(config.password) - 1);
    config.security = WIFI_SECURITY_AUTO;

    s_device_cloud.wifi.connecting = true;
    ret = bk_wifi_sta_set_config(&config);
    if (ret == BK_OK) {
        ret = bk_wifi_sta_start();
    }
    os_memset(&config, 0, sizeof(config));

    if (ret != BK_OK) {
        s_device_cloud.wifi.connecting = false;
        s_device_cloud.wifi.ready_cb = NULL;
        LOGE("start WiFi connect failed: %d\r\n", ret);
        device_cloud_emit_event(DEVICE_CLOUD_EVENT_WIFI_CONNECT_FAILED, ret);
        return ret;
    }

    return BK_OK;
}

bk_err_t device_cloud_wifi_disconnect(void)
{
    s_device_cloud.wifi.connecting = false;
    s_device_cloud.wifi.connected = false;
    s_device_cloud.wifi.ready_cb = NULL;
    LOGI("WiFi disconnect requested\r\n");
    return BK_OK;
}
