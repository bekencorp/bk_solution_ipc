#include "device_cloud_internal.h"

#include <components/event.h>
#include <components/log.h>
#include <components/netif.h>
#include <modules/wifi.h>
#include <modules/wifi_types.h>
#include <os/mem.h>
#include <os/os.h>
#include <os/str.h>

#if defined(CONFIG_BK_WIFI_BACKUP) && (CONFIG_BK_WIFI_BACKUP)
#include "bk_wifi_backup.h"
#endif

#define TAG "dev_cloud_wifi"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define DEVICE_CLOUD_FLOW_TASK_STACK 4096
/* The autostart worker only snapshots the cached credentials and queues the
 * doorbell CS2 start request; it does not decrypt flash. 3 KB covers the
 * credential copies while trimming the previous generous 4 KB. */
#define DEVICE_CLOUD_CS2_TASK_STACK  3072
/* One-shot guard for the CS2 restore worker. The SDK event task only has a
 * 3 KB stack, so the decrypt/flash/queue work must not run in its context. */
static volatile bool s_cs2_autostart_running;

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

static void device_cloud_cs2_autostart_task(void *arg)
{
    (void)arg;

    (void)device_cloud_cs2_autostart();
    __atomic_store_n(&s_cs2_autostart_running, false, __ATOMIC_RELEASE);
    rtos_delete_thread(NULL);
}

/* Restore the CS2 listener after a reboot or a Wi-Fi switch. The credentials
 * are already cached by the profile load path, so this only needs a small
 * worker for the flash/queue work instead of the 3 KB event task. */
static void device_cloud_schedule_cs2_autostart(void)
{
    beken_thread_t thread = NULL;
    bk_err_t ret;

    /* Claim the one-shot slot first, then check the lifecycle flag. deinit
     * clears the flag before it waits for this slot, so either the worker is
     * visible to the wait or it refuses to start; no new thread can be created
     * after the locks are destroyed. */
    if (__atomic_test_and_set(&s_cs2_autostart_running, __ATOMIC_ACQUIRE)) {
        return;
    }
    if (!s_device_cloud.initialized) {
        __atomic_store_n(&s_cs2_autostart_running, false, __ATOMIC_RELEASE);
        return;
    }

    ret = rtos_create_thread(&thread,
                             BEKEN_DEFAULT_WORKER_PRIORITY,
                             "dc_cs2",
                             (beken_thread_function_t)device_cloud_cs2_autostart_task,
                             DEVICE_CLOUD_CS2_TASK_STACK,
                             NULL);
    if (ret != BK_OK) {
        __atomic_store_n(&s_cs2_autostart_running, false, __ATOMIC_RELEASE);
        LOGE("create CS2 autostart task failed: %d\r\n", ret);
    }
}

/* Wait for the one-shot CS2 autostart worker before the caller destroys the
 * CS2/store mutexes. Bounded, because a stuck worker must not hang shutdown. */
void device_cloud_wait_cs2_idle(void)
{
    uint32_t waited = 0;

    while (__atomic_load_n(&s_cs2_autostart_running, __ATOMIC_ACQUIRE) &&
           waited < 3000) {
        rtos_delay_milliseconds(10);
        waited += 10;
    }
    if (__atomic_load_n(&s_cs2_autostart_running, __ATOMIC_ACQUIRE)) {
        LOGW("CS2 autostart worker still running at deinit\r\n");
    }
}

static int device_cloud_wifi_event_cb(void *arg,
                                      event_module_t event_module,
                                      int event_id,
                                      void *event_data)
{
    (void)arg;
    (void)event_module;

    if (!s_device_cloud.initialized) {
        return BK_OK;
    }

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

    if (!s_device_cloud.initialized) {
        return BK_OK;
    }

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
            /* Restore the CS2 listener after a reboot or a Wi-Fi switch. It is
             * a no-op when another transport was selected or the listener is
             * already running. */
            device_cloud_schedule_cs2_autostart();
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

/* Called by the solution after bk_wifi_backup switched the STA to another AP.
 * The new SSID/password must become the saved network, otherwise the next boot
 * (or the next reconnect) would go back to the unreachable primary AP. */
bk_err_t device_cloud_wifi_apply_switched_network(const char *ssid,
                                                  const char *pwd)
{
    if (!ssid || ssid[0] == '\0' || !pwd) {
        return BK_ERR_PARAM;
    }
    if (!s_device_cloud.initialized) {
        return BK_ERR_STATE;
    }
    /* A factory reset may be racing a switch; never resurrect the profile it
     * just cleared. Only a new provisioning flow may clear this flag. */
    if (g_cloud_profile_cleared) {
        LOGW("profile already cleared, ignore switched network\r\n");
        return BK_ERR_STATE;
    }

    if (device_cloud_save_string(s_device_cloud.wifi.wifi_ssid,
                                 sizeof(s_device_cloud.wifi.wifi_ssid),
                                 ssid) != BK_OK ||
        device_cloud_save_string(s_device_cloud.wifi.wifi_password,
                                 sizeof(s_device_cloud.wifi.wifi_password),
                                 pwd) != BK_OK) {
        return BK_ERR_PARAM;
    }

    LOGI("active network switched to ssid=%s\r\n",
         s_device_cloud.wifi.wifi_ssid);

    if (g_cloud_identity == NULL || g_cloud_identity->device_uid[0] == '\0') {
        /* Not registered yet: the provisioning flow persists the config. */
        return BK_OK;
    }

    return device_cloud_save_profile_to_flash();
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

#if defined(CONFIG_BK_WIFI_BACKUP) && (CONFIG_BK_WIFI_BACKUP)
    /* The backup module owns the STA while it switches networks. Programming
     * the old SSID at this point would cancel the switch, so keep the caller's
     * ready callback armed: the GOT_IP produced by the switch still drives the
     * cloud flow. */
    if (bk_wifi_backup_is_switching()) {
        LOGI("backup network switch in progress, defer WiFi connect\r\n");
        return BK_OK;
    }
#endif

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
