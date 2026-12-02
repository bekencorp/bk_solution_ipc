#include "pt_command_core.h"

#include <stdio.h>
#include <string.h>

#include <os/mem.h>
#include <os/os.h>

#include "cJSON.h"
#include "components/log.h"
#include "components/netif.h"
#include "device_cloud.h"
#include "modules/wifi.h"
#include "pt_device_control.h"
#include "pt_privacy_service.h"
#include "pt_ptz_session.h"
#include "pt_sd_storage_service.h"
#include "pt_settings.h"
#include "pt_siren.h"
#include "pt_state_store.h"

#if defined(CONFIG_BK_WIFI_BACKUP) && (CONFIG_BK_WIFI_BACKUP)
#include "bk_wifi_backup.h"
#endif

#define TAG "pt_cmd"
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)

#define PT_CMD_INPUT_MAX       900u
#define PT_CMD_OUTPUT_MAX      2048u
#define PT_CMD_QUEUE_DEPTH     8u
#define PT_CMD_ID_MAX          64u
#define PT_CMD_METHOD_MAX      40u
#define PT_CMD_TASK_STACK      6144u
#define PT_CMD_PRIVACY_STACK   4096u
#define PT_CMD_CRUISE_STOP_WAIT_MS  600u

typedef struct {
    bool used;
    char id[PT_CMD_ID_MAX + 1u];
    char method[PT_CMD_METHOD_MAX + 1u];
} pt_cmd_pending_t;

typedef struct {
    bool initialized;
    beken_queue_t queue;
    beken_thread_t thread;
    beken_thread_t privacy_thread;
    beken_mutex_t lock;
    pt_cmd_pending_t ptz;
    pt_cmd_pending_t format;
    pt_cmd_pending_t privacy;
    uint32_t privacy_gen;
} pt_cmd_ctx_t;

typedef struct {
    char id[PT_CMD_ID_MAX + 1u];
    char method[PT_CMD_METHOD_MAX + 1u];
    uint32_t gen;
    bool target;
} pt_cmd_privacy_job_t;

typedef struct {
    const char *name;
    bool supported;
    const char *options;
} pt_cmd_capability_t;

static pt_cmd_ctx_t s_cmd;

static const pt_cmd_capability_t s_capabilities[] = {
    { "preview", true, NULL },
    { "playback", true, NULL },
    { "playback.speed", true, NULL },
    { "playback.audio", true, NULL },
    { "twoWayAudio", true, NULL },
    { "record.enable", true, NULL },
    { "record.mode", true, NULL },
    { "record.clipDuration", false, NULL },
    { "storage.info", true, NULL },
    { "storage.format", true, NULL },
    { "storage.eject", false, NULL },
    { "storage.deleteClips", true, "{\"maxPerRequest\":300}" },
    { "ptz.move", true,
      "{\"directions\":[\"up\",\"down\",\"left\",\"right\"],"
      "\"panSteps\":4050,\"tiltSteps\":1100,"
      "\"durationMinMs\":100,\"durationMaxMs\":5000}" },
    { "ptz.follow", true, NULL },
    { "ptz.preset", true, "{\"maxCount\":4,\"goto\":true}" },
    { "ptz.cruise", true, "{\"modes\":[\"panorama\",\"preset\"],\"maxWindows\":4}" },
    { "ptz.calibration", true, NULL },
    { "image.osd", true, NULL },
    { "image.nightVision", true, "{\"modes\":[\"auto\",\"on\",\"off\"]}" },
    { "image.flip", true, "{\"modes\":[\"off\",\"flip180\",\"mirror\"]}" },
    { "image.antiFlicker", true, "{\"modes\":[\"off\",\"50hz\",\"60hz\"]}" },
    { "image.privacy", true, NULL },
    { "motion.detection", true, NULL },
    { "motion.area", false, NULL },
    { "sound.detection", true, "{\"sensitivityValues\":[0,1]}" },
    { "siren", true, "{\"durationMin\":10,\"durationMax\":240}" },
    { "alarm.sound", true, NULL },
    { "light.control", false, NULL },
    { "speaker.volume", true, "{\"min\":0,\"max\":100,\"step\":10}" },
    { "device.reboot", true, NULL },
    { "device.unbind", true, NULL },
    { "device.networkInfo", true, NULL },
    { "storage.download", true, "{\"chunkSize\":16384,\"resume\":1,\"crc\":1}" },
#if defined(CONFIG_BK_WIFI_BACKUP) && (CONFIG_BK_WIFI_BACKUP)
    { "wifi.getInfo", true, NULL },
    { "wifi.backup", true, "{\"maxNum\":3}" },
    { "wifi.switch", true, NULL },
#endif
};

/* limit 0 means unlimited; returns serialized length, 0 means serialization failed. */
static size_t pt_cmd_publish_limited(const char *suffix, cJSON *root,
                                     size_t limit)
{
    char *text = cJSON_PrintUnformatted(root);
    size_t len = 0u;

    if (text != NULL) {
        len = strlen(text);
        if (limit == 0u || len <= limit) {
            (void)device_cloud_publish_message(suffix, text, len);
        }
        cJSON_free(text);
    }
    cJSON_Delete(root);
    return len;
}

static void pt_cmd_publish(const char *suffix, cJSON *root)
{
    (void)pt_cmd_publish_limited(suffix, root, 0u);
}

static void pt_cmd_publish_state(cJSON *fields, uint32_t revision,
                                 const char *cause)
{
    cJSON *root = cJSON_CreateObject();

    if (root == NULL) {
        cJSON_Delete(fields);
        return;
    }
    cJSON_AddItemToObject(root, "fields", fields);
    cJSON_AddNumberToObject(root, "revision", revision);
    cJSON_AddStringToObject(root, "cause",
                            cause != NULL ? cause : "device");
    pt_cmd_publish("state", root);
}

static const char *pt_cmd_error_message(const char *code)
{
    if (!strcmp(code, "INVALID_PARAM")) return "invalid param";
    if (!strcmp(code, "NOT_SUPPORTED")) return "not supported";
    if (!strcmp(code, "NOT_FOUND")) return "not found";
    if (!strcmp(code, "SWITCH_FAILED")) return "switch failed";
    if (!strcmp(code, "BUSY")) return "busy";
    if (!strcmp(code, "PTZ_BUSY")) return "ptz busy";
    if (!strcmp(code, "PRIVACY")) return "privacy mode";
    if (!strcmp(code, "NOT_READY")) return "not ready";
    if (!strcmp(code, "STORAGE_ERROR")) return "storage error";
    if (!strcmp(code, "PTZ_TIMEOUT")) return "ptz timeout";
    if (!strcmp(code, "INTERRUPTED")) return "interrupted";
    if (!strcmp(code, "PAYLOAD_TOO_LARGE")) return "payload too large";
    return "internal error";
}

static void pt_cmd_send_reply(const char *id, const char *method,
                              const char *status, const char *code,
                              bool retryable, const char *message,
                              cJSON *result)
{
    cJSON *root = cJSON_CreateObject();
    uint32_t revision;

    if (root == NULL) {
        cJSON_Delete(result);
        return;
    }
    cJSON_AddStringToObject(root, "id", id);
    cJSON_AddStringToObject(root, "method", method);
    cJSON_AddStringToObject(root, "status", status);
    cJSON_AddStringToObject(root, "code", code);
    cJSON_AddBoolToObject(root, "retryable", retryable);
    if (!strcmp(status, "error")) {
        cJSON_AddStringToObject(root, "message",
                                message != NULL ? message :
                                pt_cmd_error_message(code));
    }
    if (result != NULL) {
        cJSON_AddItemToObject(root, "result", result);
    }
    revision = pt_state_store_revision();
    cJSON_AddNumberToObject(root, "revision", revision);
    LOGI("reply id=%s method=%s status=%s code=%s revision=%u\r\n",
         id, method, status, code, (unsigned int)revision);
    pt_cmd_publish("result", root);
}

static void pt_cmd_send_ok(const char *id, const char *method, cJSON *result)
{
    pt_cmd_send_reply(id, method, "ok", "OK", false, NULL, result);
}

static void pt_cmd_send_result(const char *id, const char *method,
                               const char *code, bool retryable,
                               cJSON *result, bool accepted)
{
    pt_cmd_send_reply(id, method, accepted ? "accepted" : "error",
                      code, retryable, NULL, result);
}

static void pt_cmd_send_error(const char *id, const char *method,
                              const char *code, bool retryable)
{
    pt_cmd_send_reply(id, method, "error", code, retryable, NULL, NULL);
}

static void pt_cmd_send_error_msg(const char *id, const char *method,
                                  const char *code, bool retryable,
                                  const char *message)
{
    pt_cmd_send_reply(id, method, "error", code, retryable, message, NULL);
}

static bool pt_cmd_pending_begin(pt_cmd_pending_t *pending,
                                 const char *id, const char *method)
{
    bool ok = false;

    if (rtos_lock_mutex(&s_cmd.lock) != BK_OK) {
        return false;
    }
    if (!pending->used) {
        snprintf(pending->id, sizeof(pending->id), "%s", id);
        snprintf(pending->method, sizeof(pending->method), "%s", method);
        pending->used = true;
        ok = true;
    }
    (void)rtos_unlock_mutex(&s_cmd.lock);
    return ok;
}

static bool pt_cmd_pending_end(pt_cmd_pending_t *pending,
                               char *id, char *method)
{
    bool used;

    if (rtos_lock_mutex(&s_cmd.lock) != BK_OK) {
        return false;
    }
    used = pending->used;
    if (used) {
        snprintf(id, PT_CMD_ID_MAX + 1u, "%s", pending->id);
        snprintf(method, PT_CMD_METHOD_MAX + 1u, "%s", pending->method);
        pending->used = false;
    }
    (void)rtos_unlock_mutex(&s_cmd.lock);
    return used;
}

static void pt_cmd_pending_cancel(pt_cmd_pending_t *pending)
{
    if (rtos_lock_mutex(&s_cmd.lock) == BK_OK) {
        pending->used = false;
        (void)rtos_unlock_mutex(&s_cmd.lock);
    }
}

static const char *pt_cmd_error_code(bk_err_t ret)
{
    switch (ret) {
    case BK_ERR_PARAM:
        return "INVALID_PARAM";
    case BK_ERR_BUSY:
        return "BUSY";
    case BK_ERR_STATE:
        return "NOT_READY";
    case BK_ERR_NOT_SUPPORT:
        return "NOT_SUPPORTED";
    default:
        return "INTERNAL";
    }
}

static bool pt_cmd_error_retryable(bk_err_t ret)
{
    return ret == BK_ERR_BUSY || ret == BK_ERR_STATE ||
           ret == BK_ERR_TIMEOUT || ret == BK_FAIL;
}

static void pt_cmd_send_err(const char *id, const char *method, bk_err_t ret)
{
    pt_cmd_send_error(id, method, pt_cmd_error_code(ret),
                      pt_cmd_error_retryable(ret));
}

static void pt_cmd_send_ptz_err(const char *id, const char *method,
                                bk_err_t ret)
{
    if (ret == BK_ERR_BUSY) {
        pt_cmd_send_error(id, method, "PTZ_BUSY", true);
        return;
    }
    pt_cmd_send_err(id, method, ret);
}

static bool pt_cmd_privacy_blocked(const char *id, const char *method)
{
    bool pending = false;

    /* While a privacy command has been accepted but the background thread has not
     * set entering yet, also reject PTZ/format actions as privacy to prevent them
     * from starting in this window. */
    if (rtos_lock_mutex(&s_cmd.lock) == BK_OK) {
        pending = s_cmd.privacy.used;
        (void)rtos_unlock_mutex(&s_cmd.lock);
    }
    if (!pending && !pt_privacy_service_is_active()) {
        return false;
    }
    pt_cmd_send_error(id, method, "PRIVACY", false);
    return true;
}

/* Only allow keys among a/b/c (NULL means no key at that position); any extra
 * parameter is rejected as INVALID_PARAM. */
static bool pt_cmd_params_only(const cJSON *params, const char *a,
                               const char *b, const char *c)
{
    const cJSON *item;

    for (item = params != NULL ? params->child : NULL;
         item != NULL; item = item->next) {
        if (item->string == NULL) {
            return false;
        }
        if ((a != NULL && !strcmp(item->string, a)) ||
            (b != NULL && !strcmp(item->string, b)) ||
            (c != NULL && !strcmp(item->string, c))) {
            continue;
        }
        return false;
    }
    return true;
}

/* No-parameter method: reject any key as INVALID_PARAM. */
static bool pt_cmd_params_empty(const cJSON *params, const char *id,
                                const char *method)
{
    if (params == NULL || params->child == NULL) {
        return true;
    }
    pt_cmd_send_error(id, method, "INVALID_PARAM", false);
    return false;
}

static void pt_cmd_handle_capability(const char *id, const char *method)
{
    cJSON *root = cJSON_CreateObject();
    cJSON *result;
    cJSON *items;
    uint32_t i;

    if (root == NULL) {
        return;
    }
    result = cJSON_AddObjectToObject(root, "result");
    cJSON_AddNumberToObject(result, "version", 1);
    items = cJSON_AddObjectToObject(result, "items");
    for (i = 0u; i < sizeof(s_capabilities) / sizeof(s_capabilities[0]); i++) {
        const pt_cmd_capability_t *cap = &s_capabilities[i];
        cJSON *item = cJSON_AddObjectToObject(items, cap->name);

        cJSON_AddBoolToObject(item, "supported", cap->supported);
        if (cap->supported && cap->options != NULL) {
            cJSON *options = cJSON_Parse(cap->options);
            cJSON *option;

            if (options == NULL) {
                continue;
            }
            for (option = options->child; option != NULL; option = option->next) {
                cJSON_AddItemToObject(item, option->string,
                                      cJSON_Duplicate(option, true));
            }
            cJSON_Delete(options);
        }
    }
    cJSON_AddStringToObject(root, "id", id);
    cJSON_AddStringToObject(root, "method", method);
    cJSON_AddStringToObject(root, "status", "ok");
    cJSON_AddStringToObject(root, "code", "OK");
    cJSON_AddBoolToObject(root, "retryable", false);
    cJSON_AddNumberToObject(root, "revision", pt_state_store_revision());
    pt_cmd_publish("result", root);
}

static void pt_cmd_handle_siren_get(const char *id, const char *method)
{
    bool on = false;
    cJSON *result;

    (void)pt_siren_get(&on);
    result = cJSON_CreateObject();
    if (result == NULL) {
        pt_cmd_send_error(id, method, "INTERNAL", false);
        return;
    }
    cJSON_AddBoolToObject(result, "enabled", on);
    pt_cmd_send_ok(id, method, result);
}

static void pt_cmd_handle_siren_set(const char *id, const char *method,
                                    const cJSON *params)
{
    const cJSON *enabled_item;
    bool enabled;
    bool final = false;
    bk_err_t ret;
    cJSON *result;

    if (pt_cmd_privacy_blocked(id, method)) {
        return;
    }
    if (!pt_cmd_params_only(params, "enabled", NULL, NULL)) {
        pt_cmd_send_error(id, method, "INVALID_PARAM", false);
        return;
    }
    enabled_item = params != NULL ? cJSON_GetObjectItem(params, "enabled") : NULL;
    if (!cJSON_IsBool(enabled_item)) {
        pt_cmd_send_error(id, method, "INVALID_PARAM", false);
        return;
    }
    enabled = cJSON_IsTrue(enabled_item);
    ret = pt_siren_set(enabled);
    if (ret != BK_OK) {
        pt_cmd_send_err(id, method, ret);
        return;
    }

    (void)pt_siren_get(&final);
    result = cJSON_CreateObject();
    if (result == NULL) {
        pt_cmd_send_error(id, method, "INTERNAL", false);
        return;
    }
    cJSON_AddBoolToObject(result, "enabled", final);
    pt_cmd_send_ok(id, method, result);
}

static void pt_cmd_handle_state_get(const char *id, const char *method,
                                    const cJSON *params)
{
    const cJSON *names = NULL;
    const char *bad_field = NULL;
    char message[PT_CMD_METHOD_MAX + 16u];
    cJSON *fields;
    cJSON *result;
    cJSON *root;
    size_t len;

    if (!pt_cmd_params_only(params, "fields", NULL, NULL)) {
        pt_cmd_send_error(id, method, "INVALID_PARAM", false);
        return;
    }
    if (params != NULL) {
        names = cJSON_GetObjectItem(params, "fields");
        if (names != NULL && !cJSON_IsArray(names)) {
            pt_cmd_send_error(id, method, "INVALID_PARAM", false);
            return;
        }
    }
    /* Snapshot reads, revision read and result enqueue must be serialized with
     * state pushes. */
    pt_state_store_lock_publish();
    fields = pt_state_store_fields_json(names, &bad_field);
    if (fields == NULL) {
        pt_state_store_unlock_publish();
        if (bad_field != NULL) {
            snprintf(message, sizeof(message), "unknown field %s", bad_field);
            pt_cmd_send_error_msg(id, method, "INVALID_PARAM", false, message);
        } else {
            pt_cmd_send_error(id, method, "INVALID_PARAM", false);
        }
        return;
    }
    root = cJSON_CreateObject();
    if (root == NULL) {
        pt_state_store_unlock_publish();
        cJSON_Delete(fields);
        pt_cmd_send_error(id, method, "INTERNAL", true);
        return;
    }
    result = cJSON_AddObjectToObject(root, "result");
    cJSON_AddNumberToObject(result, "schemaVersion", 1);
    cJSON_AddItemToObject(result, "fields", fields);
    cJSON_AddStringToObject(root, "id", id);
    cJSON_AddStringToObject(root, "method", method);
    cJSON_AddStringToObject(root, "status", "ok");
    cJSON_AddStringToObject(root, "code", "OK");
    cJSON_AddBoolToObject(root, "retryable", false);
    cJSON_AddNumberToObject(root, "revision", pt_state_store_revision());
    len = pt_cmd_publish_limited("result", root, PT_CMD_OUTPUT_MAX);
    pt_state_store_unlock_publish();
    if (len == 0u) {
        pt_cmd_send_error(id, method, "INTERNAL", true);
    } else if (len > PT_CMD_OUTPUT_MAX) {
        pt_cmd_send_error(id, method, "PAYLOAD_TOO_LARGE", false);
    }
}

/* The command arrives over MQTT, so the STA link is up by definition. */
static void pt_cmd_handle_get_network_info(const char *id, const char *method)
{
    wifi_link_status_t link = { 0 };
    netif_ip4_config_t ip4 = { 0 };
    uint8_t mac[6] = { 0 };
    char mac_str[18];
    cJSON *result;

    if (bk_wifi_sta_get_link_status(&link) != BK_OK) {
        pt_cmd_send_error(id, method, "INTERNAL", true);
        return;
    }
    if (bk_netif_get_ip4_config(NETIF_IF_STA, &ip4) != BK_OK ||
        ip4.ip[0] == '\0' || !strcmp(ip4.ip, "0.0.0.0")) {
        pt_cmd_send_error(id, method, "NOT_READY", true);
        return;
    }
    if (bk_wifi_sta_get_mac(mac) != BK_OK) {
        pt_cmd_send_error(id, method, "INTERNAL", true);
        return;
    }

    snprintf(mac_str, sizeof(mac_str), "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    result = cJSON_CreateObject();
    if (result == NULL) {
        pt_cmd_send_error(id, method, "INTERNAL", true);
        return;
    }
    cJSON_AddStringToObject(result, "ip", ip4.ip);
    cJSON_AddStringToObject(result, "mac", mac_str);
    cJSON_AddNumberToObject(result, "rssi", link.rssi);
    pt_cmd_send_ok(id, method, result);
}

static void pt_cmd_send_applied(const char *id, const char *method,
                                const char *name, cJSON *value)
{
    cJSON *root = cJSON_CreateObject();
    cJSON *applied;

    if (root == NULL) {
        cJSON_Delete(value);
        return;
    }
    applied = cJSON_AddObjectToObject(root, "applied");
    cJSON_AddItemToObject(applied, name, value);
    cJSON_AddStringToObject(root, "id", id);
    cJSON_AddStringToObject(root, "method", method);
    cJSON_AddStringToObject(root, "status", "ok");
    cJSON_AddStringToObject(root, "code", "OK");
    cJSON_AddBoolToObject(root, "retryable", false);
    cJSON_AddNumberToObject(root, "revision", pt_state_store_revision());
    pt_cmd_publish("result", root);
}

/* Toggling image.privacy blocks until the state machine completes; run it on a
 * dedicated thread so the command queue is not held. */
static void pt_cmd_privacy_worker(void *arg)
{
    pt_cmd_privacy_job_t *job = (pt_cmd_privacy_job_t *)arg;
    bool reply = false;
    bk_err_t ret;

    ret = pt_privacy_service_set(job->target);
    /* Push the final privacyState before replying so both revisions line up. */
    pt_state_store_flush();
    if (rtos_lock_mutex(&s_cmd.lock) == BK_OK) {
        /* If the link was cleaned up or a newer request arrived, the old job no
         * longer replies. */
        if (s_cmd.privacy.used && s_cmd.privacy_gen == job->gen) {
            s_cmd.privacy.used = false;
            reply = true;
        }
        (void)rtos_unlock_mutex(&s_cmd.lock);
    }
    if (reply) {
        if (ret == BK_OK) {
            cJSON *current = pt_state_store_field_json("image.privacy");

            pt_cmd_send_applied(job->id, job->method, "image.privacy",
                                current != NULL ? current :
                                cJSON_CreateBool(job->target));
        } else {
            pt_cmd_send_err(job->id, job->method, ret);
        }
    }
    os_free(job);
    rtos_delete_thread(NULL);
}

static void pt_cmd_handle_config_set(const char *id, const char *method,
                                     const cJSON *params)
{
    const char *name;
    const cJSON *value;
    bk_err_t ret;

    if (params == NULL || cJSON_GetArraySize(params) != 1) {
        pt_cmd_send_error(id, method, "INVALID_PARAM", false);
        return;
    }
    name = params->child->string;
    value = params->child;
    if (!pt_state_store_is_config(name)) {
        char message[PT_CMD_METHOD_MAX + 16u];

        snprintf(message, sizeof(message), "%s not supported",
                 name != NULL ? name : "field");
        pt_cmd_send_error_msg(id, method, "NOT_SUPPORTED", false, message);
        return;
    }

    if (!strcmp(name, "image.privacy")) {
        pt_cmd_privacy_job_t *job;

        if (!cJSON_IsBool(value)) {
            pt_cmd_send_error(id, method, "INVALID_PARAM", false);
            return;
        }
        job = os_malloc(sizeof(*job));
        if (job == NULL) {
            pt_cmd_send_error(id, method, "INTERNAL", true);
            return;
        }
        snprintf(job->id, sizeof(job->id), "%s", id);
        snprintf(job->method, sizeof(job->method), "%s", method);
        job->target = cJSON_IsTrue(value);

        /* used and gen must be updated under the same lock so an old job can tell
         * whether it is still valid. */
        if (rtos_lock_mutex(&s_cmd.lock) != BK_OK) {
            os_free(job);
            pt_cmd_send_error(id, method, "INTERNAL", true);
            return;
        }
        if (s_cmd.privacy.used) {
            (void)rtos_unlock_mutex(&s_cmd.lock);
            os_free(job);
            pt_cmd_send_error(id, method, "BUSY", true);
            return;
        }
        s_cmd.privacy.used = true;
        job->gen = ++s_cmd.privacy_gen;
        (void)rtos_unlock_mutex(&s_cmd.lock);

        ret = rtos_create_thread(&s_cmd.privacy_thread,
                                 BEKEN_DEFAULT_WORKER_PRIORITY,
                                 "pt_priv",
                                 (beken_thread_function_t)pt_cmd_privacy_worker,
                                 PT_CMD_PRIVACY_STACK, job);
        if (ret != BK_OK) {
            os_free(job);
            pt_cmd_pending_cancel(&s_cmd.privacy);
            pt_cmd_send_error(id, method, "INTERNAL", true);
        }
        return;
    }

    ret = pt_state_store_apply_config(name, value);
    if (ret != BK_OK) {
        pt_cmd_send_err(id, method, ret);
        return;
    }

    /* applied sits next to id/method, not inside result; report the device value. */
    pt_cmd_send_applied(id, method, name,
                        pt_state_store_field_json(name));
}

static void pt_cmd_handle_calibrate(const char *id, const char *method)
{
    bk_err_t ret;

    if (pt_cmd_privacy_blocked(id, method)) {
        return;
    }
    if (!pt_cmd_pending_begin(&s_cmd.ptz, id, method)) {
        pt_cmd_send_error(id, method, "PTZ_BUSY", true);
        return;
    }
    ret = pt_ptz_session_calibrate();
    if (ret != BK_OK) {
        pt_cmd_pending_cancel(&s_cmd.ptz);
        pt_cmd_send_ptz_err(id, method, ret);
    }
}

static void pt_cmd_handle_goto_preset(const char *id, const char *method,
                                      const cJSON *params)
{
    const cJSON *index = params != NULL ?
        cJSON_GetObjectItem(params, "index") : NULL;
    bk_err_t ret;

    if (pt_cmd_privacy_blocked(id, method)) {
        return;
    }
    if (!pt_cmd_params_only(params, "index", NULL, NULL)) {
        pt_cmd_send_error(id, method, "INVALID_PARAM", false);
        return;
    }
    if (!cJSON_IsNumber(index) || index->valueint < 0 ||
        index->valueint >= PT_PRESET_NUM) {
        pt_cmd_send_error(id, method, "INVALID_PARAM", false);
        return;
    }
    if (!pt_cmd_pending_begin(&s_cmd.ptz, id, method)) {
        pt_cmd_send_error(id, method, "PTZ_BUSY", true);
        return;
    }
    ret = pt_ptz_session_preset_goto((uint8_t)index->valueint);
    if (ret != BK_OK) {
        pt_cmd_pending_cancel(&s_cmd.ptz);
        pt_cmd_send_ptz_err(id, method, ret);
    }
}

static void pt_cmd_handle_preset_save(const char *id, const char *method,
                                      const cJSON *params)
{
    const cJSON *index = params != NULL ?
        cJSON_GetObjectItem(params, "index") : NULL;
    pt_preset_t saved = { 0 };
    cJSON *result;
    bk_err_t ret;

    if (!pt_cmd_params_only(params, "index", NULL, NULL)) {
        pt_cmd_send_error(id, method, "INVALID_PARAM", false);
        return;
    }
    if (!cJSON_IsNumber(index) || index->valueint < 0 ||
        index->valueint >= PT_PRESET_NUM) {
        pt_cmd_send_error(id, method, "INVALID_PARAM", false);
        return;
    }
    ret = pt_ptz_session_preset_save((uint8_t)index->valueint, &saved);
    if (ret != BK_OK) {
        pt_cmd_send_ptz_err(id, method, ret);
        return;
    }
    result = cJSON_CreateObject();
    cJSON_AddNumberToObject(result, "index", index->valueint);
    cJSON_AddNumberToObject(result, "pan", saved.pan);
    cJSON_AddNumberToObject(result, "tilt", saved.tilt);
    pt_cmd_send_ok(id, method, result);
}

static void pt_cmd_handle_preset_delete(const char *id, const char *method,
                                        const cJSON *params)
{
    const cJSON *index = params != NULL ?
        cJSON_GetObjectItem(params, "index") : NULL;
    cJSON *result;
    bk_err_t ret;

    if (!pt_cmd_params_only(params, "index", NULL, NULL)) {
        pt_cmd_send_error(id, method, "INVALID_PARAM", false);
        return;
    }
    if (!cJSON_IsNumber(index) || index->valueint < 0 ||
        index->valueint >= PT_PRESET_NUM) {
        pt_cmd_send_error(id, method, "INVALID_PARAM", false);
        return;
    }
    ret = pt_ptz_session_preset_delete((uint8_t)index->valueint);
    if (ret != BK_OK) {
        pt_cmd_send_ptz_err(id, method, ret);
        return;
    }
    result = cJSON_CreateObject();
    cJSON_AddNumberToObject(result, "index", index->valueint);
    cJSON_AddBoolToObject(result, "used", false);
    pt_cmd_send_ok(id, method, result);
}

static bool pt_cmd_preset_available(void)
{
    uint8_t i;

    for (i = 0u; i < PT_PRESET_NUM; i++) {
        pt_preset_t preset = { 0 };

        if (pt_settings_get_preset(i, &preset) == BK_OK && preset.used != 0u) {
            return true;
        }
    }
    return false;
}

static void pt_cmd_handle_cruise_start(const char *id, const char *method)
{
    pt_cruise_t cruise = { 0 };
    uint8_t mode = pt_settings_get_u8(PT_SLOT_CRUISE_MODE);
    bk_err_t ret;

    if (pt_cmd_privacy_blocked(id, method)) {
        return;
    }
    (void)pt_settings_get_cruise(&cruise);
    if (mode == PT_PTZ_CRUISE_MODE_PRESET && !pt_cmd_preset_available()) {
        pt_cmd_send_error(id, method, "NOT_READY", true);
        return;
    }
    ret = pt_ptz_session_cruise_configure(true, mode, &cruise);
    if (ret != BK_OK) {
        pt_cmd_send_ptz_err(id, method, ret);
    } else {
        pt_cmd_send_ok(id, method, NULL);
    }
}

static void pt_cmd_handle_cruise_stop(const char *id, const char *method)
{
    pt_cruise_t cruise = { 0 };
    uint8_t mode = pt_settings_get_u8(PT_SLOT_CRUISE_MODE);
    uint32_t waited = 0u;
    bool was_cruising = pt_ptz_session_get_state() == PT_PTZ_STATE_CRUISE;
    bk_err_t ret;

    (void)pt_settings_get_cruise(&cruise);
    ret = pt_ptz_session_cruise_configure(false, mode, &cruise);
    if (ret != BK_OK) {
        pt_cmd_send_ptz_err(id, method, ret);
        return;
    }
    /* Wait for the PTZ to return to idle only when it was actually cruising;
     * calibration/preset goto are unaffected by stop. */
    while (was_cruising && waited < PT_CMD_CRUISE_STOP_WAIT_MS &&
           pt_ptz_session_get_state() != PT_PTZ_STATE_IDLE) {
        rtos_delay_milliseconds(20);
        waited += 20u;
    }
    pt_cmd_send_ok(id, method, NULL);
}

static void pt_cmd_format_done(pt_sd_format_result_t result, void *user)
{
    char id[PT_CMD_ID_MAX + 1u];
    char method[PT_CMD_METHOD_MAX + 1u];

    (void)user;
    if (!pt_cmd_pending_end(&s_cmd.format, id, method)) {
        return;
    }
    switch (result) {
    case PT_SD_FORMAT_OK:
        pt_cmd_send_ok(id, method, NULL);
        break;
    case PT_SD_FORMAT_ERR_BUSY:
        pt_cmd_send_error(id, method, "BUSY", true);
        break;
    case PT_SD_FORMAT_ERR_NO_CARD:
    case PT_SD_FORMAT_ERR_STATE:
        pt_cmd_send_error(id, method, "NOT_READY", true);
        break;
    default:
        pt_cmd_send_error(id, method, "STORAGE_ERROR", true);
        break;
    }
}

static void pt_cmd_handle_storage_format(const char *id, const char *method)
{
    ipc_device_ctrl_status_t status;

    if (pt_cmd_privacy_blocked(id, method)) {
        return;
    }
    if (!pt_cmd_pending_begin(&s_cmd.format, id, method)) {
        pt_cmd_send_error(id, method, "BUSY", true);
        return;
    }
    status = pt_device_control_format_start(pt_cmd_format_done, NULL);
    if (status != IPC_DEVICE_CTRL_OK) {
        pt_cmd_pending_cancel(&s_cmd.format);
        switch (status) {
        case IPC_DEVICE_CTRL_BUSY:
            pt_cmd_send_error(id, method, "BUSY", true);
            break;
        case IPC_DEVICE_CTRL_PRIVACY:
            pt_cmd_send_error(id, method, "PRIVACY", false);
            break;
        case IPC_DEVICE_CTRL_NOT_READY:
            pt_cmd_send_error(id, method, "NOT_READY", true);
            break;
        case IPC_DEVICE_CTRL_INVALID_PARAM:
            pt_cmd_send_error(id, method, "INVALID_PARAM", false);
            break;
        default:
            pt_cmd_send_error(id, method, "STORAGE_ERROR", true);
            break;
        }
    }
}

/* Accepted one-way action that takes the device offline (reboot/unbind); the
 * worker delivers the reply before the network is torn down. */
static void pt_cmd_handle_offline_action(const char *id, const char *method,
                                         ipc_device_ctrl_status_t status,
                                         const char *code)
{
    cJSON *result;

    if (status != IPC_DEVICE_CTRL_OK) {
        switch (status) {
        case IPC_DEVICE_CTRL_BUSY:
            pt_cmd_send_error(id, method, "BUSY", true);
            break;
        case IPC_DEVICE_CTRL_NOT_READY:
            pt_cmd_send_error(id, method, "NOT_READY", true);
            break;
        default:
            pt_cmd_send_error(id, method, "INTERNAL", true);
            break;
        }
        return;
    }
    result = cJSON_CreateObject();
    cJSON_AddBoolToObject(result, "expectOffline", true);
    pt_cmd_send_result(id, method, code, false, result, true);
}

static void pt_cmd_handle_reboot(const char *id, const char *method)
{
    pt_cmd_handle_offline_action(id, method, pt_device_control_reboot_start(),
                                 "REBOOTING");
}

static void pt_cmd_handle_unbind(const char *id, const char *method)
{
    pt_cmd_handle_offline_action(id, method, pt_device_control_unbind_start(),
                                 "UNBINDING");
}

static void pt_cmd_handle_prepare_preview(const char *id, const char *method,
                                          const cJSON *params)
{
    const cJSON *session = params != NULL ?
        cJSON_GetObjectItem(params, "preview_session_id") : NULL;
    const cJSON *transport = params != NULL ?
        cJSON_GetObjectItem(params, "transport") : NULL;
    const cJSON *expires = params != NULL ?
        cJSON_GetObjectItem(params, "expires_in") : NULL;
    cJSON *result;
    bk_err_t ret;

    /* Compatibility with older APPs: besides the three agreed fields, params may
     * carry legacy envelope fields such as msgId/device_uid/timestamp/noise_reduce;
     * the device ignores them instead of treating them as parameter errors. */
    if (!cJSON_IsString(session) || !cJSON_IsString(transport) ||
        (expires != NULL && !cJSON_IsNumber(expires))) {
        pt_cmd_send_error(id, method, "INVALID_PARAM", false);
        return;
    }
    ret = device_cloud_prepare_lan_preview(session->valuestring,
                                           transport->valuestring);
    if (ret != BK_OK) {
        pt_cmd_send_err(id, method, ret);
        return;
    }
    result = cJSON_CreateObject();
    cJSON_AddStringToObject(result, "preview_session_id",
                            session->valuestring);
    pt_cmd_send_ok(id, method, result);
}

static void pt_cmd_ptz_done(pt_ptz_done_job_t job, uint8_t index,
                            pt_ptz_result_t result)
{
    char id[PT_CMD_ID_MAX + 1u];
    char method[PT_CMD_METHOD_MAX + 1u];

    (void)index;
    if (job == PT_PTZ_JOB_DONE_CRUISE_STOP) {
        return;
    }
    if (!pt_cmd_pending_end(&s_cmd.ptz, id, method)) {
        return;
    }
    switch (result) {
    case PT_PTZ_RESULT_OK:
        pt_cmd_send_ok(id, method, NULL);
        break;
    case PT_PTZ_RESULT_TIMEOUT:
        pt_cmd_send_error(id, method, "PTZ_TIMEOUT", false);
        break;
    case PT_PTZ_RESULT_INTERRUPTED:
        pt_cmd_send_error(id, method, "INTERRUPTED", false);
        break;
    default:
        pt_cmd_send_error(id, method, "INTERNAL", true);
        break;
    }
}

/* --------------------------------------------------------------------------
 * Wi-Fi settings and backup network (ipc.wifi.*)
 * -------------------------------------------------------------------------- */

#if defined(CONFIG_BK_WIFI_BACKUP) && (CONFIG_BK_WIFI_BACKUP)

#define PT_WIFI_HASH_HEX_LEN    64u
#define PT_WIFI_HASH_BUF_LEN    (PT_WIFI_HASH_HEX_LEN + 1u)
#define PT_WIFI_TASK_STACK      6144u

/* Result codes kept in "resCode" for compatibility with the existing App
 * Wi-Fi page; the JSON-RPC envelope also carries the string "code". */
#define PT_WIFI_RES_OK          0
#define PT_WIFI_RES_PARAM       (-1)
#define PT_WIFI_RES_NOT_FOUND   (-2)
#define PT_WIFI_RES_BUSY        (-3)
#define PT_WIFI_RES_FAIL        (-4)

typedef enum {
    PT_WIFI_OP_SWITCH = 0,
    PT_WIFI_OP_SWITCH_NEW,
} pt_wifi_op_t;

typedef struct {
    pt_wifi_op_t op;
    char id[PT_CMD_ID_MAX + 1u];
    char method[PT_CMD_METHOD_MAX + 1u];
    char ssid[33];
    char pwd[65];
    uint8_t hash[32];
} pt_wifi_job_t;

static volatile bool s_wifi_job_busy;
static const char s_wifi_hex[] = "0123456789abcdef";

static void pt_wifi_hash_to_hex(const uint8_t hash[32],
                                char out[PT_WIFI_HASH_BUF_LEN])
{
    uint32_t i;

    for (i = 0u; i < 32u; i++) {
        out[i * 2u] = s_wifi_hex[hash[i] >> 4];
        out[i * 2u + 1u] = s_wifi_hex[hash[i] & 0x0Fu];
    }
    out[PT_WIFI_HASH_HEX_LEN] = '\0';
}

static int pt_wifi_hex_nibble(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

static bool pt_wifi_hex_to_hash(const char *hex, uint8_t out[32])
{
    uint32_t i;

    if (hex == NULL || strlen(hex) != PT_WIFI_HASH_HEX_LEN) {
        return false;
    }

    for (i = 0u; i < 32u; i++) {
        int hi = pt_wifi_hex_nibble(hex[i * 2u]);
        int lo = pt_wifi_hex_nibble(hex[i * 2u + 1u]);

        if (hi < 0 || lo < 0) {
            return false;
        }
        out[i] = (uint8_t)((hi << 4) | lo);
    }
    return true;
}

static const char *pt_wifi_json_string(const cJSON *obj, const char *key)
{
    const cJSON *item = obj != NULL ? cJSON_GetObjectItem(obj, key) : NULL;

    if (item != NULL && cJSON_IsString(item) && item->valuestring != NULL) {
        return item->valuestring;
    }
    return NULL;
}

static bool pt_wifi_valid_ssid(const char *ssid)
{
    size_t len = ssid != NULL ? strlen(ssid) : 0u;

    return len > 0u && len <= 32u;
}

static bool pt_wifi_valid_pwd(const char *pwd)
{
    return pwd != NULL && strlen(pwd) <= 64u;
}

static void pt_wifi_reply(const char *id, const char *method, int res)
{
    cJSON *result = cJSON_CreateObject();
    const char *code;

    if (result == NULL) {
        pt_cmd_send_error(id, method, "INTERNAL", true);
        return;
    }
    cJSON_AddNumberToObject(result, "resCode", res);
    if (res == PT_WIFI_RES_OK) {
        pt_cmd_send_ok(id, method, result);
        return;
    }

    code = res == PT_WIFI_RES_PARAM ? "INVALID_PARAM" :
           res == PT_WIFI_RES_NOT_FOUND ? "NOT_FOUND" :
           res == PT_WIFI_RES_BUSY ? "BUSY" : "INTERNAL";
    pt_cmd_send_result(id, method, code, res == PT_WIFI_RES_BUSY, result, false);
}

static void pt_cmd_handle_wifi_get_info(const char *id, const char *method,
                                        const cJSON *params)
{
    bk_wifi_backup_info_t info;
    cJSON *result;
    char hex[PT_WIFI_HASH_BUF_LEN];

    if (!pt_cmd_params_empty(params, id, method)) {
        return;
    }

    os_memset(&info, 0, sizeof(info));
    if (bk_wifi_backup_get_info(&info) != BK_OK) {
        pt_wifi_reply(id, method, PT_WIFI_RES_FAIL);
        return;
    }

    result = cJSON_CreateObject();
    if (result == NULL) {
        pt_cmd_send_error(id, method, "INTERNAL", true);
        return;
    }
    pt_wifi_hash_to_hex(info.hash, hex);
    cJSON_AddNumberToObject(result, "resCode", PT_WIFI_RES_OK);
    cJSON_AddStringToObject(result, "ssid", info.ssid);
    cJSON_AddNumberToObject(result, "rssi", info.rssi);
    cJSON_AddNumberToObject(result, "network", info.network);
    cJSON_AddStringToObject(result, "hash", info.ssid[0] != '\0' ? hex : "");
    cJSON_AddNumberToObject(result, "flags", info.flags);
    pt_cmd_send_ok(id, method, result);
}

static void pt_cmd_handle_wifi_backup_list(const char *id, const char *method,
                                           const cJSON *params)
{
    bk_wifi_backup_ap_t aps[BK_WIFI_BACKUP_MAX];
    bk_wifi_backup_info_t current;
    cJSON *result;
    cJSON *list;
    char hex[PT_WIFI_HASH_BUF_LEN];
    bool have_current;
    int count;
    int i;

    if (!pt_cmd_params_empty(params, id, method)) {
        return;
    }

    os_memset(aps, 0, sizeof(aps));
    os_memset(&current, 0, sizeof(current));
    have_current = bk_wifi_backup_get_info(&current) == BK_OK &&
                   current.ssid[0] != '\0';
    count = bk_wifi_backup_list(aps, BK_WIFI_BACKUP_MAX);
    if (count < 0) {
        os_memset(aps, 0, sizeof(aps));
        pt_wifi_reply(id, method, PT_WIFI_RES_FAIL);
        return;
    }

    result = cJSON_CreateObject();
    if (result == NULL) {
        os_memset(aps, 0, sizeof(aps));
        pt_cmd_send_error(id, method, "INTERNAL", true);
        return;
    }
    cJSON_AddNumberToObject(result, "resCode", PT_WIFI_RES_OK);
    cJSON_AddNumberToObject(result, "maxNum", BK_WIFI_BACKUP_MAX);
    list = cJSON_AddArrayToObject(result, "list");
    if (list == NULL) {
        cJSON_Delete(result);
        os_memset(aps, 0, sizeof(aps));
        pt_cmd_send_error(id, method, "INTERNAL", true);
        return;
    }

    for (i = 0; i < count; i++) {
        cJSON *item;

        /* The current network is reported by getInfo, not as a backup. */
        if (have_current &&
            os_memcmp(aps[i].hash, current.hash, sizeof(current.hash)) == 0) {
            continue;
        }
        item = cJSON_CreateObject();
        if (item == NULL) {
            cJSON_Delete(result);
            os_memset(aps, 0, sizeof(aps));
            pt_cmd_send_error(id, method, "INTERNAL", true);
            return;
        }
        pt_wifi_hash_to_hex(aps[i].hash, hex);
        cJSON_AddStringToObject(item, "ssid", aps[i].ssid);
        cJSON_AddStringToObject(item, "hash", hex);
        cJSON_AddItemToArray(list, item);
    }

    /* Do not keep a second plaintext copy of the passwords around. */
    os_memset(aps, 0, sizeof(aps));
    pt_cmd_send_ok(id, method, result);
}

static void pt_cmd_handle_wifi_backup_add(const char *id, const char *method,
                                          const cJSON *params)
{
    const char *ssid = pt_wifi_json_string(params, "ssid");
    const char *pwd = pt_wifi_json_string(params, "pwd");
    bk_err_t ret;
    uint8_t hash[32];
    char hex[PT_WIFI_HASH_BUF_LEN];
    cJSON *result;

    if (!pt_cmd_params_only(params, "ssid", "pwd", NULL) ||
        !pt_wifi_valid_ssid(ssid) || !pt_wifi_valid_pwd(pwd)) {
        pt_wifi_reply(id, method, PT_WIFI_RES_PARAM);
        return;
    }
    if (bk_wifi_backup_is_switching()) {
        pt_wifi_reply(id, method, PT_WIFI_RES_BUSY);
        return;
    }
    ret = bk_wifi_backup_add(ssid, pwd);
    if (ret == BK_ERR_BUSY) {
        pt_wifi_reply(id, method, PT_WIFI_RES_BUSY);
        return;
    }
    if (ret != BK_OK) {
        pt_wifi_reply(id, method, PT_WIFI_RES_FAIL);
        return;
    }

    os_memset(hash, 0, sizeof(hash));
    (void)bk_wifi_backup_hash(ssid, pwd, hash);
    result = cJSON_CreateObject();
    if (result == NULL) {
        pt_cmd_send_error(id, method, "INTERNAL", true);
        return;
    }
    pt_wifi_hash_to_hex(hash, hex);
    cJSON_AddNumberToObject(result, "resCode", PT_WIFI_RES_OK);
    cJSON_AddStringToObject(result, "ssid", ssid);
    cJSON_AddStringToObject(result, "hash", hex);
    pt_cmd_send_ok(id, method, result);
}

static void pt_cmd_handle_wifi_backup_del(const char *id, const char *method,
                                          const cJSON *params)
{
    const char *hash_hex = pt_wifi_json_string(params, "hash");
    uint8_t hash[32];
    bk_err_t ret;

    if (!pt_cmd_params_only(params, "hash", NULL, NULL) ||
        !pt_wifi_hex_to_hash(hash_hex, hash)) {
        pt_wifi_reply(id, method, PT_WIFI_RES_PARAM);
        return;
    }
    if (!bk_wifi_backup_has_hash(hash)) {
        pt_wifi_reply(id, method, PT_WIFI_RES_NOT_FOUND);
        return;
    }
    if (bk_wifi_backup_is_switching()) {
        pt_wifi_reply(id, method, PT_WIFI_RES_BUSY);
        return;
    }
    ret = bk_wifi_backup_del(hash);
    if (ret == BK_ERR_BUSY) {
        pt_wifi_reply(id, method, PT_WIFI_RES_BUSY);
    } else if (ret == BK_ERR_NOT_FOUND) {
        pt_wifi_reply(id, method, PT_WIFI_RES_NOT_FOUND);
    } else if (ret != BK_OK) {
        pt_wifi_reply(id, method, PT_WIFI_RES_FAIL);
    } else {
        pt_wifi_reply(id, method, PT_WIFI_RES_OK);
    }
}

static void pt_cmd_handle_wifi_backup_set(const char *id, const char *method,
                                          const cJSON *params)
{
    bk_wifi_backup_ap_t aps[BK_WIFI_BACKUP_MAX];
    const cJSON *list = params != NULL ? cJSON_GetObjectItem(params, "list") : NULL;
    bk_err_t ret;
    int count;
    int i;

    if (!pt_cmd_params_only(params, "list", NULL, NULL) ||
        list == NULL || !cJSON_IsArray(list)) {
        pt_wifi_reply(id, method, PT_WIFI_RES_PARAM);
        return;
    }
    count = cJSON_GetArraySize(list);
    if (count < 0 || count > BK_WIFI_BACKUP_MAX) {
        pt_wifi_reply(id, method, PT_WIFI_RES_PARAM);
        return;
    }
    if (bk_wifi_backup_is_switching()) {
        pt_wifi_reply(id, method, PT_WIFI_RES_BUSY);
        return;
    }

    os_memset(aps, 0, sizeof(aps));
    for (i = 0; i < count; i++) {
        const cJSON *item = cJSON_GetArrayItem(list, i);
        const char *ssid = pt_wifi_json_string(item, "ssid");
        const char *pwd = pt_wifi_json_string(item, "pwd");
        const char *hash_hex = pt_wifi_json_string(item, "hash");
        bk_wifi_backup_ap_t existing;

        /* Existing entry: the App sends the hash obtained from the device, so
         * the stored password can be reused and never leaves the device. */
        if (hash_hex != NULL) {
            if (!pt_wifi_hex_to_hash(hash_hex, aps[i].hash)) {
                goto param_error;
            }
            os_memset(&existing, 0, sizeof(existing));
            if (bk_wifi_backup_get_by_hash(aps[i].hash, &existing) == BK_OK) {
                if (ssid != NULL && strcmp(ssid, existing.ssid) != 0) {
                    os_memset(&existing, 0, sizeof(existing));
                    goto param_error;
                }
                snprintf(aps[i].ssid, sizeof(aps[i].ssid), "%s", existing.ssid);
                snprintf(aps[i].pwd, sizeof(aps[i].pwd), "%s", existing.pwd);
                os_memset(&existing, 0, sizeof(existing));
                continue;
            }
            os_memset(&existing, 0, sizeof(existing));
            if (pwd == NULL) {
                os_memset(aps, 0, sizeof(aps));
                pt_wifi_reply(id, method, PT_WIFI_RES_NOT_FOUND);
                return;
            }
        }

        if (!pt_wifi_valid_ssid(ssid) || !pt_wifi_valid_pwd(pwd)) {
            goto param_error;
        }
        snprintf(aps[i].ssid, sizeof(aps[i].ssid), "%s", ssid);
        snprintf(aps[i].pwd, sizeof(aps[i].pwd), "%s", pwd);
    }

    ret = bk_wifi_backup_set_list(aps, count);
    os_memset(aps, 0, sizeof(aps));
    if (ret == BK_ERR_BUSY) {
        pt_wifi_reply(id, method, PT_WIFI_RES_BUSY);
    } else if (ret != BK_OK) {
        pt_wifi_reply(id, method, PT_WIFI_RES_FAIL);
    } else {
        pt_wifi_reply(id, method, PT_WIFI_RES_OK);
    }
    return;

param_error:
    os_memset(aps, 0, sizeof(aps));
    pt_wifi_reply(id, method, PT_WIFI_RES_PARAM);
}

static void pt_wifi_job_thread(void *arg)
{
    pt_wifi_job_t *job = (pt_wifi_job_t *)arg;
    bk_err_t ret;

    if (job->op == PT_WIFI_OP_SWITCH) {
        ret = bk_wifi_backup_switch(job->hash);
    } else {
        ret = bk_wifi_backup_switch_new(job->ssid, job->pwd);
    }

    if (ret == BK_OK) {
        cJSON *result = cJSON_CreateObject();

        if (result == NULL) {
            pt_cmd_send_error(job->id, job->method, "INTERNAL", true);
        } else {
            cJSON_AddNumberToObject(result, "resCode", PT_WIFI_RES_OK);
            if (job->op == PT_WIFI_OP_SWITCH_NEW) {
                uint8_t hash[32];
                char hex[PT_WIFI_HASH_BUF_LEN];

                os_memset(hash, 0, sizeof(hash));
                (void)bk_wifi_backup_hash(job->ssid, job->pwd, hash);
                pt_wifi_hash_to_hex(hash, hex);
                cJSON_AddStringToObject(result, "ssid", job->ssid);
                cJSON_AddStringToObject(result, "hash", hex);
                os_memset(hash, 0, sizeof(hash));
            }
            pt_cmd_send_ok(job->id, job->method, result);
        }
    } else if (ret == BK_ERR_BUSY || bk_wifi_backup_is_switching()) {
        pt_wifi_reply(job->id, job->method, PT_WIFI_RES_BUSY);
    } else {
        pt_wifi_reply(job->id, job->method, PT_WIFI_RES_FAIL);
    }

    os_memset(job, 0, sizeof(*job));
    os_free(job);
    __atomic_store_n(&s_wifi_job_busy, false, __ATOMIC_RELEASE);
    rtos_delete_thread(NULL);
}

static void pt_wifi_start_job(const char *id, const char *method,
                              pt_wifi_op_t op, const uint8_t hash[32],
                              const char *ssid, const char *pwd)
{
    pt_wifi_job_t *job;
    beken_thread_t thread = NULL;
    bk_err_t ret;

    if (bk_wifi_backup_is_switching() ||
        __atomic_test_and_set(&s_wifi_job_busy, __ATOMIC_ACQUIRE)) {
        pt_wifi_reply(id, method, PT_WIFI_RES_BUSY);
        return;
    }

    job = os_malloc(sizeof(*job));
    if (job == NULL) {
        __atomic_store_n(&s_wifi_job_busy, false, __ATOMIC_RELEASE);
        pt_cmd_send_error(id, method, "INTERNAL", true);
        return;
    }
    os_memset(job, 0, sizeof(*job));
    job->op = op;
    snprintf(job->id, sizeof(job->id), "%s", id);
    snprintf(job->method, sizeof(job->method), "%s", method);
    if (hash != NULL) {
        os_memcpy(job->hash, hash, sizeof(job->hash));
    }
    if (ssid != NULL) {
        snprintf(job->ssid, sizeof(job->ssid), "%s", ssid);
    }
    if (pwd != NULL) {
        snprintf(job->pwd, sizeof(job->pwd), "%s", pwd);
    }

    ret = rtos_create_thread(&thread, BEKEN_DEFAULT_WORKER_PRIORITY, "pt_wifi",
                             (beken_thread_function_t)pt_wifi_job_thread,
                             PT_WIFI_TASK_STACK, job);
    if (ret != BK_OK) {
        os_memset(job, 0, sizeof(*job));
        os_free(job);
        __atomic_store_n(&s_wifi_job_busy, false, __ATOMIC_RELEASE);
        pt_cmd_send_error(id, method, "INTERNAL", true);
    }
}

static void pt_cmd_handle_wifi_switch(const char *id, const char *method,
                                      const cJSON *params)
{
    const char *hash_hex = pt_wifi_json_string(params, "hash");
    uint8_t hash[32];

    if (!pt_cmd_params_only(params, "hash", NULL, NULL) ||
        !pt_wifi_hex_to_hash(hash_hex, hash)) {
        pt_wifi_reply(id, method, PT_WIFI_RES_PARAM);
        return;
    }
    if (!bk_wifi_backup_has_hash(hash)) {
        pt_wifi_reply(id, method, PT_WIFI_RES_NOT_FOUND);
        return;
    }
    pt_wifi_start_job(id, method, PT_WIFI_OP_SWITCH, hash, NULL, NULL);
}

static void pt_cmd_handle_wifi_switch_new(const char *id, const char *method,
                                          const cJSON *params)
{
    const char *ssid = pt_wifi_json_string(params, "ssid");
    const char *pwd = pt_wifi_json_string(params, "pwd");

    if (!pt_cmd_params_only(params, "ssid", "pwd", NULL) ||
        !pt_wifi_valid_ssid(ssid) || !pt_wifi_valid_pwd(pwd)) {
        pt_wifi_reply(id, method, PT_WIFI_RES_PARAM);
        return;
    }
    pt_wifi_start_job(id, method, PT_WIFI_OP_SWITCH_NEW, NULL, ssid, pwd);
}

#endif /* CONFIG_BK_WIFI_BACKUP */

static void pt_cmd_dispatch(const char *json, size_t len)
{
    cJSON *root = cJSON_Parse(json);
    cJSON *id_item;
    cJSON *method_item;
    cJSON *params;
    const char *id;
    const char *method;

    if (root == NULL) {
        LOGW("drop unparsable command\r\n");
        return;
    }
    id_item = cJSON_GetObjectItem(root, "id");
    method_item = cJSON_GetObjectItem(root, "method");
    if (!cJSON_IsString(id_item) || id_item->valuestring == NULL ||
        id_item->valuestring[0] == '\0') {
        cJSON_Delete(root);
        return;
    }
    id = id_item->valuestring;
    method = cJSON_IsString(method_item) && method_item->valuestring != NULL ?
        method_item->valuestring : "";

    if (strlen(id) > PT_CMD_ID_MAX) {
        pt_cmd_send_error(id, method, "INVALID_PARAM", false);
        cJSON_Delete(root);
        return;
    }
    if (len > PT_CMD_INPUT_MAX) {
        pt_cmd_send_error(id, method, "PAYLOAD_TOO_LARGE", false);
        cJSON_Delete(root);
        return;
    }
    if (method[0] == '\0') {
        pt_cmd_send_error(id, method, "INVALID_PARAM", false);
        cJSON_Delete(root);
        return;
    }

    params = cJSON_GetObjectItem(root, "params");
    if (params != NULL && !cJSON_IsObject(params)) {
        pt_cmd_send_error(id, method, "INVALID_PARAM", false);
        cJSON_Delete(root);
        return;
    }

    LOGI("command id=%s method=%s\r\n", id, method);
    if (!strcmp(method, "ipc.capability.get")) {
        if (pt_cmd_params_empty(params, id, method)) {
            pt_cmd_handle_capability(id, method);
        }
    } else if (!strcmp(method, "ipc.state.get")) {
        pt_cmd_handle_state_get(id, method, params);
    } else if (!strcmp(method, "ipc.device.getNetworkInfo")) {
        if (pt_cmd_params_empty(params, id, method)) {
            pt_cmd_handle_get_network_info(id, method);
        }
    } else if (!strcmp(method, "ipc.config.set")) {
        pt_cmd_handle_config_set(id, method, params);
    } else if (!strcmp(method, "ipc.ptz.calibrate")) {
        if (pt_cmd_params_empty(params, id, method)) {
            pt_cmd_handle_calibrate(id, method);
        }
    } else if (!strcmp(method, "ipc.ptz.gotoPreset")) {
        pt_cmd_handle_goto_preset(id, method, params);
    } else if (!strcmp(method, "ipc.ptz.preset.save")) {
        pt_cmd_handle_preset_save(id, method, params);
    } else if (!strcmp(method, "ipc.ptz.preset.delete")) {
        pt_cmd_handle_preset_delete(id, method, params);
    } else if (!strcmp(method, "ipc.ptz.cruise.start")) {
        if (pt_cmd_params_empty(params, id, method)) {
            pt_cmd_handle_cruise_start(id, method);
        }
    } else if (!strcmp(method, "ipc.ptz.cruise.stop")) {
        if (pt_cmd_params_empty(params, id, method)) {
            pt_cmd_handle_cruise_stop(id, method);
        }
    } else if (!strcmp(method, "ipc.siren.setState")) {
        pt_cmd_handle_siren_set(id, method, params);
    } else if (!strcmp(method, "ipc.siren.getState")) {
        if (pt_cmd_params_empty(params, id, method)) {
            pt_cmd_handle_siren_get(id, method);
        }
    } else if (!strcmp(method, "ipc.storage.format")) {
        if (pt_cmd_params_empty(params, id, method)) {
            pt_cmd_handle_storage_format(id, method);
        }
    } else if (!strcmp(method, "ipc.device.reboot")) {
        if (pt_cmd_params_empty(params, id, method)) {
            pt_cmd_handle_reboot(id, method);
        }
    } else if (!strcmp(method, "ipc.device.unbind")) {
        if (pt_cmd_params_empty(params, id, method)) {
            pt_cmd_handle_unbind(id, method);
        }
    } else if (!strcmp(method, "ipc.media.prepareLanPreview")) {
        pt_cmd_handle_prepare_preview(id, method, params);
#if defined(CONFIG_BK_WIFI_BACKUP) && (CONFIG_BK_WIFI_BACKUP)
    } else if (!strcmp(method, "ipc.wifi.getInfo")) {
        pt_cmd_handle_wifi_get_info(id, method, params);
    } else if (!strcmp(method, "ipc.wifi.backup.list")) {
        pt_cmd_handle_wifi_backup_list(id, method, params);
    } else if (!strcmp(method, "ipc.wifi.backup.add")) {
        pt_cmd_handle_wifi_backup_add(id, method, params);
    } else if (!strcmp(method, "ipc.wifi.backup.del")) {
        pt_cmd_handle_wifi_backup_del(id, method, params);
    } else if (!strcmp(method, "ipc.wifi.backup.set")) {
        pt_cmd_handle_wifi_backup_set(id, method, params);
    } else if (!strcmp(method, "ipc.wifi.switch")) {
        pt_cmd_handle_wifi_switch(id, method, params);
    } else if (!strcmp(method, "ipc.wifi.switchNew")) {
        pt_cmd_handle_wifi_switch_new(id, method, params);
#endif
    } else {
        pt_cmd_send_error(id, method, "NOT_SUPPORTED", false);
    }
    cJSON_Delete(root);
}

static void pt_cmd_worker(void *arg)
{
    char *json;

    (void)arg;
    while (true) {
        if (rtos_pop_from_queue(&s_cmd.queue, &json, BEKEN_WAIT_FOREVER) != BK_OK) {
            continue;
        }
        if (json != NULL) {
            pt_cmd_dispatch(json, strlen(json));
            os_free(json);
        }
    }
}

void pt_command_core_on_payload(const void *payload, size_t len)
{
    char *copy;

    if (!s_cmd.initialized || payload == NULL || len == 0u) {
        return;
    }
    copy = os_malloc(len + 1u);
    if (copy == NULL) {
        return;
    }
    os_memcpy(copy, payload, len);
    copy[len] = '\0';
    if (rtos_push_to_queue(&s_cmd.queue, &copy, BEKEN_NO_WAIT) != BK_OK) {
        LOGW("command queue full, drop payload len=%u\r\n", (unsigned int)len);
        os_free(copy);
    }
}

void pt_command_core_link_changed(bool connected)
{
    char id[PT_CMD_ID_MAX + 1u];
    char method[PT_CMD_METHOD_MAX + 1u];

    if (connected) {
        return;
    }
    (void)pt_cmd_pending_end(&s_cmd.ptz, id, method);
    (void)pt_cmd_pending_end(&s_cmd.format, id, method);
    /* The privacy pending entry stores only used/gen; id/method live in the job. */
    pt_cmd_pending_cancel(&s_cmd.privacy);
}

bk_err_t pt_command_core_init(void)
{
    bk_err_t ret;

    if (s_cmd.initialized) {
        return BK_OK;
    }
    os_memset(&s_cmd, 0, sizeof(s_cmd));
    ret = rtos_init_mutex(&s_cmd.lock);
    if (ret != BK_OK) {
        return ret;
    }
    ret = rtos_init_queue(&s_cmd.queue, "pt_cmd_queue",
                          sizeof(char *), PT_CMD_QUEUE_DEPTH);
    if (ret != BK_OK) {
        return ret;
    }
    s_cmd.initialized = true;

    pt_ptz_session_set_done_callback(pt_cmd_ptz_done);
    pt_state_store_set_publish_cb(pt_cmd_publish_state);
    (void)device_cloud_register_command_cb(pt_command_core_on_payload);
    (void)device_cloud_register_link_cb(pt_command_core_link_changed);

    ret = rtos_create_thread(&s_cmd.thread, BEKEN_DEFAULT_WORKER_PRIORITY,
                             "pt_cmd",
                             (beken_thread_function_t)pt_cmd_worker,
                             PT_CMD_TASK_STACK, NULL);
    return ret;
}
