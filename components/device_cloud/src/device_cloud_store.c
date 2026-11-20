#include "device_cloud_internal.h"

#include <components/log.h>
#include <os/mem.h>
#include <os/os.h>
#include <os/str.h>

#include "bk_ef.h"

#define TAG "dev_cloud_store"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)
#define LOGD(...) BK_LOGD(TAG, ##__VA_ARGS__)

#define DEVICE_CLOUD_ENV_VIDEO_3DNR        "dc_3dnr"

/* Registration data is kept as a single KV entry. The old scheme wrote 16
 * separate keys serially, and each write scanned the sector for the previous
 * value and marked it stale, which blocked for about 8s after provisioning.
 * Merging into one entry needs a single write and removes the per-entry header
 * and key-name overhead of all 16 keys. */
#define DEVICE_CLOUD_ENV_PROFILE           "dc_profile"
#define DEVICE_CLOUD_PROFILE_MAGIC         0x50574443u /* "CDWP" */

/* MQTT credentials change on every refresh, so they get their own entry. The
 * env area is 8 KB and always keeps one sector free for GC, so only ~4 KB is
 * writable at a time: rewriting the whole profile blob for a credential change
 * no longer fits, rewriting this one does. */
#define DEVICE_CLOUD_ENV_MQTT_CRED         "dc_mqtt_cred"
#define DEVICE_CLOUD_MQTT_CRED_MAGIC       0x5243444du /* "MDCR" */

/* On-flash dc_profile layout: registration identity only, no MQTT credentials */
typedef struct {
    uint32_t magic;
    uint16_t size;
    uint16_t version;
    uint32_t registered;   /* keep the following int aligned inside the packed struct */
    int device_id;
    device_cloud_wifi_config_t wifi;
    char device_uid[DEVICE_CLOUD_PROFILE_DEVICE_UID_SIZE];
    char device_auth_token[DEVICE_CLOUD_PROFILE_TOKEN_SIZE];
    char iot_server_url[DEVICE_CLOUD_PROFILE_URL_SIZE];
    char msg_server_url[DEVICE_CLOUD_PROFILE_URL_SIZE];
    char p2p_did[DEVICE_CLOUD_P2P_DID_SIZE];
    char p2p_api_license[DEVICE_CLOUD_P2P_API_LICENSE_SIZE];
    char p2p_key[DEVICE_CLOUD_P2P_KEY_SIZE];
    char p2p_init_string[DEVICE_CLOUD_P2P_INIT_STRING_SIZE];
} __attribute__((packed)) device_cloud_profile_blob_t;

typedef struct {
    uint32_t magic;
    uint16_t size;
    uint16_t version;
    char mqtt_broker_url[DEVICE_CLOUD_PROFILE_URL_SIZE];
    char mqtt_client_id[DEVICE_CLOUD_PROFILE_NAME_SIZE];
    char mqtt_username[DEVICE_CLOUD_PROFILE_NAME_SIZE];
    char mqtt_password[DEVICE_CLOUD_PROFILE_TOKEN_SIZE];
} __attribute__((packed)) device_cloud_mqtt_cred_blob_t;

/* Placed in .bss rather than the stack so the caller's task stack is untouched */
static device_cloud_profile_blob_t s_profile_blob;
static device_cloud_mqtt_cred_blob_t s_mqtt_cred_blob;
/* Serializes every save/load that touches the two shared blobs. The switch
 * thread persists the new network while the state machine may be loading the
 * saved profile after WIFI_LOST; without this, one can observe a half-written
 * blob. Created before any cloud flow can run. */
static beken_mutex_t s_store_lock;

bk_err_t device_cloud_store_init(void)
{
    if (s_store_lock != NULL) {
        return BK_OK;
    }
    if (rtos_init_mutex(&s_store_lock) != BK_OK) {
        s_store_lock = NULL;
        return BK_FAIL;
    }
    return BK_OK;
}

void device_cloud_store_deinit(void)
{
    if (s_store_lock != NULL) {
        rtos_deinit_mutex(&s_store_lock);
        s_store_lock = NULL;
    }
}

static void device_cloud_store_lock(void)
{
    if (s_store_lock != NULL) {
        (void)rtos_lock_mutex(&s_store_lock);
    }
}

static void device_cloud_store_unlock(void)
{
    if (s_store_lock != NULL) {
        (void)rtos_unlock_mutex(&s_store_lock);
    }
}

/* Caller must hold s_store_lock. */
static bk_err_t device_cloud_store_save_mqtt_locked(void);

static bk_err_t device_cloud_save_env_string(const char *key,
                                             const char *value,
                                             size_t max_len)
{
#if CONFIG_EASY_FLASH
    size_t value_len;
    int ret;

    if (!key || !value || value[0] == '\0' || max_len == 0) {
        return BK_ERR_PARAM;
    }

    value_len = os_strlen(value) + 1;
    if (value_len > max_len) {
        LOGE("env %s too long, len=%u max=%u\r\n",
             key, (unsigned int)(value_len - 1),
             (unsigned int)(max_len - 1));
        return BK_ERR_PARAM;
    }

    ret = bk_set_env_enhance(key, value, (int)value_len);
    if (ret != BK_OK) {
        LOGE("save env %s failed: %d\r\n", key, ret);
        return BK_FAIL;
    }

    return BK_OK;
#else
    (void)key;
    (void)value;
    (void)max_len;
    LOGW("CONFIG_EASY_FLASH is disabled, skip env save\r\n");
    return BK_ERR_NOT_SUPPORT;
#endif
}

static bk_err_t device_cloud_load_env_string(const char *key,
                                             char *dst,
                                             size_t dst_len)
{
#if CONFIG_EASY_FLASH
    int saved_len;

    if (!key || !dst || dst_len == 0) {
        return BK_ERR_PARAM;
    }

    os_memset(dst, 0, dst_len);
    saved_len = bk_get_env_enhance(key, dst, (int)dst_len);
    if (saved_len <= 0 || (size_t)saved_len > dst_len) {
        return BK_ERR_NOT_FOUND;
    }
    dst[dst_len - 1] = '\0';
    if (dst[0] == '\0') {
        return BK_ERR_NOT_FOUND;
    }

    return BK_OK;
#else
    (void)key;
    (void)dst;
    (void)dst_len;
    return BK_ERR_NOT_SUPPORT;
#endif
}

static bk_err_t device_cloud_save_env_int(const char *key, int value)
{
    char buffer[DEVICE_CLOUD_PROFILE_DEVICE_ID_SIZE];
    int len;

    len = os_snprintf(buffer, sizeof(buffer), "%d", value);
    if (len < 0 || (size_t)len >= sizeof(buffer)) {
        return BK_ERR_PARAM;
    }

    return device_cloud_save_env_string(key, buffer, sizeof(buffer));
}

static bk_err_t device_cloud_load_env_int(const char *key, int *value)
{
    char buffer[DEVICE_CLOUD_PROFILE_DEVICE_ID_SIZE];
    int result = 0;

    if (!value) {
        return BK_ERR_PARAM;
    }

    if (device_cloud_load_env_string(key, buffer, sizeof(buffer)) != BK_OK) {
        return BK_ERR_NOT_FOUND;
    }

    for (size_t i = 0; buffer[i] != '\0'; i++) {
        if (buffer[i] < '0' || buffer[i] > '9') {
            return BK_ERR_PARAM;
        }
        result = result * 10 + (buffer[i] - '0');
    }

    *value = result;
    return BK_OK;
}

bk_err_t device_cloud_save_video_3dnr(int enabled)
{
    return device_cloud_save_env_int(DEVICE_CLOUD_ENV_VIDEO_3DNR, enabled ? 1 : 0);
}

bk_err_t device_cloud_get_video_3dnr(int *enabled)
{
    return device_cloud_load_env_int(DEVICE_CLOUD_ENV_VIDEO_3DNR, enabled);
}

static bk_err_t device_cloud_delete_env_key(const char *key)
{
#if CONFIG_EASY_FLASH
    int ret;

    if (!key) {
        return BK_ERR_PARAM;
    }

    ret = bk_set_env_enhance(key, NULL, 0);
    if (ret == BK_OK || ret == EF_ENV_NAME_ERR) {
        LOGD("delete env %s %s\r\n",
             key, ret == BK_OK ? "ok" : "not found");
        return BK_OK;
    }

    LOGE("delete env %s failed: %d\r\n", key, ret);
    return BK_FAIL;
#else
    (void)key;
    LOGW("CONFIG_EASY_FLASH is disabled, skip env delete\r\n");
    return BK_ERR_NOT_SUPPORT;
#endif
}

/* Every entry this project writes into the shared env area. A layout migration
 * wipes them all; keys owned by the SDK (RTC time, bluetooth pairing, PSRAM
 * calibration, ...) are never in this list and therefore survive */
static const char *const s_project_env_keys[] = {
    DEVICE_CLOUD_ENV_PROFILE,        /* device_cloud_store.c */
    DEVICE_CLOUD_ENV_MQTT_CRED,      /* device_cloud_store.c */
    DEVICE_CLOUD_ENV_VIDEO_3DNR,     /* device_cloud_store.c */
    "dc_cs2_key",                    /* device_cloud_cs2.c */
    "bk_wifi_bk",                    /* bk_wifi_backup.c */
    "db_wifi_info",                  /* doorbell_network.c */
    "db_server_net_info",            /* doorbell_network.c */
    "db_ntwk_service_info",          /* doorbell_network.c */
    "doorbell_keepalive_interval",   /* doorbell_network.c */
    "pt_cfg",                        /* pt_settings.c */
    "ptx_preset",                    /* pt_settings.c */
    "ptx_cruise",                    /* pt_settings.c */
};

/* Delete is a mark-only operation in EasyFlash (no new entry is appended), the
 * space itself is reclaimed by the next GC */
static bk_err_t device_cloud_store_purge_project_keys(void)
{
    bk_err_t result = BK_OK;
    size_t i;

    for (i = 0; i < sizeof(s_project_env_keys) / sizeof(s_project_env_keys[0]); i++) {
        if (device_cloud_delete_env_key(s_project_env_keys[i]) != BK_OK) {
            result = BK_FAIL;
        }
    }

    os_memset(&s_profile_blob, 0, sizeof(s_profile_blob));
    os_memset(&s_mqtt_cred_blob, 0, sizeof(s_mqtt_cred_blob));
    LOGI("project env entries purged\r\n");
    return result;
}

/* Copy one field and validate its length. Failing loudly instead of silently
 * truncating avoids persisting a half-written token */
static bk_err_t device_cloud_store_copy_string(char *dst, size_t dst_len,
                                               const char *src, const char *name)
{
    size_t len;

    if (!dst || dst_len == 0 || !src || src[0] == '\0') {
        LOGE("profile %s empty\r\n", name);
        return BK_ERR_PARAM;
    }

    len = os_strlen(src);
    if (len + 1 > dst_len) {
        LOGE("profile %s too long, len=%u max=%u\r\n",
             name, (unsigned int)len, (unsigned int)(dst_len - 1));
        return BK_ERR_PARAM;
    }

    os_memcpy(dst, src, len + 1);
    return BK_OK;
}

/* Load the whole entry into s_profile_blob and validate it. On a version or
 * layout mismatch every project entry is dropped: the stale 2 KB blob would
 * otherwise stay alive through GC and leave no room for the new layout */
static bk_err_t device_cloud_store_read_profile(void)
{
#if CONFIG_EASY_FLASH
    int got;

    os_memset(&s_profile_blob, 0, sizeof(s_profile_blob));
    got = bk_get_env_enhance(DEVICE_CLOUD_ENV_PROFILE,
                             &s_profile_blob,
                             (int)sizeof(s_profile_blob));
    /* The read length cannot be used as a validity check: bk_get_env_enhance()
     * clamps it to the buffer length, so a stored entry longer than this struct
     * also reads back exactly sizeof(s_profile_blob). The layout is identified by
     * the stored size/version fields instead */
    if (s_profile_blob.magic != DEVICE_CLOUD_PROFILE_MAGIC ||
        s_profile_blob.size != (uint16_t)sizeof(s_profile_blob) ||
        s_profile_blob.version != DEVICE_CLOUD_PROFILE_VERSION) {
        if (got > 0) {
            LOGW("drop incompatible profile: size=%u version=%u\r\n",
                 (unsigned int)s_profile_blob.size,
                 (unsigned int)s_profile_blob.version);
            (void)device_cloud_store_purge_project_keys();
        }
        os_memset(&s_profile_blob, 0, sizeof(s_profile_blob));
        return BK_ERR_NOT_FOUND;
    }

    return BK_OK;
#else
    return BK_ERR_NOT_SUPPORT;
#endif
}

/* MQTT credentials are optional on load: a missing or stale entry only means the
 * next connect is rejected and the credentials are fetched and saved again */
static bk_err_t device_cloud_store_read_mqtt_credentials(void)
{
#if CONFIG_EASY_FLASH
    int got;

    os_memset(&s_mqtt_cred_blob, 0, sizeof(s_mqtt_cred_blob));
    got = bk_get_env_enhance(DEVICE_CLOUD_ENV_MQTT_CRED,
                             &s_mqtt_cred_blob,
                             (int)sizeof(s_mqtt_cred_blob));
    if (s_mqtt_cred_blob.magic != DEVICE_CLOUD_MQTT_CRED_MAGIC ||
        s_mqtt_cred_blob.size != (uint16_t)sizeof(s_mqtt_cred_blob) ||
        s_mqtt_cred_blob.version != DEVICE_CLOUD_PROFILE_VERSION) {
        if (got > 0) {
            (void)device_cloud_delete_env_key(DEVICE_CLOUD_ENV_MQTT_CRED);
        }
        os_memset(&s_mqtt_cred_blob, 0, sizeof(s_mqtt_cred_blob));
        return BK_ERR_NOT_FOUND;
    }

    /* The cached copy is compared with os_strcmp() before the next write. */
    s_mqtt_cred_blob.mqtt_broker_url[sizeof(s_mqtt_cred_blob.mqtt_broker_url) - 1] = '\0';
    s_mqtt_cred_blob.mqtt_client_id[sizeof(s_mqtt_cred_blob.mqtt_client_id) - 1] = '\0';
    s_mqtt_cred_blob.mqtt_username[sizeof(s_mqtt_cred_blob.mqtt_username) - 1] = '\0';
    s_mqtt_cred_blob.mqtt_password[sizeof(s_mqtt_cred_blob.mqtt_password) - 1] = '\0';
    return BK_OK;
#else
    return BK_ERR_NOT_SUPPORT;
#endif
}

bk_err_t device_cloud_save_profile_to_flash(void)
{
#if CONFIG_EASY_FLASH
    int ret;

    device_cloud_store_lock();

    if (g_cloud_profile_cleared) {
        LOGW("profile already cleared, skip save\r\n");
        device_cloud_store_unlock();
        return BK_ERR_STATE;
    }

    os_memset(&s_profile_blob, 0, sizeof(s_profile_blob));
    s_profile_blob.magic = DEVICE_CLOUD_PROFILE_MAGIC;
    s_profile_blob.size = (uint16_t)sizeof(s_profile_blob);
    s_profile_blob.version = DEVICE_CLOUD_PROFILE_VERSION;
    s_profile_blob.registered = 1;
    s_profile_blob.device_id = g_cloud_identity->device_id;

    if (device_cloud_store_copy_string(s_profile_blob.wifi.ssid,
                                       sizeof(s_profile_blob.wifi.ssid),
                                       s_device_cloud.wifi.wifi_ssid,
                                       "wifi_ssid") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.wifi.password,
                                       sizeof(s_profile_blob.wifi.password),
                                       s_device_cloud.wifi.wifi_password,
                                       "wifi_password") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.device_uid,
                                       sizeof(s_profile_blob.device_uid),
                                       g_cloud_identity->device_uid,
                                       "device_uid") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.device_auth_token,
                                       sizeof(s_profile_blob.device_auth_token),
                                       g_cloud_identity->device_auth_token,
                                       "device_auth_token") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.iot_server_url,
                                       sizeof(s_profile_blob.iot_server_url),
                                       g_cloud_identity->iot_server_url,
                                       "iot_server_url") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.msg_server_url,
                                       sizeof(s_profile_blob.msg_server_url),
                                       g_cloud_identity->msg_server_url,
                                       "msg_server_url") != BK_OK) {
        device_cloud_store_unlock();
        return BK_FAIL;
    }

    /* CS2 credentials live in their own AES-256-GCM entry; keeping a plaintext
     * copy in dc_profile would defeat that. The profile copy is only written
     * when the encrypted entry is unavailable (e.g. the secure save failed),
     * so a device never loses its listener because of a storage failure. */
    if (!device_cloud_cs2_credentials_ready() &&
        (device_cloud_store_copy_string(s_profile_blob.p2p_did,
                                        sizeof(s_profile_blob.p2p_did),
                                        g_cloud_identity->p2p_did,
                                        "p2p_did") != BK_OK ||
         device_cloud_store_copy_string(s_profile_blob.p2p_api_license,
                                        sizeof(s_profile_blob.p2p_api_license),
                                        g_cloud_identity->p2p_api_license,
                                        "p2p_api_license") != BK_OK ||
         device_cloud_store_copy_string(s_profile_blob.p2p_key,
                                        sizeof(s_profile_blob.p2p_key),
                                        g_cloud_identity->p2p_key,
                                        "p2p_key") != BK_OK ||
         device_cloud_store_copy_string(s_profile_blob.p2p_init_string,
                                        sizeof(s_profile_blob.p2p_init_string),
                                        g_cloud_identity->p2p_init_string,
                                        "p2p_init_string") != BK_OK)) {
        device_cloud_store_unlock();
        return BK_FAIL;
    }

    ret = bk_set_env_enhance(DEVICE_CLOUD_ENV_PROFILE,
                             &s_profile_blob,
                             (int)sizeof(s_profile_blob));
    if (ret != BK_OK) {
        LOGE("save profile failed: %d\r\n", ret);
        device_cloud_store_unlock();
        return BK_FAIL;
    }

    LOGI("profile saved ssid=%s uid=%s p2p_did=%s\r\n",
         s_device_cloud.wifi.wifi_ssid,
         g_cloud_identity->device_uid,
         g_cloud_identity->p2p_did);

    /* Credentials live in their own entry; failing here still leaves a valid
     * registration, the next connect just refreshes them again */
    (void)device_cloud_store_save_mqtt_locked();
    device_cloud_store_unlock();
    return BK_OK;
#else
    LOGW("CONFIG_EASY_FLASH is disabled, skip profile save\r\n");
    return BK_ERR_NOT_SUPPORT;
#endif
}

/* Caller must hold s_store_lock. */
static bk_err_t device_cloud_store_save_mqtt_locked(void)
{
#if CONFIG_EASY_FLASH
    int ret;

    if (g_cloud_profile_cleared) {
        LOGW("profile already cleared, skip mqtt credential save\r\n");
        return BK_ERR_STATE;
    }

    /* Nothing to persist yet. Return before touching the cached blob: a
     * WIFI_LOST during boot can reach the profile save while g_cloud_mqtt is
     * still empty, and the cache read from flash must stay valid. */
    if (g_cloud_mqtt.mqtt_broker_url[0] == '\0' ||
        g_cloud_mqtt.mqtt_client_id[0] == '\0' ||
        g_cloud_mqtt.mqtt_username[0] == '\0' ||
        g_cloud_mqtt.mqtt_password[0] == '\0') {
        return BK_ERR_STATE;
    }

    /* The switch-success path rewrites the profile on every switch; skip the
     * extra EasyFlash write when the credentials did not change. */
    if (s_mqtt_cred_blob.magic == DEVICE_CLOUD_MQTT_CRED_MAGIC &&
        s_mqtt_cred_blob.size == (uint16_t)sizeof(s_mqtt_cred_blob) &&
        s_mqtt_cred_blob.version == DEVICE_CLOUD_PROFILE_VERSION &&
        os_strcmp(s_mqtt_cred_blob.mqtt_broker_url,
                  g_cloud_mqtt.mqtt_broker_url) == 0 &&
        os_strcmp(s_mqtt_cred_blob.mqtt_client_id,
                  g_cloud_mqtt.mqtt_client_id) == 0 &&
        os_strcmp(s_mqtt_cred_blob.mqtt_username,
                  g_cloud_mqtt.mqtt_username) == 0 &&
        os_strcmp(s_mqtt_cred_blob.mqtt_password,
                  g_cloud_mqtt.mqtt_password) == 0) {
        return BK_OK;
    }

    os_memset(&s_mqtt_cred_blob, 0, sizeof(s_mqtt_cred_blob));
    s_mqtt_cred_blob.magic = DEVICE_CLOUD_MQTT_CRED_MAGIC;
    s_mqtt_cred_blob.size = (uint16_t)sizeof(s_mqtt_cred_blob);
    s_mqtt_cred_blob.version = DEVICE_CLOUD_PROFILE_VERSION;

    if (device_cloud_store_copy_string(s_mqtt_cred_blob.mqtt_broker_url,
                                       sizeof(s_mqtt_cred_blob.mqtt_broker_url),
                                       g_cloud_mqtt.mqtt_broker_url,
                                       "mqtt_broker_url") != BK_OK ||
        device_cloud_store_copy_string(s_mqtt_cred_blob.mqtt_client_id,
                                       sizeof(s_mqtt_cred_blob.mqtt_client_id),
                                       g_cloud_mqtt.mqtt_client_id,
                                       "mqtt_client_id") != BK_OK ||
        device_cloud_store_copy_string(s_mqtt_cred_blob.mqtt_username,
                                       sizeof(s_mqtt_cred_blob.mqtt_username),
                                       g_cloud_mqtt.mqtt_username,
                                       "mqtt_username") != BK_OK ||
        device_cloud_store_copy_string(s_mqtt_cred_blob.mqtt_password,
                                       sizeof(s_mqtt_cred_blob.mqtt_password),
                                       g_cloud_mqtt.mqtt_password,
                                       "mqtt_password") != BK_OK) {
        return BK_FAIL;
    }

    ret = bk_set_env_enhance(DEVICE_CLOUD_ENV_MQTT_CRED,
                             &s_mqtt_cred_blob,
                             (int)sizeof(s_mqtt_cred_blob));
    if (ret != BK_OK) {
        LOGE("save mqtt credential failed: %d\r\n", ret);
        /* Force the next save to retry instead of skipping as "unchanged". */
        os_memset(&s_mqtt_cred_blob, 0, sizeof(s_mqtt_cred_blob));
        return BK_FAIL;
    }

    LOGI("mqtt credential saved client_id=%s\r\n", g_cloud_mqtt.mqtt_client_id);
    return BK_OK;
#else
    LOGW("CONFIG_EASY_FLASH is disabled, skip mqtt credential save\r\n");
    return BK_ERR_NOT_SUPPORT;
#endif
}

bk_err_t device_cloud_save_mqtt_credentials_to_flash(void)
{
    bk_err_t ret;

    device_cloud_store_lock();
    ret = device_cloud_store_save_mqtt_locked();
    device_cloud_store_unlock();
    return ret;
}

/* Wipe every in-RAM cloud copy and stop later saves. Caller holds the store
 * lock. */
static void device_cloud_store_clear_ram_locked(void)
{
    /* Set the cleared flag while wiping the in-RAM copies, so concurrent or
     * later cloud flows cannot persist them again before the reboot. */
    g_cloud_profile_cleared = true;
    os_memset(&s_device_cloud.wifi, 0, sizeof(s_device_cloud.wifi));
    os_memset(&g_cloud_mqtt, 0, sizeof(g_cloud_mqtt));
    if (g_cloud_identity != NULL) {
        os_memset(g_cloud_identity, 0, sizeof(*g_cloud_identity));
    }
    os_memset(&s_profile_blob, 0, sizeof(s_profile_blob));
    os_memset(&s_mqtt_cred_blob, 0, sizeof(s_mqtt_cred_blob));
}

/* Factory reset erases the whole ENV partition from the reboot worker, so only
 * the RAM state has to be dropped here; no per-key ENV writes are needed. */
void device_cloud_prepare_factory_reset(void)
{
    device_cloud_store_lock();
    device_cloud_store_clear_ram_locked();
    device_cloud_store_unlock();
    LOGI("saved profile RAM state cleared, ENV will be erased\r\n");
}

bk_err_t device_cloud_clear_saved_profile(void)
{
    bk_err_t result = BK_OK;

    /* Serialize with a concurrent save/load of the same blobs. */
    device_cloud_store_lock();

    device_cloud_store_clear_ram_locked();
    (void)device_cloud_cs2_clear();

    /* Unbinding is a factory reset: every project entry goes back to default,
     * including the pan/tilt settings. SDK entries are left untouched */
    if (device_cloud_store_purge_project_keys() != BK_OK) {
        result = BK_FAIL;
    }

    if (result == BK_OK) {
        LOGI("saved registration profile cleared\r\n");
    } else {
        LOGE("saved registration profile clear incomplete\r\n");
    }

    device_cloud_store_unlock();
    return result;
}

/* Drop the CS2 fields from the on-flash profile blob. Used after the encrypted
 * entry has been written, so no flash dump keeps a plaintext copy of the DID /
 * API license / key / init string. */
static void device_cloud_store_drop_plaintext_cs2(void)
{
    os_memset(s_profile_blob.p2p_did, 0, sizeof(s_profile_blob.p2p_did));
    os_memset(s_profile_blob.p2p_api_license, 0,
              sizeof(s_profile_blob.p2p_api_license));
    os_memset(s_profile_blob.p2p_key, 0, sizeof(s_profile_blob.p2p_key));
    os_memset(s_profile_blob.p2p_init_string, 0,
              sizeof(s_profile_blob.p2p_init_string));

#if CONFIG_EASY_FLASH
    if (bk_set_env_enhance(DEVICE_CLOUD_ENV_PROFILE,
                           &s_profile_blob,
                           (int)sizeof(s_profile_blob)) != BK_OK) {
        LOGW("rewrite profile without plaintext CS2 failed\r\n");
    }
#endif
}

bk_err_t device_cloud_load_profile_from_flash(device_cloud_profile_config_t *profile)
{
    if (!profile) {
        return BK_ERR_PARAM;
    }

    os_memset(profile, 0, sizeof(*profile));

    device_cloud_store_lock();
    if (device_cloud_store_read_profile() != BK_OK) {
        device_cloud_store_unlock();
        return BK_ERR_NOT_FOUND;
    }

    profile->registered = true;
    profile->device_id = s_profile_blob.device_id;
    os_memcpy(&profile->wifi, &s_profile_blob.wifi, sizeof(profile->wifi));
    os_memcpy(profile->device_uid, s_profile_blob.device_uid,
              sizeof(profile->device_uid));
    os_memcpy(profile->device_auth_token, s_profile_blob.device_auth_token,
              sizeof(profile->device_auth_token));
    os_memcpy(profile->iot_server_url, s_profile_blob.iot_server_url,
              sizeof(profile->iot_server_url));
    os_memcpy(profile->msg_server_url, s_profile_blob.msg_server_url,
              sizeof(profile->msg_server_url));
    os_memcpy(profile->p2p_did, s_profile_blob.p2p_did,
              sizeof(profile->p2p_did));
    os_memcpy(profile->p2p_api_license, s_profile_blob.p2p_api_license,
              sizeof(profile->p2p_api_license));
    os_memcpy(profile->p2p_key, s_profile_blob.p2p_key,
              sizeof(profile->p2p_key));
    os_memcpy(profile->p2p_init_string, s_profile_blob.p2p_init_string,
              sizeof(profile->p2p_init_string));

    /* Prefer the encrypted CS2 entry. Devices upgraded from the plaintext-only
     * layout still carry the fields in dc_profile: migrate them once, after
     * which the plaintext copy is dropped from flash. */
    {
        device_cloud_cs2_credentials_t cs2;
        bool have_plaintext = profile->p2p_did[0] != '\0' ||
                              profile->p2p_api_license[0] != '\0' ||
                              profile->p2p_key[0] != '\0' ||
                              profile->p2p_init_string[0] != '\0';

        os_memset(&cs2, 0, sizeof(cs2));
        if (device_cloud_cs2_load(&cs2) == BK_OK) {
            os_memcpy(profile->p2p_did, cs2.p2p_did, sizeof(profile->p2p_did));
            os_memcpy(profile->p2p_api_license, cs2.p2p_api_license,
                      sizeof(profile->p2p_api_license));
            os_memcpy(profile->p2p_key, cs2.p2p_key, sizeof(profile->p2p_key));
            os_memcpy(profile->p2p_init_string, cs2.p2p_init_string,
                      sizeof(profile->p2p_init_string));
            if (have_plaintext) {
                /* Retry a rewrite that failed on the boot that performed the
                 * migration; the encrypted entry is the source of truth. */
                device_cloud_store_drop_plaintext_cs2();
            }
        } else if (profile->p2p_did[0] != '\0' &&
                   profile->p2p_api_license[0] != '\0' &&
                   profile->p2p_key[0] != '\0' &&
                   profile->p2p_init_string[0] != '\0') {
            os_memcpy(cs2.p2p_did, profile->p2p_did, sizeof(cs2.p2p_did));
            os_memcpy(cs2.p2p_api_license, profile->p2p_api_license,
                      sizeof(cs2.p2p_api_license));
            os_memcpy(cs2.p2p_key, profile->p2p_key, sizeof(cs2.p2p_key));
            os_memcpy(cs2.p2p_init_string, profile->p2p_init_string,
                      sizeof(cs2.p2p_init_string));
            if (device_cloud_cs2_save(&cs2) == BK_OK) {
                LOGI("legacy CS2 credentials migrated to encrypted store\r\n");
                device_cloud_store_drop_plaintext_cs2();
            } else {
                LOGW("CS2 credential migration failed, keeping profile copy\r\n");
            }
        }
        os_memset(&cs2, 0, sizeof(cs2));
    }

    /* Credentials are stored apart; without them the connect is rejected once
     * and device_cloud_connect_online() refreshes and saves them again */
    if (device_cloud_store_read_mqtt_credentials() == BK_OK) {
        os_memcpy(profile->mqtt_broker_url, s_mqtt_cred_blob.mqtt_broker_url,
                  sizeof(profile->mqtt_broker_url));
        os_memcpy(profile->mqtt_client_id, s_mqtt_cred_blob.mqtt_client_id,
                  sizeof(profile->mqtt_client_id));
        os_memcpy(profile->mqtt_username, s_mqtt_cred_blob.mqtt_username,
                  sizeof(profile->mqtt_username));
        os_memcpy(profile->mqtt_password, s_mqtt_cred_blob.mqtt_password,
                  sizeof(profile->mqtt_password));
    }

    LOGI("profile loaded ssid=%s uid=%s mqtt_client_id=%s p2p_did=%s\r\n",
         profile->wifi.ssid,
         profile->device_uid,
         profile->mqtt_client_id,
         profile->p2p_did);
    device_cloud_store_unlock();
    return BK_OK;
}

bool device_cloud_is_registered(void)
{
    bool registered;

    device_cloud_store_lock();
    if (device_cloud_store_read_profile() != BK_OK) {
        device_cloud_store_unlock();
        return false;
    }

    registered = s_profile_blob.registered != 0;
    device_cloud_store_unlock();
    return registered;
}
