#include "device_cloud_internal.h"

#include <components/log.h>
#include <os/mem.h>
#include <os/str.h>

#include "bk_ef.h"

#define TAG "dev_cloud_store"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define DEVICE_CLOUD_ENV_REGISTERED        "dc_registered"
#define DEVICE_CLOUD_ENV_WIFI_SSID         "dc_wifi_ssid"
#define DEVICE_CLOUD_ENV_WIFI_PASSWORD     "dc_wifi_password"
#define DEVICE_CLOUD_ENV_DEVICE_ID         "dc_device_id"
#define DEVICE_CLOUD_ENV_DEVICE_UID        "dc_device_uid"
#define DEVICE_CLOUD_ENV_DEVICE_AUTH_TOKEN "dc_device_auth_token"
#define DEVICE_CLOUD_ENV_IOT_SERVER_URL    "dc_iot_server_url"
#define DEVICE_CLOUD_ENV_MSG_SERVER_URL    "dc_msg_server_url"
#define DEVICE_CLOUD_ENV_MQTT_BROKER_URL   "dc_mqtt_broker_url"
#define DEVICE_CLOUD_ENV_MQTT_CLIENT_ID    "dc_mqtt_client_id"
#define DEVICE_CLOUD_ENV_MQTT_USERNAME     "dc_mqtt_username"
#define DEVICE_CLOUD_ENV_MQTT_PASSWORD     "dc_mqtt_password"
#define DEVICE_CLOUD_ENV_P2P_DID           "dc_p2p_did"
#define DEVICE_CLOUD_ENV_P2P_API_LICENSE   "dc_p2p_api_license"
#define DEVICE_CLOUD_ENV_P2P_KEY           "dc_p2p_key"
#define DEVICE_CLOUD_ENV_P2P_INIT_STRING   "dc_p2p_init_string"
#define DEVICE_CLOUD_ENV_VIDEO_3DNR        "dc_3dnr"

/* Registration data is kept as a single KV entry. The old scheme wrote 16
 * separate keys serially, and each write scanned the sector for the previous
 * value and marked it stale, which blocked for about 8s after provisioning.
 * Merging into one entry needs a single write and removes the per-entry header
 * and key-name overhead of all 16 keys. */
#define DEVICE_CLOUD_ENV_PROFILE           "dc_profile"
#define DEVICE_CLOUD_PROFILE_MAGIC         0x50574443u /* "CDWP" */

typedef struct {
    uint32_t magic;
    uint16_t size;
    uint16_t reserved;
    device_cloud_profile_config_t cfg;
} __attribute__((packed)) device_cloud_profile_blob_t;

/* About 1.9 KB. Placed in .bss rather than the stack so a 2 KB local cannot
 * overflow the caller's task stack */
static device_cloud_profile_blob_t s_profile_blob;

/* Keys left behind by the old firmware. They are deleted on upgrade; no data
 * migration is performed, so an upgraded device starts out unregistered */
static const char *const s_legacy_profile_keys[] = {
    DEVICE_CLOUD_ENV_REGISTERED,
    DEVICE_CLOUD_ENV_WIFI_SSID,
    DEVICE_CLOUD_ENV_WIFI_PASSWORD,
    DEVICE_CLOUD_ENV_DEVICE_ID,
    DEVICE_CLOUD_ENV_DEVICE_UID,
    DEVICE_CLOUD_ENV_DEVICE_AUTH_TOKEN,
    DEVICE_CLOUD_ENV_IOT_SERVER_URL,
    DEVICE_CLOUD_ENV_MSG_SERVER_URL,
    DEVICE_CLOUD_ENV_MQTT_BROKER_URL,
    DEVICE_CLOUD_ENV_MQTT_CLIENT_ID,
    DEVICE_CLOUD_ENV_MQTT_USERNAME,
    DEVICE_CLOUD_ENV_MQTT_PASSWORD,
    DEVICE_CLOUD_ENV_P2P_DID,
    DEVICE_CLOUD_ENV_P2P_API_LICENSE,
    DEVICE_CLOUD_ENV_P2P_KEY,
    DEVICE_CLOUD_ENV_P2P_INIT_STRING,
};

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
        LOGI("delete env %s %s\r\n",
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

/* Load the whole entry into s_profile_blob and validate it. A length mismatch
 * means the format does not match or the write was incomplete */
static bk_err_t device_cloud_store_read_profile(void)
{
#if CONFIG_EASY_FLASH
    int got;

    os_memset(&s_profile_blob, 0, sizeof(s_profile_blob));
    got = bk_get_env_enhance(DEVICE_CLOUD_ENV_PROFILE,
                             &s_profile_blob,
                             (int)sizeof(s_profile_blob));
    if (got != (int)sizeof(s_profile_blob) ||
        s_profile_blob.magic != DEVICE_CLOUD_PROFILE_MAGIC ||
        s_profile_blob.size != (uint16_t)sizeof(s_profile_blob)) {
        os_memset(&s_profile_blob, 0, sizeof(s_profile_blob));
        return BK_ERR_NOT_FOUND;
    }

    return BK_OK;
#else
    return BK_ERR_NOT_SUPPORT;
#endif
}

/* The old firmware stored registration data as separate keys. Now that it lives
 * in a single blob they are deleted rather than migrated, to release flash
 * space: otherwise GC would keep carrying them as valid entries, consuming more
 * than half of the usable ENV capacity and forcing an erase on later writes */
static void device_cloud_store_purge_legacy_keys(void)
{
#if CONFIG_EASY_FLASH
    static bool purged;
    size_t i;

    if (purged) {
        return;
    }
    purged = true;

    for (i = 0; i < sizeof(s_legacy_profile_keys) / sizeof(s_legacy_profile_keys[0]); i++) {
        (void)bk_set_env_enhance(s_legacy_profile_keys[i], NULL, 0);
    }

    LOGI("legacy profile keys purged\r\n");
#endif
}

bk_err_t device_cloud_save_profile_to_flash(void)
{
#if CONFIG_EASY_FLASH
    int ret;

    if (g_cloud_profile_cleared) {
        LOGW("profile already cleared, skip save\r\n");
        return BK_ERR_STATE;
    }

    os_memset(&s_profile_blob, 0, sizeof(s_profile_blob));
    s_profile_blob.magic = DEVICE_CLOUD_PROFILE_MAGIC;
    s_profile_blob.size = (uint16_t)sizeof(s_profile_blob);
    s_profile_blob.cfg.registered = true;
    s_profile_blob.cfg.device_id = g_cloud_identity->device_id;

    if (device_cloud_store_copy_string(s_profile_blob.cfg.wifi.ssid,
                                       sizeof(s_profile_blob.cfg.wifi.ssid),
                                       s_device_cloud.wifi.wifi_ssid,
                                       "wifi_ssid") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.cfg.wifi.password,
                                       sizeof(s_profile_blob.cfg.wifi.password),
                                       s_device_cloud.wifi.wifi_password,
                                       "wifi_password") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.cfg.device_uid,
                                       sizeof(s_profile_blob.cfg.device_uid),
                                       g_cloud_identity->device_uid,
                                       "device_uid") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.cfg.device_auth_token,
                                       sizeof(s_profile_blob.cfg.device_auth_token),
                                       g_cloud_identity->device_auth_token,
                                       "device_auth_token") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.cfg.iot_server_url,
                                       sizeof(s_profile_blob.cfg.iot_server_url),
                                       g_cloud_identity->iot_server_url,
                                       "iot_server_url") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.cfg.msg_server_url,
                                       sizeof(s_profile_blob.cfg.msg_server_url),
                                       g_cloud_identity->msg_server_url,
                                       "msg_server_url") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.cfg.mqtt_broker_url,
                                       sizeof(s_profile_blob.cfg.mqtt_broker_url),
                                       g_cloud_mqtt.mqtt_broker_url,
                                       "mqtt_broker_url") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.cfg.mqtt_client_id,
                                       sizeof(s_profile_blob.cfg.mqtt_client_id),
                                       g_cloud_mqtt.mqtt_client_id,
                                       "mqtt_client_id") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.cfg.mqtt_username,
                                       sizeof(s_profile_blob.cfg.mqtt_username),
                                       g_cloud_mqtt.mqtt_username,
                                       "mqtt_username") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.cfg.mqtt_password,
                                       sizeof(s_profile_blob.cfg.mqtt_password),
                                       g_cloud_mqtt.mqtt_password,
                                       "mqtt_password") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.cfg.p2p_did,
                                       sizeof(s_profile_blob.cfg.p2p_did),
                                       g_cloud_identity->p2p_did,
                                       "p2p_did") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.cfg.p2p_api_license,
                                       sizeof(s_profile_blob.cfg.p2p_api_license),
                                       g_cloud_identity->p2p_api_license,
                                       "p2p_api_license") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.cfg.p2p_key,
                                       sizeof(s_profile_blob.cfg.p2p_key),
                                       g_cloud_identity->p2p_key,
                                       "p2p_key") != BK_OK ||
        device_cloud_store_copy_string(s_profile_blob.cfg.p2p_init_string,
                                       sizeof(s_profile_blob.cfg.p2p_init_string),
                                       g_cloud_identity->p2p_init_string,
                                       "p2p_init_string") != BK_OK) {
        return BK_FAIL;
    }

    ret = bk_set_env_enhance(DEVICE_CLOUD_ENV_PROFILE,
                             &s_profile_blob,
                             (int)sizeof(s_profile_blob));
    if (ret != BK_OK) {
        LOGE("save profile failed: %d\r\n", ret);
        return BK_FAIL;
    }

    LOGI("profile saved ssid=%s uid=%s mqtt_client_id=%s p2p_did=%s\r\n",
         s_device_cloud.wifi.wifi_ssid,
         g_cloud_identity->device_uid,
         g_cloud_mqtt.mqtt_client_id,
         g_cloud_identity->p2p_did);
    return BK_OK;
#else
    LOGW("CONFIG_EASY_FLASH is disabled, skip profile save\r\n");
    return BK_ERR_NOT_SUPPORT;
#endif
}

bk_err_t device_cloud_clear_saved_profile(void)
{
    bk_err_t result = BK_OK;
    size_t i;

    /* Set the cleared flag and wipe the in-RAM copies first, so concurrent or
     * later cloud flows cannot persist them, otherwise the just-deleted profile
     * could be written back by device_cloud_save_profile_to_flash() before reboot */
    g_cloud_profile_cleared = true;
    os_memset(&s_device_cloud.wifi, 0, sizeof(s_device_cloud.wifi));
    os_memset(&g_cloud_mqtt, 0, sizeof(g_cloud_mqtt));
    if (g_cloud_identity != NULL) {
        os_memset(g_cloud_identity, 0, sizeof(*g_cloud_identity));
    }
    os_memset(&s_profile_blob, 0, sizeof(s_profile_blob));

    if (device_cloud_delete_env_key(DEVICE_CLOUD_ENV_PROFILE) != BK_OK) {
        result = BK_FAIL;
    }

    /* Also drop the keys left by the old firmware, so a long-press reset leaves
     * no registration data behind in the env area */
    for (i = 0; i < sizeof(s_legacy_profile_keys) / sizeof(s_legacy_profile_keys[0]); i++) {
        if (device_cloud_delete_env_key(s_legacy_profile_keys[i]) != BK_OK) {
            result = BK_FAIL;
        }
    }

    if (device_cloud_delete_env_key(DEVICE_CLOUD_ENV_VIDEO_3DNR) != BK_OK) {
        result = BK_FAIL;
    }

    if (result == BK_OK) {
        LOGI("saved registration profile cleared\r\n");
    } else {
        LOGE("saved registration profile clear incomplete\r\n");
    }

    return result;
}

bk_err_t device_cloud_load_profile_from_flash(device_cloud_profile_config_t *profile)
{
    if (!profile) {
        return BK_ERR_PARAM;
    }

    os_memset(profile, 0, sizeof(*profile));

    device_cloud_store_purge_legacy_keys();

    if (device_cloud_store_read_profile() != BK_OK) {
        return BK_ERR_NOT_FOUND;
    }

    os_memcpy(profile, &s_profile_blob.cfg, sizeof(*profile));
    profile->registered = true;

    LOGI("profile loaded ssid=%s uid=%s mqtt_client_id=%s p2p_did=%s\r\n",
         profile->wifi.ssid,
         profile->device_uid,
         profile->mqtt_client_id,
         profile->p2p_did);
    return BK_OK;
}

bool device_cloud_is_registered(void)
{
    device_cloud_store_purge_legacy_keys();

    if (device_cloud_store_read_profile() != BK_OK) {
        return false;
    }

    return s_profile_blob.cfg.registered;
}
