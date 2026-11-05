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

bk_err_t device_cloud_save_profile_to_flash(void)
{
#if CONFIG_EASY_FLASH
    if (g_cloud_profile_cleared) {
        LOGW("profile already cleared, skip save\r\n");
        return BK_ERR_STATE;
    }

    if (device_cloud_save_env_string(DEVICE_CLOUD_ENV_WIFI_SSID,
                                     s_device_cloud.wifi.wifi_ssid,
                                     DEVICE_CLOUD_PROFILE_WIFI_SSID_SIZE) != BK_OK ||
        device_cloud_save_env_string(DEVICE_CLOUD_ENV_WIFI_PASSWORD,
                                     s_device_cloud.wifi.wifi_password,
                                     DEVICE_CLOUD_PROFILE_WIFI_PASSWORD_SIZE) != BK_OK ||
        device_cloud_save_env_int(DEVICE_CLOUD_ENV_DEVICE_ID,
                                  g_cloud_identity->device_id) != BK_OK ||
        device_cloud_save_env_string(DEVICE_CLOUD_ENV_DEVICE_UID,
                                     g_cloud_identity->device_uid,
                                     DEVICE_CLOUD_PROFILE_DEVICE_UID_SIZE) != BK_OK ||
        device_cloud_save_env_string(DEVICE_CLOUD_ENV_DEVICE_AUTH_TOKEN,
                                     g_cloud_identity->device_auth_token,
                                     DEVICE_CLOUD_PROFILE_TOKEN_SIZE) != BK_OK ||
        device_cloud_save_env_string(DEVICE_CLOUD_ENV_IOT_SERVER_URL,
                                     g_cloud_identity->iot_server_url,
                                     DEVICE_CLOUD_PROFILE_URL_SIZE) != BK_OK ||
        device_cloud_save_env_string(DEVICE_CLOUD_ENV_MSG_SERVER_URL,
                                     g_cloud_identity->msg_server_url,
                                     DEVICE_CLOUD_PROFILE_URL_SIZE) != BK_OK ||
        device_cloud_save_env_string(DEVICE_CLOUD_ENV_MQTT_BROKER_URL,
                                     g_cloud_mqtt.mqtt_broker_url,
                                     DEVICE_CLOUD_PROFILE_URL_SIZE) != BK_OK ||
        device_cloud_save_env_string(DEVICE_CLOUD_ENV_MQTT_CLIENT_ID,
                                     g_cloud_mqtt.mqtt_client_id,
                                     DEVICE_CLOUD_PROFILE_NAME_SIZE) != BK_OK ||
        device_cloud_save_env_string(DEVICE_CLOUD_ENV_MQTT_USERNAME,
                                     g_cloud_mqtt.mqtt_username,
                                     DEVICE_CLOUD_PROFILE_NAME_SIZE) != BK_OK ||
        device_cloud_save_env_string(DEVICE_CLOUD_ENV_MQTT_PASSWORD,
                                     g_cloud_mqtt.mqtt_password,
                                     DEVICE_CLOUD_PROFILE_TOKEN_SIZE) != BK_OK ||
        device_cloud_save_env_string(DEVICE_CLOUD_ENV_P2P_DID,
                                     g_cloud_identity->p2p_did,
                                     DEVICE_CLOUD_P2P_DID_SIZE) != BK_OK ||
        device_cloud_save_env_string(DEVICE_CLOUD_ENV_P2P_API_LICENSE,
                                     g_cloud_identity->p2p_api_license,
                                     DEVICE_CLOUD_P2P_API_LICENSE_SIZE) != BK_OK ||
        device_cloud_save_env_string(DEVICE_CLOUD_ENV_P2P_KEY,
                                     g_cloud_identity->p2p_key,
                                     DEVICE_CLOUD_P2P_KEY_SIZE) != BK_OK ||
        device_cloud_save_env_string(DEVICE_CLOUD_ENV_P2P_INIT_STRING,
                                     g_cloud_identity->p2p_init_string,
                                     DEVICE_CLOUD_P2P_INIT_STRING_SIZE) != BK_OK ||
        device_cloud_save_env_string(DEVICE_CLOUD_ENV_REGISTERED,
                                     "1",
                                     DEVICE_CLOUD_PROFILE_REGISTERED_SIZE) != BK_OK) {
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
    static const char *const keys[] = {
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
        DEVICE_CLOUD_ENV_VIDEO_3DNR,
    };
    bk_err_t result = BK_OK;

    /* Set the cleared flag and wipe the in-RAM copies first, so concurrent or
     * later cloud flows cannot persist them, otherwise the just-deleted profile
     * could be written back by device_cloud_save_profile_to_flash() before reboot */
    g_cloud_profile_cleared = true;
    os_memset(&s_device_cloud.wifi, 0, sizeof(s_device_cloud.wifi));
    os_memset(&g_cloud_mqtt, 0, sizeof(g_cloud_mqtt));
    if (g_cloud_identity != NULL) {
        os_memset(g_cloud_identity, 0, sizeof(*g_cloud_identity));
    }

    for (size_t i = 0; i < sizeof(keys) / sizeof(keys[0]); i++) {
        if (device_cloud_delete_env_key(keys[i]) != BK_OK) {
            result = BK_FAIL;
        }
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
#if CONFIG_EASY_FLASH
    char registered[DEVICE_CLOUD_PROFILE_REGISTERED_SIZE];

    if (!profile) {
        return BK_ERR_PARAM;
    }

    os_memset(profile, 0, sizeof(*profile));

    if (device_cloud_load_env_string(DEVICE_CLOUD_ENV_REGISTERED,
                                     registered,
                                     sizeof(registered)) != BK_OK ||
        os_strcmp(registered, "1") != 0) {
        return BK_ERR_NOT_FOUND;
    }

    if (device_cloud_load_env_string(DEVICE_CLOUD_ENV_WIFI_SSID,
                                     profile->wifi.ssid,
                                     sizeof(profile->wifi.ssid)) != BK_OK ||
        device_cloud_load_env_string(DEVICE_CLOUD_ENV_WIFI_PASSWORD,
                                     profile->wifi.password,
                                     sizeof(profile->wifi.password)) != BK_OK ||
        device_cloud_load_env_int(DEVICE_CLOUD_ENV_DEVICE_ID,
                                  &profile->device_id) != BK_OK ||
        device_cloud_load_env_string(DEVICE_CLOUD_ENV_DEVICE_UID,
                                     profile->device_uid,
                                     sizeof(profile->device_uid)) != BK_OK ||
        device_cloud_load_env_string(DEVICE_CLOUD_ENV_DEVICE_AUTH_TOKEN,
                                     profile->device_auth_token,
                                     sizeof(profile->device_auth_token)) != BK_OK ||
        device_cloud_load_env_string(DEVICE_CLOUD_ENV_IOT_SERVER_URL,
                                     profile->iot_server_url,
                                     sizeof(profile->iot_server_url)) != BK_OK ||
        device_cloud_load_env_string(DEVICE_CLOUD_ENV_MSG_SERVER_URL,
                                     profile->msg_server_url,
                                     sizeof(profile->msg_server_url)) != BK_OK ||
        device_cloud_load_env_string(DEVICE_CLOUD_ENV_MQTT_BROKER_URL,
                                     profile->mqtt_broker_url,
                                     sizeof(profile->mqtt_broker_url)) != BK_OK ||
        device_cloud_load_env_string(DEVICE_CLOUD_ENV_MQTT_CLIENT_ID,
                                     profile->mqtt_client_id,
                                     sizeof(profile->mqtt_client_id)) != BK_OK ||
        device_cloud_load_env_string(DEVICE_CLOUD_ENV_MQTT_USERNAME,
                                     profile->mqtt_username,
                                     sizeof(profile->mqtt_username)) != BK_OK ||
        device_cloud_load_env_string(DEVICE_CLOUD_ENV_MQTT_PASSWORD,
                                     profile->mqtt_password,
                                     sizeof(profile->mqtt_password)) != BK_OK ||
        device_cloud_load_env_string(DEVICE_CLOUD_ENV_P2P_DID,
                                     profile->p2p_did,
                                     sizeof(profile->p2p_did)) != BK_OK ||
        device_cloud_load_env_string(DEVICE_CLOUD_ENV_P2P_API_LICENSE,
                                     profile->p2p_api_license,
                                     sizeof(profile->p2p_api_license)) != BK_OK ||
        device_cloud_load_env_string(DEVICE_CLOUD_ENV_P2P_KEY,
                                     profile->p2p_key,
                                     sizeof(profile->p2p_key)) != BK_OK ||
        device_cloud_load_env_string(DEVICE_CLOUD_ENV_P2P_INIT_STRING,
                                     profile->p2p_init_string,
                                     sizeof(profile->p2p_init_string)) != BK_OK) {
        return BK_FAIL;
    }

    profile->registered = true;
    LOGI("profile loaded ssid=%s uid=%s mqtt_client_id=%s p2p_did=%s\r\n",
         profile->wifi.ssid,
         profile->device_uid,
         profile->mqtt_client_id,
         profile->p2p_did);
    return BK_OK;
#else
    (void)profile;
    return BK_ERR_NOT_SUPPORT;
#endif
}

bool device_cloud_is_registered(void)
{
#if CONFIG_EASY_FLASH
    char registered[DEVICE_CLOUD_PROFILE_REGISTERED_SIZE];

    return device_cloud_load_env_string(DEVICE_CLOUD_ENV_REGISTERED,
                                        registered,
                                        sizeof(registered)) == BK_OK &&
           os_strcmp(registered, "1") == 0;
#else
    return false;
#endif
}
