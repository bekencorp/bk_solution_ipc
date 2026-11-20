/**
 * @file device_cloud_cs2.c
 * @brief Persistent CS2 (Shangyun P2P) credentials for the IPC/PTZ cloud.
 *
 * The binding result carries the DID / API license / key / init string that the
 * PPCS listener must register with the CS2 server. They used to exist only in
 * the plaintext dc_profile blob, so a flash dump revealed them; keeping a
 * dedicated AES-256-GCM envelope keyed from the chip UID also makes the
 * "device still reachable by DID after a reboot or a Wi-Fi switch" behaviour
 * independent from the provisioning storage.
 *
 * The listener is auto-started on GOT_IP only when the phone previously chose
 * the CS2 transport (recorded in db_ntwk_service_info). A device provisioned by
 * an older firmware that saved a key but no transport record is migrated to
 * CS2, because a valid key can only come from a phone that selected CS2.
 */
#include "device_cloud_internal.h"

#include <components/bk_platform.h>
#include <components/log.h>
#include <components/system.h>
#include <os/mem.h>
#include <os/os.h>
#include <os/str.h>

#include "bk_ef.h"

#if defined(CONFIG_INTEGRATION_DOORBELL) && (CONFIG_INTEGRATION_DOORBELL)
#include "doorbell_comm.h"
#include "doorbell_network.h"
#endif

#if defined(CONFIG_PSA_MBEDTLS) && (CONFIG_PSA_MBEDTLS)
#include "mbedtls/sha256.h"
#include "mbedtls/gcm.h"
#endif

#if defined(CONFIG_GET_UID_ENABLE) && (CONFIG_GET_UID_ENABLE)
#include <components/bk_uid.h>
#endif

#define TAG "dev_cloud_cs2"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define DEVICE_CLOUD_CS2_ENV_KEY      "dc_cs2_key"
#define DEVICE_CLOUD_CS2_BLOB_MAGIC   0x45324344u /* "DC2E" */
#define DEVICE_CLOUD_CS2_BLOB_VERSION 1

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t cipher_len;
    uint8_t iv[12];
    uint8_t tag[16];
    uint8_t cipher[sizeof(device_cloud_cs2_credentials_t)];
} device_cloud_cs2_blob_t;

/* The CS2 service keeps a pointer to the credentials for the whole listener
 * lifetime, so the cached copy must stay valid and must not be overwritten
 * while a listener is running (the boarding layer owns the live struct and
 * performs the stop/restart handshake). */
static device_cloud_cs2_credentials_t s_cs2_creds;
static bool s_cs2_loaded;
/* Protects s_cs2_creds / s_cs2_loaded. Writers: binding save, boot load and
 * factory reset. Readers: GOT_IP autostart worker. Created by
 * device_cloud_cs2_init() before any of those can run. */
static beken_mutex_t s_cs2_lock;

bk_err_t device_cloud_cs2_init(void)
{
    if (s_cs2_lock != NULL) {
        return BK_OK;
    }
    if (rtos_init_mutex(&s_cs2_lock) != BK_OK) {
        s_cs2_lock = NULL;
        return BK_FAIL;
    }
    return BK_OK;
}

void device_cloud_cs2_deinit(void)
{
    if (s_cs2_lock != NULL) {
        rtos_deinit_mutex(&s_cs2_lock);
        s_cs2_lock = NULL;
    }
}

static void device_cloud_cs2_lock(void)
{
    if (s_cs2_lock != NULL) {
        (void)rtos_lock_mutex(&s_cs2_lock);
    }
}

static void device_cloud_cs2_unlock(void)
{
    if (s_cs2_lock != NULL) {
        (void)rtos_unlock_mutex(&s_cs2_lock);
    }
}

static void device_cloud_cs2_sanitize(device_cloud_cs2_credentials_t *creds)
{
    creds->p2p_did[sizeof(creds->p2p_did) - 1] = '\0';
    creds->p2p_api_license[sizeof(creds->p2p_api_license) - 1] = '\0';
    creds->p2p_key[sizeof(creds->p2p_key) - 1] = '\0';
    creds->p2p_init_string[sizeof(creds->p2p_init_string) - 1] = '\0';
}

static bool device_cloud_cs2_valid(const device_cloud_cs2_credentials_t *creds)
{
    return creds != NULL &&
           creds->p2p_did[0] != '\0' &&
           creds->p2p_api_license[0] != '\0' &&
           creds->p2p_key[0] != '\0' &&
           creds->p2p_init_string[0] != '\0';
}

#if defined(CONFIG_PSA_MBEDTLS) && (CONFIG_PSA_MBEDTLS)

static bk_err_t device_cloud_cs2_storage_key(uint8_t out[32])
{
    uint8_t uid[32];
    static const char salt[] = "device_cloud_cs2_storage_v1";
    mbedtls_sha256_context ctx;

    os_memset(uid, 0, sizeof(uid));
#if defined(CONFIG_GET_UID_ENABLE) && (CONFIG_GET_UID_ENABLE)
    if (bk_uid_get_data(uid) != BK_OK) {
        uint8_t mac[6] = {0};
        size_t n;

        LOGW("UID unavailable, fall back to MAC-derived CS2 storage key\n");
        if (bk_get_mac(mac, MAC_TYPE_BASE) != BK_OK) {
            /* A shared fallback key would make the encrypted entry readable on
             * every device of this model. Refuse to store anything instead. */
            LOGE("no device-unique ID, CS2 credentials cannot be stored\n");
            return BK_FAIL;
        }
        os_snprintf((char *)uid, sizeof(uid), "%02X%02X%02X%02X%02X%02X",
                    mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        n = os_strlen((const char *)uid);
        if (n > sizeof(uid)) {
            n = sizeof(uid);
        }
        os_memset(uid + n, 0, sizeof(uid) - n);
    }
#else
    {
        uint8_t mac[6] = {0};
        size_t n;

        if (bk_get_mac(mac, MAC_TYPE_BASE) != BK_OK) {
            LOGE("no device-unique ID, CS2 credentials cannot be stored\n");
            return BK_FAIL;
        }
        os_snprintf((char *)uid, sizeof(uid), "%02X%02X%02X%02X%02X%02X",
                    mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        n = os_strlen((const char *)uid);
        if (n > sizeof(uid)) {
            n = sizeof(uid);
        }
        os_memset(uid + n, 0, sizeof(uid) - n);
    }
#endif

    mbedtls_sha256_init(&ctx);
    (void)mbedtls_sha256_starts(&ctx, 0);
    (void)mbedtls_sha256_update(&ctx, uid, sizeof(uid));
    (void)mbedtls_sha256_update(&ctx, (const unsigned char *)salt, sizeof(salt) - 1);
    (void)mbedtls_sha256_finish(&ctx, out);
    mbedtls_sha256_free(&ctx);

    os_memset(uid, 0, sizeof(uid));
    return BK_OK;
}

bk_err_t device_cloud_cs2_save(const device_cloud_cs2_credentials_t *creds)
{
    device_cloud_cs2_blob_t blob;
    mbedtls_gcm_context gcm;
    uint8_t crypto_key[32];
    int ret;

    if (!device_cloud_cs2_valid(creds)) {
        LOGE("invalid CS2 credentials, not saved\n");
        return BK_ERR_PARAM;
    }

    device_cloud_cs2_lock();

    if (device_cloud_cs2_storage_key(crypto_key) != BK_OK) {
        device_cloud_cs2_unlock();
        return BK_FAIL;
    }

    os_memset(&blob, 0, sizeof(blob));
    blob.magic = DEVICE_CLOUD_CS2_BLOB_MAGIC;
    blob.version = DEVICE_CLOUD_CS2_BLOB_VERSION;
    blob.cipher_len = sizeof(device_cloud_cs2_credentials_t);

    /* GCM requires a unique IV per key. Use the hardware RNG for the full
     * 96-bit IV; never place key material in the plaintext IV. */
    if (bk_fill_rand(blob.iv, sizeof(blob.iv)) != 0) {
        LOGE("generate CS2 IV failed\n");
        os_memset(crypto_key, 0, sizeof(crypto_key));
        device_cloud_cs2_unlock();
        return BK_FAIL;
    }

    mbedtls_gcm_init(&gcm);
    ret = mbedtls_gcm_setkey(&gcm, MBEDTLS_CIPHER_ID_AES, crypto_key, 256);
    if (ret == 0) {
        ret = mbedtls_gcm_crypt_and_tag(&gcm, MBEDTLS_GCM_ENCRYPT,
                                        sizeof(device_cloud_cs2_credentials_t),
                                        blob.iv, sizeof(blob.iv), NULL, 0,
                                        (const unsigned char *)creds,
                                        blob.cipher, sizeof(blob.tag), blob.tag);
    }
    mbedtls_gcm_free(&gcm);
    os_memset(crypto_key, 0, sizeof(crypto_key));

    if (ret != 0) {
        LOGE("CS2 credential encrypt failed: %d\n", ret);
        device_cloud_cs2_unlock();
        return BK_FAIL;
    }

#if defined(CONFIG_EASY_FLASH) && (CONFIG_EASY_FLASH)
    ret = bk_set_env_enhance(DEVICE_CLOUD_CS2_ENV_KEY, &blob, sizeof(blob));
    if (ret != BK_OK) {
        LOGE("CS2 credential save failed: %d\n", ret);
        device_cloud_cs2_unlock();
        return BK_FAIL;
    }
#else
    LOGW("CONFIG_EASY_FLASH is disabled, CS2 credentials are RAM-only\n");
    (void)ret;
#endif

    s_cs2_creds = *creds;
    device_cloud_cs2_sanitize(&s_cs2_creds);
    s_cs2_loaded = true;
    LOGI("CS2 credentials persisted (did=%s)\n", s_cs2_creds.p2p_did);
    device_cloud_cs2_unlock();
    return BK_OK;
}

bk_err_t device_cloud_cs2_load(device_cloud_cs2_credentials_t *creds)
{
    device_cloud_cs2_blob_t blob;
    device_cloud_cs2_credentials_t stored;
    mbedtls_gcm_context gcm;
    uint8_t crypto_key[32];
    bk_err_t result = BK_OK;
    int ret;

    device_cloud_cs2_lock();

    if (s_cs2_loaded) {
        if (creds != NULL) {
            *creds = s_cs2_creds;
        }
        device_cloud_cs2_unlock();
        return BK_OK;
    }

    os_memset(&blob, 0, sizeof(blob));
#if defined(CONFIG_EASY_FLASH) && (CONFIG_EASY_FLASH)
    ret = bk_get_env_enhance(DEVICE_CLOUD_CS2_ENV_KEY, &blob, sizeof(blob));
#else
    ret = 0;
#endif
    if (ret <= 0) {
        result = BK_ERR_NOT_FOUND;
        goto out;
    }
    if (blob.magic != DEVICE_CLOUD_CS2_BLOB_MAGIC ||
        blob.version != DEVICE_CLOUD_CS2_BLOB_VERSION ||
        blob.cipher_len != sizeof(device_cloud_cs2_credentials_t)) {
        LOGW("invalid CS2 credential blob, ignore\n");
        result = BK_FAIL;
        goto out;
    }

    if (device_cloud_cs2_storage_key(crypto_key) != BK_OK) {
        result = BK_FAIL;
        goto out;
    }
    os_memset(&stored, 0, sizeof(stored));
    mbedtls_gcm_init(&gcm);
    ret = mbedtls_gcm_setkey(&gcm, MBEDTLS_CIPHER_ID_AES, crypto_key, 256);
    if (ret == 0) {
        ret = mbedtls_gcm_auth_decrypt(&gcm, blob.cipher_len,
                                       blob.iv, sizeof(blob.iv), NULL, 0,
                                       blob.tag, sizeof(blob.tag),
                                       blob.cipher, (unsigned char *)&stored);
    }
    mbedtls_gcm_free(&gcm);
    os_memset(crypto_key, 0, sizeof(crypto_key));

    if (ret != 0) {
        LOGE("CS2 credential decrypt/auth failed: %d\n", ret);
        result = BK_FAIL;
        goto out;
    }

    device_cloud_cs2_sanitize(&stored);
    if (!device_cloud_cs2_valid(&stored)) {
        LOGW("stored CS2 credentials are incomplete, ignore\n");
        result = BK_FAIL;
        goto out;
    }

    s_cs2_creds = stored;
    s_cs2_loaded = true;
    if (creds != NULL) {
        *creds = stored;
    }

out:
    os_memset(&stored, 0, sizeof(stored));
    device_cloud_cs2_unlock();
    return result;
}

#else /* CONFIG_PSA_MBEDTLS */

bk_err_t device_cloud_cs2_save(const device_cloud_cs2_credentials_t *creds)
{
    (void)creds;
    LOGW("CS2 credential persistence requires CONFIG_PSA_MBEDTLS\n");
    return BK_FAIL;
}

bk_err_t device_cloud_cs2_load(device_cloud_cs2_credentials_t *creds)
{
    (void)creds;
    return BK_ERR_NOT_FOUND;
}

#endif /* CONFIG_PSA_MBEDTLS */

bool device_cloud_cs2_credentials_ready(void)
{
    bool ready;

    device_cloud_cs2_lock();
    ready = s_cs2_loaded && device_cloud_cs2_valid(&s_cs2_creds);
    device_cloud_cs2_unlock();
    return ready;
}

bk_err_t device_cloud_cs2_snapshot(device_cloud_cs2_credentials_t *creds)
{
    if (creds == NULL) {
        return BK_ERR_NULL_PARAM;
    }

    device_cloud_cs2_lock();
    if (!s_cs2_loaded || !device_cloud_cs2_valid(&s_cs2_creds)) {
        device_cloud_cs2_unlock();
        return BK_ERR_NOT_FOUND;
    }
    *creds = s_cs2_creds;
    device_cloud_cs2_unlock();
    return BK_OK;
}

bk_err_t device_cloud_cs2_save_identity(void)
{
    device_cloud_cs2_credentials_t creds;

    if (g_cloud_identity == NULL) {
        return BK_ERR_STATE;
    }

    os_memset(&creds, 0, sizeof(creds));
    os_memcpy(creds.p2p_did, g_cloud_identity->p2p_did, sizeof(creds.p2p_did));
    os_memcpy(creds.p2p_api_license, g_cloud_identity->p2p_api_license,
              sizeof(creds.p2p_api_license));
    os_memcpy(creds.p2p_key, g_cloud_identity->p2p_key, sizeof(creds.p2p_key));
    os_memcpy(creds.p2p_init_string, g_cloud_identity->p2p_init_string,
              sizeof(creds.p2p_init_string));

    bk_err_t ret = device_cloud_cs2_save(&creds);
    os_memset(&creds, 0, sizeof(creds));
    return ret;
}

bk_err_t device_cloud_cs2_clear(void)
{
    int ret = BK_OK;

    device_cloud_cs2_lock();

#if defined(CONFIG_EASY_FLASH) && (CONFIG_EASY_FLASH)
    ret = bk_set_env_enhance(DEVICE_CLOUD_CS2_ENV_KEY, NULL, 0);
#endif

    os_memset(&s_cs2_creds, 0, sizeof(s_cs2_creds));
    s_cs2_loaded = false;
    device_cloud_cs2_unlock();

    if (ret != BK_OK && ret != EF_ENV_NAME_ERR) {
        LOGW("clear CS2 credentials failed: %d\n", ret);
        return BK_FAIL;
    }
    return BK_OK;
}

bk_err_t device_cloud_cs2_autostart(void)
{
#if defined(CONFIG_CS2_P2P_SERVER) && (CONFIG_CS2_P2P_SERVER) && \
    defined(CONFIG_INTEGRATION_DOORBELL) && (CONFIG_INTEGRATION_DOORBELL)
    device_cloud_cs2_credentials_t creds;
    uint8_t service = DOORBELL_SERVICE_NONE;
    bool transport_saved = false;
    bk_err_t ret;

    /* Never race an in-flight (re)provisioning: the credentials in flash still
     * belong to the previous binding until the new bindingResult is saved. */
    if (device_cloud_is_provisioning()) {
        return BK_ERR_STATE;
    }

    /* Only use the credentials cached by device_cloud_load_profile_from_flash():
     * this runs from a small worker and must not decrypt flash on every GOT_IP.
     * A registered device always loads its profile before starting Wi-Fi. */
    if (device_cloud_cs2_snapshot(&creds) != BK_OK) {
        return BK_ERR_NOT_FOUND;
    }

    /* Read under the transport lock: a concurrent delete+rewrite would
     * otherwise expose a transient empty value and trigger a wrong migration. */
    if (doorbell_get_transport_service(&service) == BK_OK) {
        if (service == DOORBELL_SERVICE_P2P_CS2) {
            transport_saved = true;
        } else if (service == DOORBELL_SERVICE_LAN_TCP ||
                   service == DOORBELL_SERVICE_LAN_UDP) {
            /* The phone explicitly chose a LAN transport after a previous CS2
             * binding: respect it, even if an old CS2 key is still stored. */
            LOGI("explicit LAN transport saved, skip CS2 autostart\n");
            os_memset(&creds, 0, sizeof(creds));
            return BK_ERR_NOT_FOUND;
        }
        /* NONE or an unknown value: treat as a missing record and fall through
         * to the migration path below. */
    }

    if (!transport_saved) {
        /* A valid CS2 key can only come from a phone that selected CS2, so it
         * is safe to infer the transport for devices provisioned by an older
         * firmware that saved the key but never wrote db_ntwk_service_info. */
        LOGI("CS2 credentials present without saved transport, migrating\n");
        if (doorbell_set_transport_service(DOORBELL_SERVICE_P2P_CS2) != BK_OK) {
            LOGW("migrate CS2 transport record failed\n");
        }
    }

    ret = doorbell_start_p2p_cs2_service(creds.p2p_did,
                                         creds.p2p_api_license,
                                         creds.p2p_key,
                                         creds.p2p_init_string);
    if (ret != BK_OK) {
        LOGE("CS2 autostart request failed: %d\n", ret);
        os_memset(&creds, 0, sizeof(creds));
        return ret;
    }

    LOGI("CS2 listener auto-start requested (did=%s)\n", creds.p2p_did);
    os_memset(&creds, 0, sizeof(creds));
    return BK_OK;
#else
    return BK_ERR_NOT_SUPPORT;
#endif
}
