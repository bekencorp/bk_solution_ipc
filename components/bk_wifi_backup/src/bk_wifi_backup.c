/**
 * @file bk_wifi_backup.c
 * @brief Beken-native Wi-Fi backup network core.
 *
 * Design notes (transport-agnostic Wi-Fi backup/protect):
 *   - AP entry: ssid[33] + pwd[65] + hash[32]; hash is the lookup key used by
 *     the App so existing entries never need the plaintext password again.
 *   - Up to BK_WIFI_BACKUP_MAX entries, oldest evicted on overflow.
 *   - Persisted as one binary blob in easyflash key "bk_wifi_bk".
 *   - A worker thread serializes scan/switch; the Wi-Fi event callback only
 *     posts messages, so the SDK event task is never blocked.
 *   - Switch FSM: save old config -> stop STA -> set target -> start -> wait
 *     for GOT_IP -> success, or restore old config on timeout.
 */
#include <common/bk_include.h>
#include <common/bk_err.h>
#include <common/bk_kernel_err.h>
#include <components/log.h>
#include <components/event.h>
#include <components/system.h>
#include <components/bk_platform.h>
#include <modules/wifi.h>
#include <modules/wifi_types.h>
#include <os/mem.h>
#include <os/os.h>
#include <os/str.h>

#include "bk_wifi_backup.h"

#if defined(CONFIG_EASY_FLASH_V4) && (CONFIG_EASY_FLASH_V4)
#include "bk_ef.h"
#endif

#if defined(CONFIG_PSA_MBEDTLS) && (CONFIG_PSA_MBEDTLS)
#include "mbedtls/sha256.h"
#include "mbedtls/gcm.h"
#endif

#if defined(CONFIG_GET_UID_ENABLE) && (CONFIG_GET_UID_ENABLE)
#include <components/bk_uid.h>
#endif

#define TAG "wifi-bk"

#define BK_WIFI_BACKUP_KV_KEY          "bk_wifi_bk"
#define BK_WIFI_BACKUP_STORE_MAGIC     0x57424B50u /* "WBKP" */
#define BK_WIFI_BACKUP_STORE_VERSION   1

#define BK_WIFI_BACKUP_THREAD_PRIO     5
#define BK_WIFI_BACKUP_THREAD_STACK    6144
#define BK_WIFI_BACKUP_QUEUE_LEN       4
#define BK_WIFI_BACKUP_SWITCH_TIMEOUT  20000 /* ms */
#define BK_WIFI_BACKUP_SWITCH_POLL     500   /* ms */
#define BK_WIFI_BACKUP_ROLLBACK_WAIT   5000  /* ms */
/* Re-evaluate the backup list after a failed switch/rollback. The first
 * failover after a disconnect is immediate; this cooldown only throttles
 * repeated attempts when both the primary and backup networks are unavailable.
 * Default matches a few STA retry cycles and can be tuned via Kconfig. */
#ifndef CONFIG_BK_WIFI_BACKUP_AUTO_COOLDOWN_MS
#define CONFIG_BK_WIFI_BACKUP_AUTO_COOLDOWN_MS 10000
#endif
#define BK_WIFI_BACKUP_AUTO_COOLDOWN   CONFIG_BK_WIFI_BACKUP_AUTO_COOLDOWN_MS
/* Bounds a factory reset that races an in-flight switch (20 s + 5 s rollback). */
#define BK_WIFI_BACKUP_CLEAR_LOCK_TIMEOUT 30000 /* ms */

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t count;
    bk_wifi_backup_ap_t aps[BK_WIFI_BACKUP_MAX];
} bk_wifi_backup_store_t;

#define BK_WIFI_BACKUP_BLOB_MAGIC   0x57424B45u /* "WBKE" */
#define BK_WIFI_BACKUP_BLOB_VERSION 1

/*
 * Encrypted-at-rest envelope. The plaintext store is encrypted with
 * AES-256-GCM; the key is derived from the chip UID (OTP), so a flash dump
 * alone does not reveal the saved Wi-Fi passwords.
 */
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t cipher_len;
    uint8_t iv[12];
    uint8_t tag[16];
    uint8_t cipher[sizeof(bk_wifi_backup_store_t)];
} bk_wifi_backup_blob_t;

typedef enum {
    BK_WIFI_BACKUP_MSG_DISCONNECTED = 1,
    BK_WIFI_BACKUP_MSG_SCAN_DONE,
    BK_WIFI_BACKUP_MSG_AUTO_SCAN,
    BK_WIFI_BACKUP_MSG_EXIT,
} bk_wifi_backup_msg_type_t;

typedef struct {
    uint32_t type;
} bk_wifi_backup_msg_t;

static bk_wifi_backup_ap_t s_aps[BK_WIFI_BACKUP_MAX];
static uint8_t s_count;
static bool s_inited;
static volatile bool s_switching;
static volatile bool s_scan_pending;
static volatile bool s_auto_enabled = true;
static volatile bool s_stop_requested;
static volatile uint32_t s_last_auto_ms;
/* Device-unique secret used to derive entry hashes. It never leaves the device;
 * the App only ever sees the resulting hash. */
static char s_secret[65] = "BK7259";

static beken_mutex_t s_lock;
static beken_mutex_t s_switch_lock;
/* Serializes the snapshot + AES-GCM + EasyFlash write. Two saves must not
 * complete out of order, otherwise an older snapshot can win. */
static beken_mutex_t s_save_lock;
static beken_queue_t s_queue;
static beken_thread_t s_thread;
static bk_wifi_backup_event_cb_t s_event_cb;
static void *s_event_user;
static bk_wifi_backup_switch_success_cb_t s_switch_success_cb;
static void *s_switch_success_user;

#define WIFI_BK_LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define WIFI_BK_LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define WIFI_BK_LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

static void wifi_bk_notify(bk_wifi_backup_event_t evt)
{
    if (s_event_cb) {
        s_event_cb(evt, s_event_user);
    }
}

static void wifi_bk_notify_switch_success(const char *ssid, const char *pwd)
{
    bk_wifi_backup_switch_success_cb_t cb =
        __atomic_load_n(&s_switch_success_cb, __ATOMIC_ACQUIRE);
    void *user = __atomic_load_n(&s_switch_success_user, __ATOMIC_ACQUIRE);

    if (cb != NULL) {
        cb(ssid, pwd, user);
    }
}

static void wifi_bk_lock(void)
{
    rtos_lock_mutex(&s_lock);
}

static void wifi_bk_unlock(void)
{
    rtos_unlock_mutex(&s_lock);
}

static int wifi_bk_find_hash_locked(const uint8_t hash[32])
{
    int i;

    for (i = 0; i < s_count; i++) {
        if (os_memcmp(s_aps[i].hash, hash, 32) == 0) {
            return i;
        }
    }
    return -1;
}

static void wifi_bk_remove_at_locked(int idx)
{
    int i;

    if (idx < 0 || idx >= s_count) {
        return;
    }
    for (i = idx; i < s_count - 1; i++) {
        s_aps[i] = s_aps[i + 1];
    }
    os_memset(&s_aps[s_count - 1], 0, sizeof(s_aps[0]));
    s_count--;
}

static bk_err_t wifi_bk_hash_internal(const char *ssid, const char *pwd, uint8_t out[32])
{
    if (ssid == NULL || pwd == NULL || out == NULL) {
        return BK_ERR_NULL_PARAM;
    }

#if defined(CONFIG_PSA_MBEDTLS) && (CONFIG_PSA_MBEDTLS)
    {
        mbedtls_sha256_context ctx;
        int ret;

        mbedtls_sha256_init(&ctx);
        ret = mbedtls_sha256_starts(&ctx, 0);
        if (ret == 0) {
            ret = mbedtls_sha256_update(&ctx, (const unsigned char *)s_secret, os_strlen(s_secret));
        }
        if (ret == 0) {
            ret = mbedtls_sha256_update(&ctx, (const unsigned char *)ssid, os_strlen(ssid));
        }
        if (ret == 0) {
            ret = mbedtls_sha256_update(&ctx, (const unsigned char *)pwd, os_strlen(pwd));
        }
        if (ret == 0) {
            ret = mbedtls_sha256_finish(&ctx, out);
        }
        mbedtls_sha256_free(&ctx);
        if (ret != 0) {
            WIFI_BK_LOGE("sha256 failed: %d\n", ret);
            return BK_FAIL;
        }
    }
#else
    WIFI_BK_LOGE("BK_WIFI_BACKUP requires CONFIG_PSA_MBEDTLS\n");
    os_memset(out, 0, 32);
    return BK_FAIL;
#endif

    return BK_OK;
}

static bool wifi_bk_valid_pair(const char *ssid, const char *pwd)
{
    size_t ssid_len;
    size_t pwd_len;

    if (ssid == NULL || pwd == NULL) {
        return false;
    }
    ssid_len = os_strlen(ssid);
    pwd_len = os_strlen(pwd);
    if (ssid_len == 0 || ssid_len > 32 || pwd_len > 64) {
        return false;
    }
    return true;
}

static bk_err_t wifi_bk_make_secret(void)
{
    uint8_t id[32];
    uint8_t mac[6] = {0};
    int i;

    os_memset(id, 0, sizeof(id));
#if defined(CONFIG_GET_UID_ENABLE) && (CONFIG_GET_UID_ENABLE)
    if (bk_uid_get_data(id) == BK_OK) {
        for (i = 0; i < 32; i++) {
            os_snprintf(&s_secret[i * 2], 3, "%02x", id[i]);
        }
        s_secret[64] = '\0';
        WIFI_BK_LOGI("hash secret source: chip UID\n");
        return BK_OK;
    }
#endif

    if (bk_get_mac(mac, MAC_TYPE_BASE) == BK_OK) {
        os_snprintf(s_secret, sizeof(s_secret), "%02X%02X%02X%02X%02X%02X",
                    mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        WIFI_BK_LOGW("UID unavailable, hash secret source: base MAC\n");
        return BK_OK;
    }

    /* A shared fallback secret would make the stored hashes/key derivable on
     * every device of this model. Refuse to enable the feature instead. */
    os_memset(s_secret, 0, sizeof(s_secret));
    WIFI_BK_LOGE("no device-unique ID available, wifi backup disabled\n");
    return BK_FAIL;
}

static void wifi_bk_storage_key(uint8_t key[32])
{
    uint8_t uid[32];
    static const char salt[] = "bk_wifi_backup_storage_v1";
    mbedtls_sha256_context ctx;

    os_memset(uid, 0, sizeof(uid));
#if defined(CONFIG_GET_UID_ENABLE) && (CONFIG_GET_UID_ENABLE)
    if (bk_uid_get_data(uid) != BK_OK) {
        size_t n = os_strlen(s_secret);

        WIFI_BK_LOGW("UID unavailable, fall back to device-derived storage key\n");
        if (n > sizeof(uid)) {
            n = sizeof(uid);
        }
        os_memcpy(uid, s_secret, n);
    }
#else
    {
        size_t n = os_strlen(s_secret);

        if (n > sizeof(uid)) {
            n = sizeof(uid);
        }
        os_memcpy(uid, s_secret, n);
    }
#endif

    mbedtls_sha256_init(&ctx);
    (void)mbedtls_sha256_starts(&ctx, 0);
    (void)mbedtls_sha256_update(&ctx, uid, sizeof(uid));
    (void)mbedtls_sha256_update(&ctx, (const unsigned char *)salt, sizeof(salt) - 1);
    (void)mbedtls_sha256_finish(&ctx, key);
    mbedtls_sha256_free(&ctx);
}

static void wifi_bk_load(void)
{
#if defined(CONFIG_EASY_FLASH_V4) && (CONFIG_EASY_FLASH_V4)
    bk_wifi_backup_blob_t blob;
    bk_wifi_backup_store_t store;
    mbedtls_gcm_context gcm;
    uint8_t key[32];
    int ret;
    int i;

    os_memset(&blob, 0, sizeof(blob));
    os_memset(&store, 0, sizeof(store));
    os_memset(key, 0, sizeof(key));

    ret = bk_get_env_enhance(BK_WIFI_BACKUP_KV_KEY, &blob, sizeof(blob));
    if (ret <= 0) {
        WIFI_BK_LOGI("no saved backup list\n");
        goto out;
    }
    if (blob.magic != BK_WIFI_BACKUP_BLOB_MAGIC ||
        blob.version != BK_WIFI_BACKUP_BLOB_VERSION ||
        blob.cipher_len != sizeof(store)) {
        WIFI_BK_LOGW("invalid/unsupported backup store, ignore\n");
        goto out;
    }

    wifi_bk_storage_key(key);
    mbedtls_gcm_init(&gcm);
    ret = mbedtls_gcm_setkey(&gcm, MBEDTLS_CIPHER_ID_AES, key, 256);
    if (ret == 0) {
        ret = mbedtls_gcm_auth_decrypt(&gcm, blob.cipher_len, blob.iv, sizeof(blob.iv),
                                       NULL, 0, blob.tag, sizeof(blob.tag),
                                       blob.cipher, (unsigned char *)&store);
    }
    mbedtls_gcm_free(&gcm);
    if (ret != 0) {
        WIFI_BK_LOGE("backup store decrypt/auth failed: %d\n", ret);
        goto out;
    }

    if (store.magic != BK_WIFI_BACKUP_STORE_MAGIC ||
        store.version != BK_WIFI_BACKUP_STORE_VERSION ||
        store.count > BK_WIFI_BACKUP_MAX) {
        WIFI_BK_LOGW("invalid backup store, ignore\n");
        goto out;
    }

    wifi_bk_lock();
    os_memset(s_aps, 0, sizeof(s_aps));
    s_count = store.count;
    for (i = 0; i < s_count; i++) {
        s_aps[i] = store.aps[i];
        s_aps[i].ssid[sizeof(s_aps[i].ssid) - 1] = '\0';
        s_aps[i].pwd[sizeof(s_aps[i].pwd) - 1] = '\0';
        /* Recompute the hash: a device secret change invalidates old hashes. */
        (void)wifi_bk_hash_internal(s_aps[i].ssid, s_aps[i].pwd, s_aps[i].hash);
    }
    wifi_bk_unlock();

    WIFI_BK_LOGI("loaded %d backup AP(s)\n", s_count);

out:
    /* The decrypted store and the derived key must not stay on the stack. */
    os_memset(key, 0, sizeof(key));
    os_memset(&store, 0, sizeof(store));
    os_memset(&blob, 0, sizeof(blob));
#else
    WIFI_BK_LOGW("EASY_FLASH_V4 disabled, backup list is RAM-only\n");
#endif
}

static bk_err_t wifi_bk_save(void)
{
    bk_err_t result = BK_OK;

    /* Serialize the whole snapshot + encrypt + flash-write sequence. Without
     * this, two saves can complete out of order and an older snapshot wins. */
    rtos_lock_mutex(&s_save_lock);

#if defined(CONFIG_EASY_FLASH_V4) && (CONFIG_EASY_FLASH_V4)
    bk_wifi_backup_store_t store;
    bk_wifi_backup_blob_t blob;
    mbedtls_gcm_context gcm;
    uint8_t key[32];
    int ret;

    do {
        /* Snapshot under s_lock after taking s_save_lock, so the last writer
         * always persists the newest state. */
        wifi_bk_lock();
        os_memset(&store, 0, sizeof(store));
        store.magic = BK_WIFI_BACKUP_STORE_MAGIC;
        store.version = BK_WIFI_BACKUP_STORE_VERSION;
        store.count = s_count;
        os_memcpy(store.aps, s_aps, sizeof(s_aps));
        wifi_bk_unlock();

        if (store.count == 0) {
            /* Deleting the key is cheaper than writing an empty encrypted blob
             * and prevents a factory reset from re-creating the entry. */
            ret = bk_set_env_enhance(BK_WIFI_BACKUP_KV_KEY, NULL, 0);
            if (ret != BK_OK && ret != EF_ENV_NAME_ERR) {
                WIFI_BK_LOGE("erase backup list failed: %d\n", ret);
                result = BK_FAIL;
            }
            break;
        }

        os_memset(&blob, 0, sizeof(blob));

        /* GCM requires a unique IV per key. Use the hardware RNG for the full
         * 96-bit IV; never place key material in the plaintext IV. */
        if (bk_fill_rand(blob.iv, sizeof(blob.iv)) != 0) {
            WIFI_BK_LOGE("generate IV failed\n");
            result = BK_FAIL;
            break;
        }

        wifi_bk_storage_key(key);
        blob.magic = BK_WIFI_BACKUP_BLOB_MAGIC;
        blob.version = BK_WIFI_BACKUP_BLOB_VERSION;
        blob.cipher_len = sizeof(store);

        mbedtls_gcm_init(&gcm);
        ret = mbedtls_gcm_setkey(&gcm, MBEDTLS_CIPHER_ID_AES, key, 256);
        if (ret == 0) {
            ret = mbedtls_gcm_crypt_and_tag(&gcm, MBEDTLS_GCM_ENCRYPT, sizeof(store),
                                            blob.iv, sizeof(blob.iv), NULL, 0,
                                            (const unsigned char *)&store,
                                            blob.cipher, sizeof(blob.tag), blob.tag);
        }
        mbedtls_gcm_free(&gcm);
        os_memset(key, 0, sizeof(key));
        if (ret != 0) {
            WIFI_BK_LOGE("backup store encrypt failed: %d\n", ret);
            result = BK_FAIL;
            break;
        }

        ret = bk_set_env_enhance(BK_WIFI_BACKUP_KV_KEY, &blob, sizeof(blob));
        if (ret != BK_OK) {
            WIFI_BK_LOGE("save backup list failed: %d\n", ret);
            result = BK_FAIL;
        }
    } while (0);

    /* The snapshot holds plaintext passwords. */
    os_memset(&store, 0, sizeof(store));
#endif

    rtos_unlock_mutex(&s_save_lock);
    return result;
}

/* Add or refresh an entry without taking s_switch_lock and without saving.
 * Callers that need serialization against a switch must hold s_switch_lock. */
static bk_err_t wifi_bk_add_ap_locked(const char *ssid, const char *pwd)
{
    uint8_t hash[32];
    int idx;

    if (!wifi_bk_valid_pair(ssid, pwd)) {
        return BK_FAIL;
    }
    if (wifi_bk_hash_internal(ssid, pwd, hash) != BK_OK) {
        return BK_FAIL;
    }

    wifi_bk_lock();
    idx = wifi_bk_find_hash_locked(hash);
    if (idx >= 0) {
        os_strncpy(s_aps[idx].ssid, ssid, sizeof(s_aps[idx].ssid) - 1);
        os_strncpy(s_aps[idx].pwd, pwd, sizeof(s_aps[idx].pwd) - 1);
        os_memcpy(s_aps[idx].hash, hash, sizeof(hash));
        wifi_bk_unlock();
        return BK_OK;
    }

    if (s_count >= BK_WIFI_BACKUP_MAX) {
        WIFI_BK_LOGI("backup list full, evict %s\n", s_aps[0].ssid);
        wifi_bk_remove_at_locked(0);
    }

    os_memset(&s_aps[s_count], 0, sizeof(s_aps[s_count]));
    os_strncpy(s_aps[s_count].ssid, ssid, sizeof(s_aps[s_count].ssid) - 1);
    os_strncpy(s_aps[s_count].pwd, pwd, sizeof(s_aps[s_count].pwd) - 1);
    os_memcpy(s_aps[s_count].hash, hash, sizeof(hash));
    s_count++;
    wifi_bk_unlock();
    return BK_OK;
}

/* Caller holds s_switch_lock and has set s_switching. Returns BK_OK when the
 * target is connected (including the "already connected" case). */
static bk_err_t wifi_bk_do_switch_hash_locked(const uint8_t hash[32],
                                              bool *performed,
                                              bool *attempted)
{
    bk_wifi_backup_ap_t target;
    wifi_sta_config_t old_cfg;
    wifi_sta_config_t new_cfg;
    wifi_link_status_t status;
    bool have_old = false;
    bool ok = false;
    bool already = false;
    bool external_change = false;
    uint32_t elapsed;
    int idx;
    bk_err_t result = BK_FAIL;

    wifi_bk_lock();
    idx = wifi_bk_find_hash_locked(hash);
    if (idx < 0) {
        wifi_bk_unlock();
        WIFI_BK_LOGW("switch: hash not found\n");
        result = BK_ERR_NOT_FOUND;
        goto cleanup;
    }
    target = s_aps[idx];
    wifi_bk_unlock();

    /* If the STA is already associated with the target and the running password
     * matches, do not bounce the link just to select the same network. */
    os_memset(&status, 0, sizeof(status));
    if (bk_wifi_sta_get_link_status(&status) == BK_OK &&
        status.state == WIFI_LINKSTATE_STA_GOT_IP &&
        os_strcmp(status.ssid, target.ssid) == 0 &&
        os_strcmp(status.password, target.pwd) == 0) {
        already = true;
        ok = true;
    }

    if (!already) {
        os_memset(&old_cfg, 0, sizeof(old_cfg));
        os_memset(&new_cfg, 0, sizeof(new_cfg));
        if (bk_wifi_sta_get_config(&old_cfg) == BK_OK && old_cfg.ssid[0] != '\0') {
            have_old = true;
        }

        os_strncpy(new_cfg.ssid, target.ssid, sizeof(new_cfg.ssid) - 1);
        os_strncpy(new_cfg.password, target.pwd, sizeof(new_cfg.password) - 1);
        new_cfg.security = WIFI_SECURITY_AUTO;

        WIFI_BK_LOGI("switch to %s (old=%s)\n", target.ssid, have_old ? old_cfg.ssid : "<none>");
        if (attempted != NULL) {
            *attempted = true;
        }
        wifi_bk_notify(BK_WIFI_BACKUP_EVT_SWITCH_START);

        (void)bk_wifi_sta_stop();
        if (bk_wifi_sta_set_config(&new_cfg) != BK_OK) {
            WIFI_BK_LOGE("set target config failed\n");
            goto rollback;
        }
        if (bk_wifi_sta_start() != BK_OK) {
            WIFI_BK_LOGE("start target failed\n");
            goto rollback;
        }

        for (elapsed = 0; elapsed < BK_WIFI_BACKUP_SWITCH_TIMEOUT; elapsed += BK_WIFI_BACKUP_SWITCH_POLL) {
            if (s_stop_requested) {
                break;
            }
            os_memset(&status, 0, sizeof(status));
            rtos_delay_milliseconds(BK_WIFI_BACKUP_SWITCH_POLL);
            if (bk_wifi_sta_get_link_status(&status) == BK_OK &&
                status.state == WIFI_LINKSTATE_STA_GOT_IP &&
                os_strcmp(status.ssid, target.ssid) == 0) {
                ok = true;
                break;
            }
        }
    }

    if (ok) {
        s_last_auto_ms = rtos_get_time();
        if (already) {
            WIFI_BK_LOGI("already connected to %s, nothing to do\n", target.ssid);
            /* It is the current network now, so it must not stay in the backup
             * list. Keep the "switch" and "switchNew" paths consistent. */
            wifi_bk_lock();
            idx = wifi_bk_find_hash_locked(target.hash);
            if (idx >= 0) {
                wifi_bk_remove_at_locked(idx);
                wifi_bk_unlock();
                (void)wifi_bk_save();
            } else {
                wifi_bk_unlock();
            }
            if (performed != NULL) {
                *performed = false;
            }
            result = BK_OK;
            goto cleanup;
        }

        WIFI_BK_LOGI("switch to %s success\n", target.ssid);

        /* Switch semantics: after a successful switch the network we left
         * becomes a backup entry, and the new current network is dropped from
         * the backup list. Do this while s_switch_lock is held so an RPC
         * add/del/set cannot interleave with the switch bookkeeping. */
        wifi_bk_lock();
        idx = wifi_bk_find_hash_locked(target.hash);
        if (idx >= 0) {
            wifi_bk_remove_at_locked(idx);
        }
        wifi_bk_unlock();

        if (have_old && old_cfg.ssid[0] != '\0' &&
            os_strcmp(old_cfg.ssid, target.ssid) != 0) {
            (void)wifi_bk_add_ap_locked(old_cfg.ssid, old_cfg.password);
        }
        (void)wifi_bk_save();

        /* Persisting the new active network is the solution's job. Do it while
         * the switch is still owned: a late WIFI_LOST handled in this window
         * must see s_switching=true and defer to the new network instead of
         * reprogramming the old profile. The callback must not call back into
         * bk_wifi_backup(). */
        wifi_bk_notify_switch_success(target.ssid, target.pwd);
        if (performed != NULL) {
            *performed = true;
        }
        result = BK_OK;
        goto cleanup;
    }

rollback:
    WIFI_BK_LOGE("switch to %s failed, rollback\n", target.ssid);
    s_last_auto_ms = rtos_get_time();

    /* Provisioning or another manager may have changed the STA config while the
     * switch was pending. In that case do not force the old network back. */
    os_memset(&new_cfg, 0, sizeof(new_cfg));
    if (have_old && bk_wifi_sta_get_config(&new_cfg) == BK_OK &&
        new_cfg.ssid[0] != '\0' &&
        os_strcmp(new_cfg.ssid, target.ssid) != 0 &&
        os_strcmp(new_cfg.ssid, old_cfg.ssid) != 0) {
        external_change = true;
        WIFI_BK_LOGW("STA config changed to %s externally, skip rollback\n", new_cfg.ssid);
    }

    if (have_old && !external_change) {
        (void)bk_wifi_sta_stop();
        (void)bk_wifi_sta_set_config(&old_cfg);
        (void)bk_wifi_sta_start();
        for (elapsed = 0; elapsed < BK_WIFI_BACKUP_ROLLBACK_WAIT; elapsed += BK_WIFI_BACKUP_SWITCH_POLL) {
            if (s_stop_requested) {
                break;
            }
            os_memset(&status, 0, sizeof(status));
            rtos_delay_milliseconds(BK_WIFI_BACKUP_SWITCH_POLL);
            if (bk_wifi_sta_get_link_status(&status) == BK_OK &&
                status.state == WIFI_LINKSTATE_STA_GOT_IP) {
                break;
            }
        }
    }

cleanup:
    /* target/old_cfg/new_cfg contain plaintext Wi-Fi passwords. */
    os_memset(&status, 0, sizeof(status));
    os_memset(&target, 0, sizeof(target));
    os_memset(&old_cfg, 0, sizeof(old_cfg));
    os_memset(&new_cfg, 0, sizeof(new_cfg));
    return result;
}

static bk_err_t wifi_bk_do_switch_hash(const uint8_t hash[32])
{
    bk_err_t ret;
    bool performed = false;
    bool attempted = false;

    if (hash == NULL) {
        return BK_ERR_NULL_PARAM;
    }
    if (rtos_lock_mutex_timeout(&s_switch_lock, 0) != BK_OK) {
        WIFI_BK_LOGW("switch already in progress\n");
        return BK_ERR_BUSY;
    }
    if (__atomic_load_n(&s_switching, __ATOMIC_ACQUIRE)) {
        rtos_unlock_mutex(&s_switch_lock);
        WIFI_BK_LOGW("switch already in progress\n");
        return BK_ERR_BUSY;
    }
    __atomic_store_n(&s_switching, true, __ATOMIC_RELEASE);

    ret = wifi_bk_do_switch_hash_locked(hash, &performed, &attempted);

    __atomic_store_n(&s_switching, false, __ATOMIC_RELEASE);
    rtos_unlock_mutex(&s_switch_lock);

    if (ret == BK_OK) {
        if (performed) {
            wifi_bk_notify(BK_WIFI_BACKUP_EVT_SWITCH_SUCCESS);
        }
    } else if (attempted) {
        wifi_bk_notify(BK_WIFI_BACKUP_EVT_SWITCH_FAILED);
    }
    return ret;
}

static void wifi_bk_process_scan(void)
{
    wifi_scan_result_t result;
    uint8_t best_hash[32];
    bool have_best = false;
    int best = -1;
    int best_rssi = -128;
    int i;
    int j;

    os_memset(&result, 0, sizeof(result));
    if (bk_wifi_scan_get_result(&result) != BK_OK) {
        WIFI_BK_LOGE("get scan result failed\n");
        return;
    }

    wifi_bk_lock();
    for (i = 0; i < s_count; i++) {
        for (j = 0; j < result.ap_num; j++) {
            if (os_strcmp(s_aps[i].ssid, result.aps[j].ssid) == 0 &&
                result.aps[j].rssi > best_rssi) {
                best = i;
                best_rssi = result.aps[j].rssi;
            }
        }
    }
    if (best >= 0) {
        os_memcpy(best_hash, s_aps[best].hash, sizeof(best_hash));
        have_best = true;
    }
    wifi_bk_unlock();

    WIFI_BK_LOGI("scan done: %d AP(s), best backup=%d rssi=%d\n",
                 result.ap_num, best, best_rssi);
    bk_wifi_scan_free_result(&result);

    if (have_best) {
        wifi_link_status_t status;

        /* The link may have recovered (or provisioning may have connected a new
         * network) while the scan was running. Do not tear down a working link. */
        os_memset(&status, 0, sizeof(status));
        if (bk_wifi_sta_get_link_status(&status) == BK_OK &&
            (status.state == WIFI_LINKSTATE_STA_CONNECTED ||
             status.state == WIFI_LINKSTATE_STA_GOT_IP)) {
            WIFI_BK_LOGI("link recovered on %s, skip backup switch\n", status.ssid);
            return;
        }
        (void)wifi_bk_do_switch_hash(best_hash);
    } else {
        WIFI_BK_LOGW("no backup AP found in scan result\n");
    }
}

static void wifi_bk_post(uint32_t type)
{
    bk_wifi_backup_msg_t msg;
    bk_err_t ret;

    if (!s_inited || s_queue == NULL) {
        return;
    }

    msg.type = type;
    ret = rtos_push_to_queue(&s_queue, &msg, BEKEN_NO_WAIT);
    if (ret != kNoErr) {
        WIFI_BK_LOGW("queue push failed: %d\n", ret);
    }
}

static void wifi_bk_thread(beken_thread_arg_t arg)
{
    bk_wifi_backup_msg_t msg;

    (void)arg;
    for (;;) {
        if (rtos_pop_from_queue(&s_queue, &msg, BEKEN_WAIT_FOREVER) != kNoErr) {
            continue;
        }

        switch (msg.type) {
        case BK_WIFI_BACKUP_MSG_EXIT:
            goto exit_thread;

        case BK_WIFI_BACKUP_MSG_DISCONNECTED:
            if (!s_auto_enabled || s_count == 0 ||
                __atomic_load_n(&s_switching, __ATOMIC_ACQUIRE)) {
                break;
            }
            if ((rtos_get_time() - s_last_auto_ms) < BK_WIFI_BACKUP_AUTO_COOLDOWN) {
                break;
            }
            s_last_auto_ms = rtos_get_time();
            s_scan_pending = true;
            if (bk_wifi_scan_start(NULL) != BK_OK) {
                s_scan_pending = false;
                WIFI_BK_LOGW("auto scan start failed\n");
            }
            break;

        case BK_WIFI_BACKUP_MSG_SCAN_DONE:
            if (s_scan_pending) {
                s_scan_pending = false;
                wifi_bk_process_scan();
            }
            break;

        case BK_WIFI_BACKUP_MSG_AUTO_SCAN:
            if (s_count > 0 &&
                !__atomic_load_n(&s_switching, __ATOMIC_ACQUIRE)) {
                s_scan_pending = true;
                if (bk_wifi_scan_start(NULL) != BK_OK) {
                    s_scan_pending = false;
                    WIFI_BK_LOGW("manual scan start failed\n");
                }
            }
            break;

        default:
            break;
        }
    }

exit_thread:
    WIFI_BK_LOGI("worker exit\n");
    rtos_delete_thread(NULL);
}

static bk_err_t wifi_bk_wifi_event_cb(void *arg, event_module_t event_module, int event_id, void *event_data)
{
    (void)arg;
    (void)event_module;
    (void)event_data;

    switch (event_id) {
    case EVENT_WIFI_STA_CONNECTED:
        /* Nothing to do: auto-switch is driven by disconnects. */
        break;
    case EVENT_WIFI_STA_DISCONNECTED:
        wifi_bk_post(BK_WIFI_BACKUP_MSG_DISCONNECTED);
        break;
    case EVENT_WIFI_SCAN_DONE:
        wifi_bk_post(BK_WIFI_BACKUP_MSG_SCAN_DONE);
        break;
    default:
        break;
    }
    return BK_OK;
}

bk_err_t bk_wifi_backup_init(void)
{
    bk_err_t ret;

    if (s_inited) {
        return BK_OK;
    }

    os_memset(s_aps, 0, sizeof(s_aps));
    s_count = 0;
    __atomic_store_n(&s_switching, false, __ATOMIC_RELEASE);
    s_scan_pending = false;
    s_stop_requested = false;
    s_last_auto_ms = 0;

    ret = wifi_bk_make_secret();
    if (ret != BK_OK) {
        return ret;
    }

    ret = rtos_init_mutex(&s_lock);
    if (ret != BK_OK) {
        WIFI_BK_LOGE("init list mutex failed: %d\n", ret);
        return ret;
    }
    ret = rtos_init_mutex(&s_switch_lock);
    if (ret != BK_OK) {
        WIFI_BK_LOGE("init switch mutex failed: %d\n", ret);
        rtos_deinit_mutex(&s_lock);
        return ret;
    }
    ret = rtos_init_mutex(&s_save_lock);
    if (ret != BK_OK) {
        WIFI_BK_LOGE("init save mutex failed: %d\n", ret);
        rtos_deinit_mutex(&s_switch_lock);
        rtos_deinit_mutex(&s_lock);
        return ret;
    }

    wifi_bk_load();

    ret = rtos_init_queue(&s_queue, "wifi_bk_q", sizeof(bk_wifi_backup_msg_t), BK_WIFI_BACKUP_QUEUE_LEN);
    if (ret != BK_OK) {
        WIFI_BK_LOGE("init queue failed: %d\n", ret);
        goto err_queue;
    }

    ret = rtos_create_thread(&s_thread, BK_WIFI_BACKUP_THREAD_PRIO, "wifi_bk",
                             wifi_bk_thread, BK_WIFI_BACKUP_THREAD_STACK, NULL);
    if (ret != BK_OK) {
        WIFI_BK_LOGE("create thread failed: %d\n", ret);
        goto err_thread;
    }

    s_inited = true;

    ret = bk_event_register_cb(EVENT_MOD_WIFI, EVENT_WIFI_STA_CONNECTED, wifi_bk_wifi_event_cb, NULL);
    if (ret != BK_OK) {
        WIFI_BK_LOGW("register STA_CONNECTED event failed: %d\n", ret);
    }
    ret = bk_event_register_cb(EVENT_MOD_WIFI, EVENT_WIFI_STA_DISCONNECTED, wifi_bk_wifi_event_cb, NULL);
    if (ret != BK_OK) {
        WIFI_BK_LOGW("register STA_DISCONNECTED event failed: %d\n", ret);
    }
    ret = bk_event_register_cb(EVENT_MOD_WIFI, EVENT_WIFI_SCAN_DONE, wifi_bk_wifi_event_cb, NULL);
    if (ret != BK_OK) {
        WIFI_BK_LOGW("register SCAN_DONE event failed: %d\n", ret);
    }

#if defined(CONFIG_BK_WIFI_BACKUP_CLI) && (CONFIG_BK_WIFI_BACKUP_CLI)
    if (bk_wifi_backup_cli_init() != BK_OK) {
        WIFI_BK_LOGW("CLI registration failed\n");
    }
#endif

    WIFI_BK_LOGI("init done, %d backup AP(s)\n", s_count);
    return BK_OK;

err_thread:
    rtos_deinit_queue(&s_queue);
err_queue:
    rtos_deinit_mutex(&s_save_lock);
    rtos_deinit_mutex(&s_switch_lock);
    rtos_deinit_mutex(&s_lock);
    return ret;
}

bk_err_t bk_wifi_backup_deinit(void)
{
    bk_wifi_backup_msg_t msg;

    if (!s_inited) {
        return BK_OK;
    }

    s_inited = false;
    s_stop_requested = true;

    (void)bk_event_unregister_cb(EVENT_MOD_WIFI, EVENT_WIFI_STA_CONNECTED, wifi_bk_wifi_event_cb);
    (void)bk_event_unregister_cb(EVENT_MOD_WIFI, EVENT_WIFI_STA_DISCONNECTED, wifi_bk_wifi_event_cb);
    (void)bk_event_unregister_cb(EVENT_MOD_WIFI, EVENT_WIFI_SCAN_DONE, wifi_bk_wifi_event_cb);

    if (s_thread != NULL && s_queue != NULL) {
        os_memset(&msg, 0, sizeof(msg));
        msg.type = BK_WIFI_BACKUP_MSG_EXIT;
        if (rtos_push_to_queue(&s_queue, &msg, BEKEN_WAIT_FOREVER) != kNoErr) {
            /* Keep the queue/thread alive rather than freeing memory the worker
             * may still touch. This path only happens on RTOS corruption. */
            WIFI_BK_LOGE("failed to stop worker, resources kept\n");
            return BK_FAIL;
        }
        (void)rtos_thread_join(&s_thread);
        s_thread = NULL;
    }

    if (s_queue != NULL) {
        rtos_deinit_queue(&s_queue);
        s_queue = NULL;
    }
#if defined(CONFIG_BK_WIFI_BACKUP_CLI) && (CONFIG_BK_WIFI_BACKUP_CLI)
    (void)bk_wifi_backup_cli_deinit();
#endif
    /* Wait for an in-flight list mutation/save to release the module locks
     * before destroying them. Every save is taken under s_switch_lock; the
     * read-only APIs take s_lock, so drain that one as well. */
    rtos_lock_mutex(&s_switch_lock);
    rtos_unlock_mutex(&s_switch_lock);
    rtos_lock_mutex(&s_lock);
    rtos_unlock_mutex(&s_lock);
    rtos_deinit_mutex(&s_save_lock);
    rtos_deinit_mutex(&s_switch_lock);
    rtos_deinit_mutex(&s_lock);
    __atomic_store_n(&s_switch_success_cb, NULL, __ATOMIC_RELEASE);
    __atomic_store_n(&s_switch_success_user, NULL, __ATOMIC_RELEASE);
    s_stop_requested = false;
    return BK_OK;
}

int bk_wifi_backup_count(void)
{
    int count;

    if (!s_inited) {
        return 0;
    }

    wifi_bk_lock();
    count = s_count;
    wifi_bk_unlock();
    return count;
}

int bk_wifi_backup_list(bk_wifi_backup_ap_t *out, int max)
{
    int count;
    int i;

    if (!s_inited) {
        return BK_ERR_NOT_INIT;
    }
    if (out == NULL || max <= 0) {
        return BK_ERR_NULL_PARAM;
    }

    wifi_bk_lock();
    count = (s_count < max) ? s_count : max;
    for (i = 0; i < count; i++) {
        out[i] = s_aps[i];
    }
    wifi_bk_unlock();
    return count;
}

bk_err_t bk_wifi_backup_add(const char *ssid, const char *pwd)
{
    bk_err_t ret;

    if (!s_inited) {
        return BK_ERR_NOT_INIT;
    }

    /* Serialize with a switch and with other list mutations. A switch can own
     * the lock for up to 25 s, so fail fast instead of blocking the RPC worker. */
    if (rtos_lock_mutex_timeout(&s_switch_lock, 0) != BK_OK) {
        return BK_ERR_BUSY;
    }
    ret = wifi_bk_add_ap_locked(ssid, pwd);
    if (ret == BK_OK) {
        ret = wifi_bk_save();
    }
    rtos_unlock_mutex(&s_switch_lock);

    if (ret == BK_OK) {
        WIFI_BK_LOGI("added backup %s, count=%d\n", ssid, bk_wifi_backup_count());
    }
    return ret;
}

bk_err_t bk_wifi_backup_del(const uint8_t hash[32])
{
    int idx;
    int count;
    bk_err_t ret;

    if (!s_inited) {
        return BK_ERR_NOT_INIT;
    }
    if (hash == NULL) {
        return BK_ERR_NULL_PARAM;
    }

    if (rtos_lock_mutex_timeout(&s_switch_lock, 0) != BK_OK) {
        return BK_ERR_BUSY;
    }
    wifi_bk_lock();
    idx = wifi_bk_find_hash_locked(hash);
    if (idx < 0) {
        wifi_bk_unlock();
        rtos_unlock_mutex(&s_switch_lock);
        return BK_ERR_NOT_FOUND;
    }
    wifi_bk_remove_at_locked(idx);
    count = s_count;
    wifi_bk_unlock();

    ret = wifi_bk_save();
    rtos_unlock_mutex(&s_switch_lock);

    WIFI_BK_LOGI("deleted backup entry, count=%d\n", count);
    return ret;
}

bk_err_t bk_wifi_backup_clear(void)
{
    bk_err_t ret;

    if (!s_inited) {
        return BK_ERR_NOT_INIT;
    }

    /* Factory reset must not lose the race with an in-flight switch: wait for
     * it to finish and then wipe the list it may have just written. The wait is
     * bounded so a wedged driver cannot stop the reset task from rebooting. */
    if (rtos_lock_mutex_timeout(&s_switch_lock,
                                BK_WIFI_BACKUP_CLEAR_LOCK_TIMEOUT) != BK_OK) {
        WIFI_BK_LOGE("clear: switch lock timeout\n");
        return BK_ERR_BUSY;
    }
    wifi_bk_lock();
    os_memset(s_aps, 0, sizeof(s_aps));
    s_count = 0;
    wifi_bk_unlock();

    ret = wifi_bk_save();
    rtos_unlock_mutex(&s_switch_lock);

    WIFI_BK_LOGI("cleared backup list\n");
    return ret;
}

bk_err_t bk_wifi_backup_set_list(const bk_wifi_backup_ap_t *aps, int count)
{
    bk_wifi_backup_ap_t new_aps[BK_WIFI_BACKUP_MAX];
    bk_wifi_backup_ap_t old_aps[BK_WIFI_BACKUP_MAX];
    uint8_t hash[32];
    int old_count;
    int valid_count = 0;
    int i;
    int j;
    bk_err_t ret = BK_OK;

    if (!s_inited) {
        return BK_ERR_NOT_INIT;
    }
    if (aps == NULL || count < 0 || count > BK_WIFI_BACKUP_MAX) {
        return BK_ERR_PARAM;
    }

    os_memset(&new_aps, 0, sizeof(new_aps));
    os_memset(&old_aps, 0, sizeof(old_aps));

    for (i = 0; i < count; i++) {
        if (!wifi_bk_valid_pair(aps[i].ssid, aps[i].pwd)) {
            ret = BK_ERR_PARAM;
            goto out;
        }
        if (wifi_bk_hash_internal(aps[i].ssid, aps[i].pwd, hash) != BK_OK) {
            ret = BK_FAIL;
            goto out;
        }
        /* Drop duplicates instead of persisting the same AP twice. */
        for (j = 0; j < valid_count; j++) {
            if (os_memcmp(new_aps[j].hash, hash, sizeof(hash)) == 0) {
                break;
            }
        }
        if (j < valid_count) {
            continue;
        }

        os_strncpy(new_aps[valid_count].ssid, aps[i].ssid,
                   sizeof(new_aps[valid_count].ssid) - 1);
        os_strncpy(new_aps[valid_count].pwd, aps[i].pwd,
                   sizeof(new_aps[valid_count].pwd) - 1);
        os_memcpy(new_aps[valid_count].hash, hash, sizeof(hash));
        valid_count++;
    }

    if (rtos_lock_mutex_timeout(&s_switch_lock, 0) != BK_OK) {
        ret = BK_ERR_BUSY;
        goto out;
    }
    wifi_bk_lock();
    old_count = s_count;
    os_memcpy(old_aps, s_aps, sizeof(old_aps));
    os_memcpy(s_aps, new_aps, sizeof(new_aps));
    s_count = (uint8_t)valid_count;
    wifi_bk_unlock();

    ret = wifi_bk_save();
    if (ret != BK_OK) {
        /* Keep RAM consistent with the previous flash state. */
        wifi_bk_lock();
        os_memcpy(s_aps, old_aps, sizeof(old_aps));
        s_count = (uint8_t)old_count;
        wifi_bk_unlock();
        WIFI_BK_LOGE("set list save failed, restored %d entries\n", old_count);
    }
    rtos_unlock_mutex(&s_switch_lock);

out:
    os_memset(&hash, 0, sizeof(hash));
    os_memset(new_aps, 0, sizeof(new_aps));
    os_memset(old_aps, 0, sizeof(old_aps));
    return ret;
}

bool bk_wifi_backup_has_hash(const uint8_t hash[32])
{
    int idx;
    bool found = false;

    if (!s_inited || hash == NULL) {
        return false;
    }

    wifi_bk_lock();
    idx = wifi_bk_find_hash_locked(hash);
    found = idx >= 0;
    wifi_bk_unlock();
    return found;
}

bk_err_t bk_wifi_backup_get_by_hash(const uint8_t hash[32], bk_wifi_backup_ap_t *out)
{
    int idx;

    if (!s_inited) {
        return BK_ERR_NOT_INIT;
    }
    if (hash == NULL || out == NULL) {
        return BK_ERR_NULL_PARAM;
    }

    wifi_bk_lock();
    idx = wifi_bk_find_hash_locked(hash);
    if (idx < 0) {
        wifi_bk_unlock();
        return BK_ERR_NOT_FOUND;
    }
    *out = s_aps[idx];
    wifi_bk_unlock();
    return BK_OK;
}

bk_err_t bk_wifi_backup_hash(const char *ssid, const char *pwd, uint8_t out[32])
{
    if (!s_inited) {
        return BK_ERR_NOT_INIT;
    }
    return wifi_bk_hash_internal(ssid, pwd, out);
}

bk_err_t bk_wifi_backup_get_info(bk_wifi_backup_info_t *info)
{
    wifi_link_status_t status;
    wifi_sta_config_t cfg;
    const char *pwd = "";

    if (!s_inited) {
        return BK_ERR_NOT_INIT;
    }
    if (info == NULL) {
        return BK_ERR_NULL_PARAM;
    }

    os_memset(info, 0, sizeof(*info));
    os_memset(&status, 0, sizeof(status));

    if (bk_wifi_sta_get_link_status(&status) == BK_OK) {
        os_strncpy(info->ssid, status.ssid, sizeof(info->ssid) - 1);
        info->rssi = status.rssi;
        if (status.password[0] != '\0') {
            pwd = status.password;
        }
    }

    if (info->ssid[0] == '\0' || pwd[0] == '\0') {
        os_memset(&cfg, 0, sizeof(cfg));
        if (bk_wifi_sta_get_config(&cfg) == BK_OK) {
            if (info->ssid[0] == '\0') {
                os_strncpy(info->ssid, cfg.ssid, sizeof(info->ssid) - 1);
            }
            if (pwd[0] == '\0') {
                pwd = cfg.password;
            }
        }
    }

    if (info->ssid[0] != '\0') {
        (void)wifi_bk_hash_internal(info->ssid, pwd, info->hash);
    }

    info->network = 0;
    info->flags = 0;
    wifi_bk_lock();
    if (s_count > 0) {
        info->flags |= 0x01;
    }
    wifi_bk_unlock();
    if (__atomic_load_n(&s_switching, __ATOMIC_ACQUIRE)) {
        info->flags |= 0x02;
    }
    return BK_OK;
}

bk_err_t bk_wifi_backup_current_add(void)
{
    wifi_link_status_t status;
    wifi_sta_config_t cfg;
    const char *ssid = NULL;
    const char *pwd = "";

    if (!s_inited) {
        return BK_ERR_NOT_INIT;
    }

    os_memset(&status, 0, sizeof(status));
    if (bk_wifi_sta_get_link_status(&status) == BK_OK && status.ssid[0] != '\0') {
        ssid = status.ssid;
        if (status.password[0] != '\0') {
            pwd = status.password;
        }
    }

    if (ssid == NULL) {
        os_memset(&cfg, 0, sizeof(cfg));
        if (bk_wifi_sta_get_config(&cfg) != BK_OK || cfg.ssid[0] == '\0') {
            return BK_FAIL;
        }
        ssid = cfg.ssid;
        pwd = cfg.password;
    }

    return bk_wifi_backup_add(ssid, pwd);
}

void bk_wifi_backup_scan(void)
{
    wifi_bk_post(BK_WIFI_BACKUP_MSG_AUTO_SCAN);
}

bk_err_t bk_wifi_backup_switch(const uint8_t hash[32])
{
    if (!s_inited) {
        return BK_ERR_NOT_INIT;
    }
    return wifi_bk_do_switch_hash(hash);
}

bk_err_t bk_wifi_backup_switch_new(const char *ssid, const char *pwd)
{
    uint8_t hash[32];
    bool performed = false;
    bool attempted = false;
    bk_err_t ret;

    if (!s_inited) {
        return BK_ERR_NOT_INIT;
    }
    if (!wifi_bk_valid_pair(ssid, pwd)) {
        return BK_FAIL;
    }
    if (wifi_bk_hash_internal(ssid, pwd, hash) != BK_OK) {
        return BK_FAIL;
    }

    /* Add and switch under one lock: two separate locks would let another
     * list mutation interleave and would persist the list twice. */
    if (rtos_lock_mutex_timeout(&s_switch_lock, 0) != BK_OK) {
        return BK_ERR_BUSY;
    }
    if (__atomic_load_n(&s_switching, __ATOMIC_ACQUIRE)) {
        rtos_unlock_mutex(&s_switch_lock);
        return BK_ERR_BUSY;
    }
    __atomic_store_n(&s_switching, true, __ATOMIC_RELEASE);

    ret = wifi_bk_add_ap_locked(ssid, pwd);
    if (ret == BK_OK) {
        ret = wifi_bk_do_switch_hash_locked(hash, &performed, &attempted);
        if (ret != BK_OK) {
            /* Keep the newly added network as a backup entry even if the
             * switch itself failed. The already-connected bookkeeping is done
             * inside the locked helper. */
            (void)wifi_bk_save();
        }
    }

    __atomic_store_n(&s_switching, false, __ATOMIC_RELEASE);
    rtos_unlock_mutex(&s_switch_lock);

    if (ret == BK_OK) {
        if (performed) {
            wifi_bk_notify(BK_WIFI_BACKUP_EVT_SWITCH_SUCCESS);
        }
    } else if (attempted) {
        wifi_bk_notify(BK_WIFI_BACKUP_EVT_SWITCH_FAILED);
    }
    return ret;
}

bool bk_wifi_backup_is_switching(void)
{
    return __atomic_load_n(&s_switching, __ATOMIC_ACQUIRE);
}

void bk_wifi_backup_set_auto(bool enable)
{
    s_auto_enabled = enable;
    WIFI_BK_LOGI("auto switch %s\n", enable ? "enabled" : "disabled");
}

bool bk_wifi_backup_get_auto(void)
{
    return s_auto_enabled;
}

void bk_wifi_backup_set_event_cb(bk_wifi_backup_event_cb_t cb, void *user)
{
    s_event_cb = cb;
    s_event_user = user;
}

bk_err_t bk_wifi_backup_set_switch_success_cb(
    bk_wifi_backup_switch_success_cb_t cb, void *user)
{
    if (!s_inited) {
        return BK_ERR_NOT_INIT;
    }

    /* Publish the context before the callback pointer. Readers pair this with
     * an acquire load of the callback, so a non-NULL callback always sees the
     * matching user pointer. */
    __atomic_store_n(&s_switch_success_user, user, __ATOMIC_RELEASE);
    __atomic_store_n(&s_switch_success_cb, cb, __ATOMIC_RELEASE);
    return BK_OK;
}
