/**
 * @file bk_wifi_backup.h
 * @brief Wi-Fi backup network (multi-AP) support for Beken doorbell/IPC projects.
 *
 * This is the Beken-native Wi-Fi backup/protect module:
 *  - keeps up to 3 backup SSID/password pairs in flash
 *  - identifies entries by hash = SHA256(device_secret || ssid || pwd), where
 *    the device secret is derived from the chip UID and never leaves the chip
 *  - encrypts the persisted password list with AES-256-GCM (key derived from
 *    the chip UID), so a raw flash dump does not reveal Wi-Fi passwords
 *  - can switch manually or automatically (scan + best RSSI) when STA drops
 *  - rolls back to the previous network when the target cannot connect
 *
 * The core is transport-agnostic. The PTZ camera solution exposes it to the
 * App through MQTT `ipc.wifi.*` commands, and optionally through the `wifi_bk`
 * serial CLI for bench tests.
 */
#ifndef __BK_WIFI_BACKUP_H__
#define __BK_WIFI_BACKUP_H__

#include <common/bk_err.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BK_WIFI_BACKUP_MAX 3

typedef struct {
    char ssid[33];
    char pwd[65];
    uint8_t hash[32]; /* SHA256(device_secret || ssid || pwd) */
} bk_wifi_backup_ap_t;

typedef struct {
    char ssid[33];
    int rssi;
    uint8_t network; /* 0: Wi-Fi, 1: wired, 2: 4G (reserved for future use) */
    uint8_t flags;   /* bit0: backup list available, bit1: switching in progress */
    uint8_t hash[32];
} bk_wifi_backup_info_t;

typedef enum {
    BK_WIFI_BACKUP_EVT_SWITCH_START = 0,
    BK_WIFI_BACKUP_EVT_SWITCH_SUCCESS,
    BK_WIFI_BACKUP_EVT_SWITCH_FAILED,
} bk_wifi_backup_event_t;

typedef void (*bk_wifi_backup_event_cb_t)(bk_wifi_backup_event_t evt, void *user);

/**
 * @brief Switch-success callback.
 *
 * Called from the switch worker after a backup network has been switched to
 * and GOT_IP succeeded. The callback runs while the module's switch lock is
 * held, so it must:
 *   - not call back into bk_wifi_backup_*();
 *   - avoid unbounded blocking or waiting on network I/O;
 *   - copy @p ssid / @p pwd if they are needed after it returns.
 */
typedef void (*bk_wifi_backup_switch_success_cb_t)(const char *ssid,
                                                   const char *pwd,
                                                   void *user);

/**
 * @brief Initialize the backup network module.
 *
 * Loads the persisted list, registers Wi-Fi event callbacks, starts the switch
 * worker and registers the `wifi_bk` CLI. Safe to call once after bk_init().
 */
bk_err_t bk_wifi_backup_init(void);

/**
 * @brief De-initialize the module (mainly for tests / re-init).
 *
 * Unregisters the Wi-Fi events, stops the worker thread and releases the queue
 * and mutexes. The persisted list is kept, so a later init restores it.
 */
bk_err_t bk_wifi_backup_deinit(void);

/** @brief Number of backup entries (current network is never counted). */
int bk_wifi_backup_count(void);

/**
 * @brief Copy up to @p max entries into @p out.
 * @return Number of entries copied, or negative error code.
 */
int bk_wifi_backup_list(bk_wifi_backup_ap_t *out, int max);

/**
 * @brief Add (or replace) a backup entry.
 *
 * If the list is full, the oldest entry is evicted.
 */
bk_err_t bk_wifi_backup_add(const char *ssid, const char *pwd);

/** @brief Delete the entry whose 32-byte hash matches @p hash. */
bk_err_t bk_wifi_backup_del(const uint8_t hash[32]);

/** @brief Delete all backup entries. */
bk_err_t bk_wifi_backup_clear(void);

/**
 * @brief Replace the whole backup list in one operation.
 *
 * Validates all entries first, updates RAM and persists once. On a save
 * failure the previous RAM list is restored. Serialized with a switch.
 */
bk_err_t bk_wifi_backup_set_list(const bk_wifi_backup_ap_t *aps, int count);

/** @brief True if an entry with this hash exists. */
bool bk_wifi_backup_has_hash(const uint8_t hash[32]);

/** @brief Copy the entry with this hash into @p out. */
bk_err_t bk_wifi_backup_get_by_hash(const uint8_t hash[32],
                                    bk_wifi_backup_ap_t *out);

/** @brief Add the currently connected SSID/password as a backup entry. */
bk_err_t bk_wifi_backup_current_add(void);

/** @brief Compute the protocol hash for an SSID/password pair. */
bk_err_t bk_wifi_backup_hash(const char *ssid, const char *pwd, uint8_t out[32]);

/** @brief Get current network info + capability flags. */
bk_err_t bk_wifi_backup_get_info(bk_wifi_backup_info_t *info);

/**
 * @brief Switch to a backup entry identified by its 32-byte hash.
 *
 * Blocking: stops/starts the STA and waits up to 20 s for GOT_IP. Do not call
 * from the Wi-Fi event task or any latency-sensitive callback; the worker/CLI
 * thread is the expected caller.
 */
bk_err_t bk_wifi_backup_switch(const uint8_t hash[32]);

/**
 * @brief Switch to a new SSID/password; on success it is added to the list.
 *
 * Blocking, see bk_wifi_backup_switch().
 */
bk_err_t bk_wifi_backup_switch_new(const char *ssid, const char *pwd);

/** @brief Trigger a manual scan + best-RSSI backup switch (async). */
void bk_wifi_backup_scan(void);

/** @brief True while a switch is in progress. */
bool bk_wifi_backup_is_switching(void);

/** @brief Enable/disable automatic scan+switch on STA disconnect (default on). */
void bk_wifi_backup_set_auto(bool enable);
bool bk_wifi_backup_get_auto(void);

/** @brief Optional switch state callback (called from the switching thread). */
void bk_wifi_backup_set_event_cb(bk_wifi_backup_event_cb_t cb, void *user);

/**
 * @brief Register the switch-success callback.
 *
 * Call after bk_wifi_backup_init(). Passing NULL clears the callback. The
 * solution layer uses this to persist the newly active network in its own
 * provisioning/FCI storage.
 */
bk_err_t bk_wifi_backup_set_switch_success_cb(
    bk_wifi_backup_switch_success_cb_t cb, void *user);

/** @brief Register the `wifi_bk` CLI (called by bk_wifi_backup_init). */
int bk_wifi_backup_cli_init(void);
/** @brief Unregister the `wifi_bk` CLI (called by bk_wifi_backup_deinit). */
int bk_wifi_backup_cli_deinit(void);

#ifdef __cplusplus
}
#endif

#endif /* __BK_WIFI_BACKUP_H__ */
