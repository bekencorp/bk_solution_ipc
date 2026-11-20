/**
 * @file bk_wifi_backup_cli.c
 * @brief Serial CLI for the Beken Wi-Fi backup network module.
 *
 * Commands (all run in the CLI task):
 *   wifi_bk status
 *   wifi_bk list
 *   wifi_bk add <ssid> <pwd>
 *   wifi_bk add_current
 *   wifi_bk del <hash-hex>
 *   wifi_bk clear
 *   wifi_bk switch <hash-hex>
 *   wifi_bk switch_new <ssid> <pwd>
 *   wifi_bk hash <ssid> <pwd>
 *   wifi_bk scan
 *   wifi_bk auto [on|off]
 */
#include <common/bk_include.h>
#include <common/bk_err.h>
#include <components/log.h>
#include <os/str.h>
#include <os/mem.h>

#include "cli.h"
#include "bk_wifi_backup.h"

#define TAG "wifi-bk-cli"

#define WIFI_BK_CLI_LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)

static void wifi_bk_hash_to_hex(const uint8_t hash[32], char out[65])
{
    int i;

    for (i = 0; i < 32; i++) {
        os_snprintf(&out[i * 2], 3, "%02x", hash[i]);
    }
    out[64] = '\0';
}

static int wifi_bk_hex_to_hash(const char *hex, uint8_t out[32])
{
    int i;
    size_t len;

    if (hex == NULL || out == NULL) {
        return -1;
    }
    if (hex[0] == '0' && (hex[1] == 'x' || hex[1] == 'X')) {
        hex += 2;
    }
    len = os_strlen(hex);
    if (len != 64) {
        return -1;
    }

    for (i = 0; i < 32; i++) {
        char hi = hex[i * 2];
        char lo = hex[i * 2 + 1];
        int h;
        int l;

        if (hi >= '0' && hi <= '9') {
            h = hi - '0';
        } else if (hi >= 'a' && hi <= 'f') {
            h = hi - 'a' + 10;
        } else if (hi >= 'A' && hi <= 'F') {
            h = hi - 'A' + 10;
        } else {
            return -1;
        }

        if (lo >= '0' && lo <= '9') {
            l = lo - '0';
        } else if (lo >= 'a' && lo <= 'f') {
            l = lo - 'a' + 10;
        } else if (lo >= 'A' && lo <= 'F') {
            l = lo - 'A' + 10;
        } else {
            return -1;
        }

        out[i] = (uint8_t)((h << 4) | l);
    }
    return 0;
}

static void wifi_bk_cli_usage(void)
{
    WIFI_BK_CLI_LOGI("usage:\n");
    WIFI_BK_CLI_LOGI("  wifi_bk status\n");
    WIFI_BK_CLI_LOGI("  wifi_bk list\n");
    WIFI_BK_CLI_LOGI("  wifi_bk add <ssid> <pwd>\n");
    WIFI_BK_CLI_LOGI("  wifi_bk add_current\n");
    WIFI_BK_CLI_LOGI("  wifi_bk del <hash-hex>\n");
    WIFI_BK_CLI_LOGI("  wifi_bk clear\n");
    WIFI_BK_CLI_LOGI("  wifi_bk switch <hash-hex>\n");
    WIFI_BK_CLI_LOGI("  wifi_bk switch_new <ssid> <pwd>\n");
    WIFI_BK_CLI_LOGI("  wifi_bk hash <ssid> <pwd>\n");
    WIFI_BK_CLI_LOGI("  wifi_bk scan\n");
    WIFI_BK_CLI_LOGI("  wifi_bk auto [on|off]\n");
}

static void wifi_bk_cli_status(void)
{
    bk_wifi_backup_info_t info;
    char hash_hex[65];

    os_memset(&info, 0, sizeof(info));
    if (bk_wifi_backup_get_info(&info) != BK_OK) {
        WIFI_BK_CLI_LOGI("get current network info failed\n");
        return;
    }

    wifi_bk_hash_to_hex(info.hash, hash_hex);
    WIFI_BK_CLI_LOGI("current ssid : %s\n", info.ssid[0] ? info.ssid : "<none>");
    WIFI_BK_CLI_LOGI("rssi        : %d dBm\n", info.rssi);
    WIFI_BK_CLI_LOGI("network     : %d (0=Wi-Fi)\n", info.network);
    WIFI_BK_CLI_LOGI("hash        : %s\n", hash_hex);
    WIFI_BK_CLI_LOGI("backup count: %d/%d\n", bk_wifi_backup_count(), BK_WIFI_BACKUP_MAX);
    WIFI_BK_CLI_LOGI("auto switch : %s\n", bk_wifi_backup_get_auto() ? "on" : "off");
    WIFI_BK_CLI_LOGI("switching   : %s\n", bk_wifi_backup_is_switching() ? "yes" : "no");
    WIFI_BK_CLI_LOGI("flags       : 0x%02x\n", info.flags);
}

static void wifi_bk_cli_list(void)
{
    bk_wifi_backup_ap_t aps[BK_WIFI_BACKUP_MAX];
    int count;
    int i;

    os_memset(aps, 0, sizeof(aps));
    count = bk_wifi_backup_list(aps, BK_WIFI_BACKUP_MAX);
    if (count < 0) {
        WIFI_BK_CLI_LOGI("list failed: %d\n", count);
        return;
    }

    WIFI_BK_CLI_LOGI("backup list (%d/%d):\n", count, BK_WIFI_BACKUP_MAX);
    for (i = 0; i < count; i++) {
        char hash_hex[65];

        wifi_bk_hash_to_hex(aps[i].hash, hash_hex);
        WIFI_BK_CLI_LOGI("  [%d] %s\n", i, aps[i].ssid);
        WIFI_BK_CLI_LOGI("      %s\n", hash_hex);
    }
}

static void cli_wifi_bk(char *pcWriteBuffer, int xWriteBufferLen, int argc, char **argv)
{
    (void)pcWriteBuffer;
    (void)xWriteBufferLen;

    if (argc < 2 || os_strcmp(argv[1], "status") == 0) {
        wifi_bk_cli_status();
        return;
    }

    if (os_strcmp(argv[1], "list") == 0) {
        wifi_bk_cli_list();
    } else if (os_strcmp(argv[1], "add") == 0) {
        if (argc < 4) {
            wifi_bk_cli_usage();
            return;
        }
        WIFI_BK_CLI_LOGI("add %s: %s\n", argv[2],
                         bk_wifi_backup_add(argv[2], argv[3]) == BK_OK ? "ok" : "failed");
    } else if (os_strcmp(argv[1], "add_current") == 0) {
        WIFI_BK_CLI_LOGI("add current: %s\n",
                         bk_wifi_backup_current_add() == BK_OK ? "ok" : "failed");
    } else if (os_strcmp(argv[1], "del") == 0) {
        uint8_t hash[32];

        if (argc < 3 || wifi_bk_hex_to_hash(argv[2], hash) != 0) {
            WIFI_BK_CLI_LOGI("invalid hash, expected 64 hex chars\n");
            return;
        }
        WIFI_BK_CLI_LOGI("del: %s\n", bk_wifi_backup_del(hash) == BK_OK ? "ok" : "failed");
    } else if (os_strcmp(argv[1], "clear") == 0) {
        WIFI_BK_CLI_LOGI("clear: %s\n", bk_wifi_backup_clear() == BK_OK ? "ok" : "failed");
    } else if (os_strcmp(argv[1], "switch") == 0) {
        uint8_t hash[32];

        if (argc < 3 || wifi_bk_hex_to_hash(argv[2], hash) != 0) {
            WIFI_BK_CLI_LOGI("invalid hash, expected 64 hex chars\n");
            return;
        }
        WIFI_BK_CLI_LOGI("switch: %s\n", bk_wifi_backup_switch(hash) == BK_OK ? "ok" : "failed");
    } else if (os_strcmp(argv[1], "switch_new") == 0) {
        if (argc < 4) {
            wifi_bk_cli_usage();
            return;
        }
        WIFI_BK_CLI_LOGI("switch_new %s: %s\n", argv[2],
                         bk_wifi_backup_switch_new(argv[2], argv[3]) == BK_OK ? "ok" : "failed");
    } else if (os_strcmp(argv[1], "hash") == 0) {
        uint8_t hash[32];
        char hash_hex[65];

        if (argc < 4) {
            wifi_bk_cli_usage();
            return;
        }
        if (bk_wifi_backup_hash(argv[2], argv[3], hash) != BK_OK) {
            WIFI_BK_CLI_LOGI("hash failed\n");
            return;
        }
        wifi_bk_hash_to_hex(hash, hash_hex);
        WIFI_BK_CLI_LOGI("%s\n", hash_hex);
    } else if (os_strcmp(argv[1], "scan") == 0) {
        bk_wifi_backup_scan();
        WIFI_BK_CLI_LOGI("scan started, watch the log for the best backup\n");
    } else if (os_strcmp(argv[1], "auto") == 0) {
        if (argc < 3) {
            WIFI_BK_CLI_LOGI("auto switch: %s\n", bk_wifi_backup_get_auto() ? "on" : "off");
        } else if (os_strcmp(argv[2], "on") == 0) {
            bk_wifi_backup_set_auto(true);
            WIFI_BK_CLI_LOGI("auto switch: on\n");
        } else if (os_strcmp(argv[2], "off") == 0) {
            bk_wifi_backup_set_auto(false);
            WIFI_BK_CLI_LOGI("auto switch: off\n");
        } else {
            wifi_bk_cli_usage();
        }
    } else {
        wifi_bk_cli_usage();
    }
}

static const struct cli_command s_wifi_bk_commands[] = {
    {"wifi_bk",
     "wifi_bk status|list|add <ssid> <pwd>|add_current|del <hash>|clear|switch <hash>|"
     "switch_new <ssid> <pwd>|hash <ssid> <pwd>|scan|auto [on|off]",
     cli_wifi_bk},
};

int bk_wifi_backup_cli_init(void)
{
    return cli_register_commands(s_wifi_bk_commands,
                                 (int)(sizeof(s_wifi_bk_commands) / sizeof(s_wifi_bk_commands[0])));
}

int bk_wifi_backup_cli_deinit(void)
{
    return cli_unregister_commands(s_wifi_bk_commands,
                                   (int)(sizeof(s_wifi_bk_commands) / sizeof(s_wifi_bk_commands[0])));
}
