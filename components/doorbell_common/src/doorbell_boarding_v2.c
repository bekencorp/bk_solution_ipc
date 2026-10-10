#include "bk_private/bk_init.h"
#include <components/system.h>
#include <os/os.h>
#include <components/shell_task.h>

#include "cli.h"
#include "doorbell_comm.h"
#include "doorbell_boarding.h"
#include "doorbell_network.h"
#include "network_transfer.h"
#include "components/bluetooth/bk_ble.h"
#include "components/bluetooth/bk_dm_bluetooth.h"
#include <modules/wdrv_common.h>
#include "wdrv_cntrl.h"
#include "wdrv_tx.h"

#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
#include "doorbell_keepalive.h"
#endif

#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)
#define LOGD(...) BK_LOGD(TAG, ##__VA_ARGS__)
#define LOGV(...) BK_LOGV(TAG, ##__VA_ARGS__)

#define TAG "db-bd"

#define BLE_LEGACY_PAYLOAD_MAX_SIZE  (31)
#define IPC_BLE_JSON_RPC_FRAME_MAGIC        (0x4A53)
#define IPC_BLE_JSON_RPC_FRAME_HEADER_LEN   (18)
#define ADV_NAME_HEAD "BK_IPC"

#define ADV_TYPE_FLAGS                      (0x01)
#define ADV_TYPE_SHORT_LOCAL_NAME           (0x08)
#define ADV_TYPE_LOCAL_NAME                 (0x09)
#define ADV_TYPE_SERVICE_UUIDS_128BIT       (0x07)
#define ADV_TYPE_MANUFACTURER_SPECIFIC      (0xFF)

#define BEKEN_COMPANY_ID                    (0x05F0)

#define BOARDING_UUID                       (0xFE01)

#define IPC_DISCOVERY_VERSION               (1)
#define IPC_DISCOVERY_PRODUCT_TYPE          (8)
#define IPC_DISCOVERY_MODEL_ID              (1)
#define IPC_DISCOVERY_CAPABILITIES          (0x00CB)
#define IPC_DISCOVERY_MANUFACTURER_LEN      (11)

static doorbell_boarding_info_t *doorbell_boarding_info = NULL;
static doorbell_json_rx_cb_t s_json_rx_cb = NULL;
static void *s_json_rx_user_data = NULL;
#ifdef CONFIG_CS2_P2P_SERVER
static p2p_cs2_key_t *p2p_cs2_key = NULL;
#endif

#if !CONFIG_BLUETOOTH_HOST_ONLY && !CONFIG_BLUETOOTH_SUPPORT_AP_PWD_ALL
static int ble_boarding_notify(uint8_t *data, uint16_t length)
{
    CIFD_CUST_DATA cust_req = {0};
    os_memcpy(&cust_req.data, data, length);
    bk_wdrv_customer_transfer(CIFD_CMD_BLE_DATA_TO_APK, (uint8_t *)cust_req.data, length);
    return 0;
}
#endif

void doorbell_boarding_event_notify(uint16_t opcode, int status)
{
    uint8_t data[] =
    {
        opcode & 0xFF, opcode >> 8,     /* opcode           */
                              status & 0xFF,                                                          /* status           */
                              0, 0,                                                                   /* payload length   */
    };

    LOGD("%s: %d, %d\n", __func__, opcode, status);
    ble_boarding_notify(data, sizeof(data));
}

void doorbell_boarding_event_message(uint16_t opcode, int status)
{
    doorbell_msg_t msg;
    msg.event = DBEVT_START_BOARDING_EVENT;
    msg.param = status << 16 | opcode;
    doorbell_send_msg(&msg);
}

bk_err_t doorbell_start_p2p_cs2_service(const char *did,
                                        const char *api_license,
                                        const char *key,
                                        const char *init_string)
{
#ifdef CONFIG_CS2_P2P_SERVER
    doorbell_msg_t msg;
    bk_err_t ret;
    int len;

    if (!did || !api_license || !key || !init_string ||
        did[0] == '\0' || api_license[0] == '\0' ||
        key[0] == '\0' || init_string[0] == '\0') {
        return BK_ERR_PARAM;
    }

    if (p2p_cs2_key == NULL)
    {
        p2p_cs2_key = os_malloc(sizeof(p2p_cs2_key_t));
        if (p2p_cs2_key == NULL)
        {
            LOGE("malloc p2p_cs2_key\n");
            return BK_ERR_NO_MEM;
        }
        os_memset(p2p_cs2_key, 0, sizeof(p2p_cs2_key_t));
    }

    if (p2p_cs2_key->cs2_started)
    {
        LOGW("CS2 already started did=%s\n", p2p_cs2_key->did);
        msg.event = DBEVT_P2P_CS2_SERVICE_START_RESPONSE;
        msg.param = 0;
        return doorbell_send_msg(&msg);
    }

    os_memset(p2p_cs2_key, 0, sizeof(p2p_cs2_key_t));

    len = os_snprintf(p2p_cs2_key->did,
                      sizeof(p2p_cs2_key->did),
                      "%s",
                      did);
    if (len < 0 || (size_t)len >= sizeof(p2p_cs2_key->did)) {
        return BK_ERR_PARAM;
    }

    len = os_snprintf(p2p_cs2_key->key,
                      sizeof(p2p_cs2_key->key),
                      "%s",
                      key);
    if (len < 0 || (size_t)len >= sizeof(p2p_cs2_key->key)) {
        return BK_ERR_PARAM;
    }

    len = os_snprintf(p2p_cs2_key->apilicense,
                      sizeof(p2p_cs2_key->apilicense),
                      "%s:%s",
                      api_license,
                      key);
    if (len < 0 || (size_t)len >= sizeof(p2p_cs2_key->apilicense)) {
        return BK_ERR_PARAM;
    }

    len = os_snprintf(p2p_cs2_key->initstring,
                      sizeof(p2p_cs2_key->initstring),
                      "%s:%s",
                      init_string,
                      key);
    if (len < 0 || (size_t)len >= sizeof(p2p_cs2_key->initstring)) {
        return BK_ERR_PARAM;
    }

    p2p_cs2_key->cs2_started = true;

    msg.event = DBEVT_P2P_CS2_SERVICE_START_REQUEST;
    msg.param = (uint32_t)p2p_cs2_key;

    LOGI("start CS2 P2P service did=%s api_len=%u init_len=%u\r\n",
         p2p_cs2_key->did,
         (unsigned int)os_strlen(p2p_cs2_key->apilicense),
         (unsigned int)os_strlen(p2p_cs2_key->initstring));
    ret = doorbell_send_msg(&msg);
    if (ret != BK_OK)
    {
        p2p_cs2_key->cs2_started = false;
    }
    return ret;
#else
    (void)did;
    (void)api_license;
    (void)key;
    (void)init_string;
    LOGW("CONFIG_CS2_P2P_SERVER is disabled, skip CS2 P2P service\r\n");
    return BK_ERR_NOT_SUPPORT;
#endif
}

void doorbell_clear_p2p_cs2_started(void)
{
#ifdef CONFIG_CS2_P2P_SERVER
    if (p2p_cs2_key)
    {
        p2p_cs2_key->cs2_started = false;
    }
#endif
}

void doorbell_register_json_rx_cb(doorbell_json_rx_cb_t cb, void *user_data)
{
    s_json_rx_cb = cb;
    s_json_rx_user_data = user_data;
}

void doorbell_boarding_operation_handle(uint16_t opcode, uint16_t length, uint8_t *data)
{
    uint16_t frame_magic;
    uint8_t *json;
    uint16_t json_len;

    if (opcode != BOARDING_OP_UNKNOWN ||
        data == NULL ||
        length <= IPC_BLE_JSON_RPC_FRAME_HEADER_LEN)
    {
        LOGW("invalid BLE JSON-RPC frame opcode=%u len=%u\n",
             opcode, length);
        return;
    }

    frame_magic = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
    if (frame_magic != IPC_BLE_JSON_RPC_FRAME_MAGIC)
    {
        LOGW("invalid BLE JSON-RPC frame magic=0x%04x len=%u\n",
             frame_magic, length);
        return;
    }

    json = &data[IPC_BLE_JSON_RPC_FRAME_HEADER_LEN];
    json_len = length - IPC_BLE_JSON_RPC_FRAME_HEADER_LEN;

    if (s_json_rx_cb == NULL)
    {
        LOGD("BLE JSON-RPC callback missing, drop payload len=%u\n", json_len);
        return;
    }

    s_json_rx_cb(json, json_len, s_json_rx_user_data);
}

#if CONFIG_BLUETOOTH_HOST_ONLY || CONFIG_BLUETOOTH_SUPPORT_AP_PWD_ALL
static const uint8_t s_ipc_discovery_service_uuid[16] =
{
    0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00, BOARDING_UUID & 0xFF, BOARDING_UUID >> 8, 0x00, 0x00
};

static void doorbell_log_ble_payload(const char *name, const uint8_t *data, uint8_t length)
{
    uint8_t i;

    LOGD("%s len: %u\n", name, length);

    for (i = 0; i < length; i++)
    {
        LOGD("%02X ", data[i]);
    }

    LOGD("\n");
}

static uint32_t doorbell_ble_mac_hash32(const uint8_t *mac, uint8_t mac_len)
{
    uint8_t i;
    uint32_t hash = 2166136261U;

    for (i = 0; i < mac_len; i++)
    {
        hash ^= mac[i];
        hash *= 16777619U;
    }

    return hash;
}

static uint8_t doorbell_build_ipc_discovery_adv_data(uint8_t *adv_data, uint8_t adv_size)
{
    uint8_t adv_index = 0;

    if (adv_data == NULL || adv_size < BLE_LEGACY_PAYLOAD_MAX_SIZE )
    {
        return 0;
    }

    adv_data[adv_index++] = 2;
    adv_data[adv_index++] = ADV_TYPE_FLAGS;
    adv_data[adv_index++] = 0x06;

    adv_data[adv_index++] = sizeof(s_ipc_discovery_service_uuid) + 1;
    adv_data[adv_index++] = ADV_TYPE_SERVICE_UUIDS_128BIT;
    os_memcpy(&adv_data[adv_index], s_ipc_discovery_service_uuid, sizeof(s_ipc_discovery_service_uuid));
    adv_index += sizeof(s_ipc_discovery_service_uuid);

    return adv_index;
}

static uint8_t doorbell_build_ipc_discovery_scan_rsp(uint8_t *scan_rsp, uint8_t scan_rsp_size,
                                                     uint32_t device_hash)
{
    uint8_t scan_index = 0;
    uint8_t name_type = ADV_TYPE_LOCAL_NAME;
    char local_name[16];
    int name_len;

    if (scan_rsp == NULL || scan_rsp_size < BLE_LEGACY_PAYLOAD_MAX_SIZE )
    {
        return 0;
    }

    name_len = sprintf(local_name, "%s_%04X", ADV_NAME_HEAD, (uint16_t)(device_hash & 0xFFFF));

    if ((2 + name_len + 2 + IPC_DISCOVERY_MANUFACTURER_LEN) > BLE_LEGACY_PAYLOAD_MAX_SIZE )
    {
        /* Future payload growth may exceed the legacy scan response budget. */
        name_len = sprintf(local_name, "%s", ADV_NAME_HEAD);
        name_type = ADV_TYPE_SHORT_LOCAL_NAME;
    }

    scan_rsp[scan_index++] = name_len + 1;
    scan_rsp[scan_index++] = name_type;
    os_memcpy(&scan_rsp[scan_index], local_name, name_len);
    scan_index += name_len;

    scan_rsp[scan_index++] = IPC_DISCOVERY_MANUFACTURER_LEN + 1;
    scan_rsp[scan_index++] = ADV_TYPE_MANUFACTURER_SPECIFIC;
    scan_rsp[scan_index++] = BEKEN_COMPANY_ID & 0xFF;
    scan_rsp[scan_index++] = BEKEN_COMPANY_ID >> 8;
    scan_rsp[scan_index++] = IPC_DISCOVERY_VERSION;
    scan_rsp[scan_index++] = IPC_DISCOVERY_PRODUCT_TYPE;
    scan_rsp[scan_index++] = IPC_DISCOVERY_MODEL_ID & 0xFF;
    scan_rsp[scan_index++] = IPC_DISCOVERY_CAPABILITIES & 0xFF;
    scan_rsp[scan_index++] = IPC_DISCOVERY_CAPABILITIES >> 8;
    scan_rsp[scan_index++] = device_hash & 0xFF;
    scan_rsp[scan_index++] = (device_hash >> 8) & 0xFF;
    scan_rsp[scan_index++] = (device_hash >> 16) & 0xFF;
    scan_rsp[scan_index++] = (device_hash >> 24) & 0xFF;

    return scan_index;
}

int doorbell_boarding_init(void)
{
    uint8_t adv_data[BLE_LEGACY_PAYLOAD_MAX_SIZE ] = {0};
    uint8_t scan_rsp_data[BLE_LEGACY_PAYLOAD_MAX_SIZE ] = {0};
    uint8_t adv_len = 0;
    uint8_t scan_rsp_len = 0;
    uint8_t mac[6];
    uint32_t device_hash;
    int ret;


    LOGD("%s\n", __func__);

    if (doorbell_boarding_info == NULL)
    {
        doorbell_boarding_info = os_malloc(sizeof(doorbell_boarding_info_t));

        if (doorbell_boarding_info == NULL)
        {
            LOGE("doorbell_boarding_info malloc failed\n");

            goto error;
        }

        os_memset(doorbell_boarding_info, 0, sizeof(doorbell_boarding_info_t));
    }

    doorbell_boarding_info->boarding_info.cb = doorbell_boarding_operation_handle;

#if CONFIG_BLUETOOTH_SUPPORT_AP_PWD_ALL
    if (bk_pm_ap_first_boot_get())
    {
#endif
        ble_boarding_init_ex(&doorbell_boarding_info->boarding_info, 1);
        bk_bluetooth_get_address(mac);
        device_hash = doorbell_ble_mac_hash32(mac, sizeof(mac));
        adv_len = doorbell_build_ipc_discovery_adv_data(adv_data, sizeof(adv_data));
        scan_rsp_len = doorbell_build_ipc_discovery_scan_rsp(scan_rsp_data, sizeof(scan_rsp_data), device_hash);

        if (adv_len == 0 || scan_rsp_len == 0 ||
            adv_len > BLE_LEGACY_PAYLOAD_MAX_SIZE  || scan_rsp_len > BLE_LEGACY_PAYLOAD_MAX_SIZE)
        {
            LOGE("invalid ble discovery adv len %u, scan rsp len %u\n", adv_len, scan_rsp_len);
            goto error;
        }

        doorbell_log_ble_payload("ipc discovery adv data", adv_data, adv_len);
        doorbell_log_ble_payload("ipc discovery scan rsp", scan_rsp_data, scan_rsp_len);

        ret = ble_boarding_adv_start_with_scan_rsp(adv_data, adv_len, scan_rsp_data, scan_rsp_len);

        if (ret != BK_OK)
        {
            LOGE("start ipc discovery adv failed %d\n", ret);
            goto error;
        }
#if CONFIG_BLUETOOTH_SUPPORT_AP_PWD_ALL
    }
    else
    {
        ble_boarding_init_ex(&doorbell_boarding_info->boarding_info, 0);
    }
#endif

    return BK_OK;
error:
    return BK_FAIL;
}
#endif

void doorbell_boarding_event_notify_with_data(uint16_t opcode, int status, char *payload, uint16_t length)
{

    uint8_t data[1024] =
    {
        opcode & 0xFF, opcode >> 8,     /* opcode           */
                              status & 0xFF,                          /* status           */
                              length & 0xFF, length >> 8,     /* payload length   */
    };

    if (length > 1024 - 5)
    {
        LOGE("size %d over flow\n", length);
        return;
    }

    os_memcpy(&data[5], payload, length);

    LOGV("%s: %d, %d, %d\n", __func__, opcode, status, length);
    ble_boarding_notify(data, length + 5);
}
