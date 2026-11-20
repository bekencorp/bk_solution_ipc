#include <stdio.h>
#include <string.h>

#include <components/bk_frame_buffer.h>
#include <components/log.h>
#include <os/os.h>

#include "bk_vfs.h"
#include "cJSON.h"
#include "doorbell_devices.h"
#include "doorbell_jsonrpc.h"
#include "ipc_device_control.h"
#include "modules/wifi.h"
#include "network_transfer.h"
#include "pt_download_service.h"
#include "pt_playback_service.h"
#include "pt_privacy_service.h"
#include "pt_sd_storage_service.h"

#define TAG "pt_dl"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define PT_DL_CHUNK_SIZE   16384U
#define PT_DL_CHUNK_HEADER 20U
#define PT_DL_THREAD_STACK 8192U

/* Business header carried in front of every MP4 chunk (little-endian). */
typedef struct __attribute__((packed)) {
    uint8_t  magic[4];      /* 'B','K','D','L' */
    uint8_t  type;          /* 0=data, 1=end */
    uint8_t  reserved0[3];
    uint32_t offset;        /* absolute file offset of this payload */
    uint16_t len;           /* payload bytes */
    uint16_t reserved1;
    uint32_t crc32;         /* payload CRC32; 0 for the end chunk */
} pt_dl_chunk_t;

typedef struct {
    volatile bool  active;
    volatile bool  stop;
    beken_thread_t thread;
    int      fd;
    uint32_t bytes_total;
    uint32_t sent;
    uint32_t sequence;
    uint8_t *buf;
    char     path[PT_RECORD_MAX_PATH];
} pt_dl_session_t;

static pt_dl_session_t s_dl = { .fd = -1 };

static uint32_t pt_dl_crc32(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFU;

    while (len-- > 0U) {
        uint32_t i;

        crc ^= *data++;
        for (i = 0U; i < 8U; i++) {
            if (crc & 1U) {
                crc = (crc >> 1) ^ 0xEDB88320U;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc ^ 0xFFFFFFFFU;
}

static void pt_dl_fill_header(uint8_t *buf, uint8_t type, uint32_t offset,
                              uint16_t len, uint32_t crc)
{
    pt_dl_chunk_t *h = (pt_dl_chunk_t *)buf;

    memcpy(h->magic, "BKDL", 4);
    h->type = type;
    memset(h->reserved0, 0, sizeof(h->reserved0));
    h->offset = offset;
    h->len = len;
    h->reserved1 = 0U;
    h->crc32 = crc;
}

/* One chunk = one VIDEO frame. Return 0 only when the transport accepted it. */
static int pt_dl_send(uint32_t len)
{
    frame_buffer_t fb;

    memset(&fb, 0, sizeof(fb));
    fb.fmt = PIXEL_FMT_UNKNOW;
    fb.frame = s_dl.buf;
    fb.length = len;
    fb.size = len;
    fb.sequence = s_dl.sequence++;

    return (ntwk_trans_video_send((uint8_t *)&fb, len, IMAGE_UNKNOW) == (int)len)
               ? 0 : -1;
}

/* read() may return short on SD; loop until full or EOF. */
static int pt_dl_read_full(int fd, uint8_t *buf, uint32_t len, uint32_t *out)
{
    uint32_t off = 0U;

    while (off < len) {
        int n = (int)bk_vfs_read(fd, buf + off, len - off);

        if (n < 0) {
            return -1;
        }
        if (n == 0) {
            break;
        }
        off += (uint32_t)n;
    }
    *out = off;
    return 0;
}

static void pt_dl_notify(const char *reason)
{
    cJSON *params = cJSON_CreateObject();

    if (params == NULL) {
        return;
    }
    cJSON_AddStringToObject(params, "reason", reason);
    (void)doorbell_jsonrpc_send_notify("ipc.notify.download.error", params);
}

static void pt_dl_cleanup(void)
{
    if (s_dl.fd >= 0) {
        bk_vfs_close(s_dl.fd);
        s_dl.fd = -1;
    }
    if (s_dl.path[0] != '\0') {
        pt_sd_storage_release_file(s_dl.path);
        s_dl.path[0] = '\0';
    }
    if (s_dl.buf != NULL) {
        bk_frame_buffer_free(s_dl.buf);
        s_dl.buf = NULL;
    }
    bk_wifi_set_wifi_media_mode(false);
    s_dl.stop = false;
    s_dl.thread = NULL;
    s_dl.active = false;
}

static void pt_dl_fail_read(void)
{
    pt_sd_status_t st;

    if (s_dl.stop) {
        return;
    }
    st = pt_sd_storage_get_status();
    pt_dl_notify((st == PT_SD_STATUS_ABSENT || st == PT_SD_STATUS_ERROR)
                     ? "sd_removed" : "read_error");
}

static void pt_dl_task_exit(void)
{
    pt_dl_cleanup();
    rtos_delete_thread(NULL);
}

static void pt_dl_task(void *arg)
{
    (void)arg;

    if (s_dl.stop) {
        pt_dl_task_exit();
        return;
    }

    /* Preview/playback stop leaves VIDEO abort set; clear it before sending. */
    ntwk_trans_chan_abort(NTWK_TRANS_CHAN_VIDEO, false);

    while (!s_dl.stop) {
        uint32_t n = 0U;

        if (pt_dl_read_full(s_dl.fd, s_dl.buf + PT_DL_CHUNK_HEADER,
                            PT_DL_CHUNK_SIZE, &n) != 0) {
            pt_dl_fail_read();
            pt_dl_task_exit();
            return;
        }
        if (s_dl.stop) {
            break;
        }
        if (n == 0U) {
            if (s_dl.sent != s_dl.bytes_total) {
                pt_dl_fail_read();
                pt_dl_task_exit();
                return;
            }
            break;
        }
        if (n < PT_DL_CHUNK_SIZE &&
            s_dl.sent + n != s_dl.bytes_total) {
            pt_dl_fail_read();
            pt_dl_task_exit();
            return;
        }

        pt_dl_fill_header(s_dl.buf, 0U, s_dl.sent, (uint16_t)n,
                          pt_dl_crc32(s_dl.buf + PT_DL_CHUNK_HEADER, n));
        if (pt_dl_send(PT_DL_CHUNK_HEADER + n) != 0) {
            if (!s_dl.stop) {
                pt_dl_notify("internal");
            }
            pt_dl_task_exit();
            return;
        }
        s_dl.sent += n;
        if (s_dl.sent == s_dl.bytes_total) {
            break;
        }
    }

    if (!s_dl.stop && s_dl.sent == s_dl.bytes_total) {
        pt_dl_fill_header(s_dl.buf, 1U, s_dl.bytes_total, 0U, 0U);
        (void)pt_dl_send(PT_DL_CHUNK_HEADER);
    }
    pt_dl_task_exit();
}

bool pt_download_service_is_active(void)
{
    return s_dl.active;
}

void pt_download_service_stop(void)
{
    if (!s_dl.active) {
        return;
    }
    s_dl.stop = true;
    ntwk_trans_chan_abort(NTWK_TRANS_CHAN_VIDEO, true);
}

void pt_download_service_cmd_start(void *params, void *id)
{
    cJSON *req = (cJSON *)params;
    cJSON *json_id = (cJSON *)id;
    cJSON *ju = req ? cJSON_GetObjectItem(req, "utc") : NULL;
    cJSON *jo = req ? cJSON_GetObjectItem(req, "offset") : NULL;
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_ERROR;
    struct stat st;
    char path[PT_RECORD_MAX_PATH];
    uint32_t utc = 0U;
    uint32_t offset = 0U;
    uint32_t bytes_total = 0U;
    int fd = -1;
    uint8_t *buf = NULL;
    cJSON *result;
    const char *name;

    if (!cJSON_IsNumber(ju) || ju->valuedouble < 1.0 ||
        ju->valuedouble > 4294967295.0) {
        (void)doorbell_rpc_send_ctrl_status(json_id, IPC_DEVICE_CTRL_INVALID_PARAM, NULL);
        return;
    }
    utc = (uint32_t)ju->valuedouble;

    if (jo != NULL) {
        if (!cJSON_IsNumber(jo) || jo->valuedouble < 0.0 ||
            jo->valuedouble > 4294967295.0) {
            (void)doorbell_rpc_send_ctrl_status(json_id, IPC_DEVICE_CTRL_INVALID_PARAM, NULL);
            return;
        }
        offset = (uint32_t)jo->valuedouble;
    }

    if (pt_privacy_service_is_enabled()) {
        (void)doorbell_rpc_send_ctrl_status(json_id, IPC_DEVICE_CTRL_PRIVACY, NULL);
        return;
    }
    if (s_dl.active) {
        (void)doorbell_rpc_send_ctrl_status(json_id, IPC_DEVICE_CTRL_BUSY, NULL);
        return;
    }
    if (doorbell_preview_is_on() || pt_playback_service_is_active()) {
        (void)doorbell_rpc_send_ctrl_status(json_id, IPC_DEVICE_CTRL_BUSY, NULL);
        return;
    }
    if (pt_sd_storage_get_status() != PT_SD_STATUS_READY) {
        (void)doorbell_rpc_send_ctrl_status(json_id, IPC_DEVICE_CTRL_NOT_READY, NULL);
        return;
    }

    if (pt_sd_storage_find_segment(utc, path, sizeof(path), NULL) != BK_OK) {
        (void)doorbell_rpc_send_ctrl_status(json_id, IPC_DEVICE_CTRL_NOT_READY, NULL);
        return;
    }
    pt_sd_storage_acquire_file(path);

    if (bk_vfs_stat(path, &st) != 0 || st.st_size <= 0 ||
        (uint64_t)st.st_size > UINT32_MAX) {
        status = IPC_DEVICE_CTRL_NOT_READY;
        goto fail;
    }
    bytes_total = (uint32_t)st.st_size;
    if (offset > bytes_total) {
        status = IPC_DEVICE_CTRL_INVALID_PARAM;
        goto fail;
    }

    fd = bk_vfs_open(path, O_RDONLY);
    if (fd < 0) {
        status = IPC_DEVICE_CTRL_NOT_READY;
        goto fail;
    }
    if (bk_vfs_lseek(fd, (off_t)offset, SEEK_SET) != (off_t)offset) {
        LOGE("seek %u failed\n", (unsigned int)offset);
        status = IPC_DEVICE_CTRL_NOT_READY;
        goto fail;
    }

    buf = (uint8_t *)bk_frame_buffer_malloc(MEM_SLAB_HEAP_UNCODED,
                                            PT_DL_CHUNK_HEADER + PT_DL_CHUNK_SIZE);
    if (buf == NULL) {
        status = IPC_DEVICE_CTRL_ERROR;
        goto fail;
    }

    s_dl.bytes_total = bytes_total;
    s_dl.sent = offset;
    s_dl.sequence = 0U;
    s_dl.fd = fd;
    s_dl.buf = buf;
    s_dl.stop = false;
    s_dl.thread = NULL;
    snprintf(s_dl.path, sizeof(s_dl.path), "%s", path);
    s_dl.active = true;

    result = cJSON_CreateObject();
    if (result == NULL) {
        status = IPC_DEVICE_CTRL_ERROR;
        goto fail_active;
    }
    name = strrchr(path, '/');
    name = (name != NULL) ? name + 1 : path;
    cJSON_AddBoolToObject(result, "accepted", true);
    cJSON_AddNumberToObject(result, "utc", (double)utc);
    cJSON_AddStringToObject(result, "file", name);
    cJSON_AddNumberToObject(result, "bytesTotal", (double)bytes_total);
    cJSON_AddNumberToObject(result, "chunkSize", (double)PT_DL_CHUNK_SIZE);
    (void)doorbell_rpc_send_result(json_id, result);

    LOGI("start utc=%u offset=%u size=%u\n", (unsigned int)utc,
         (unsigned int)offset, (unsigned int)bytes_total);

    bk_wifi_set_wifi_media_mode(true);
    if (rtos_create_thread(&s_dl.thread, BEKEN_DEFAULT_WORKER_PRIORITY, "pt_dl",
                           pt_dl_task, PT_DL_THREAD_STACK, NULL) != BK_OK) {
        LOGE("create download thread failed\n");
        pt_dl_notify("internal");
        pt_dl_cleanup();
    }
    return;

fail_active:
    pt_dl_cleanup();
    (void)doorbell_rpc_send_ctrl_status(json_id, status, NULL);
    return;

fail:
    if (fd >= 0) {
        bk_vfs_close(fd);
    }
    if (buf != NULL) {
        bk_frame_buffer_free(buf);
    }
    pt_sd_storage_release_file(path);
    (void)doorbell_rpc_send_ctrl_status(json_id, status, NULL);
}

void pt_download_service_cmd_stop(void *params, void *id)
{
    cJSON *json_id = (cJSON *)id;
    cJSON *result;

    (void)params;
    pt_download_service_stop();

    result = cJSON_CreateObject();
    if (result == NULL) {
        (void)doorbell_rpc_send_error(json_id, DB_RPC_ERR_INTERNAL, "no mem", NULL);
        return;
    }
    cJSON_AddBoolToObject(result, "stopped", true);
    (void)doorbell_rpc_send_result(json_id, result);
}
