#include "pt_qr_provision_service.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <common/avdk_pixel_types.h>
#include <components/bk_frame_buffer.h>
#include <components/bk_isp_camera.h>
#include <components/log.h>
#include "cJSON.h"
#include <modules/zbar/zbar_qr.h>
#include <os/mem.h>
#include <os/os.h>
#include <os/str.h>

#include "app_camera.h"
#include "pt_state_machine.h"

#define TAG "pt_qr"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define PT_QR_WIDTH             (640u)
#define PT_QR_HEIGHT            (360u)
#define PT_QR_FORMAT            BK_PIXEL_FORMAT_NV12
#define PT_QR_GRAY_SIZE         (PT_QR_WIDTH * PT_QR_HEIGHT)
#define PT_QR_FRAME_BYTES       (PT_QR_WIDTH * PT_QR_HEIGHT * 3u / 2u)
#define PT_QR_READ_TIMEOUT_MS   (1000u)
#define PT_QR_SCAN_INTERVAL_MS  (100u)
#define PT_QR_THREAD_STACK_SIZE (1024u * 8u)
#define PT_QR_MAX_RESULTS       (4u)
#define PT_QR_PAYLOAD_SIZE      (8896u)

typedef struct {
    bool initialized;
    bool opened;
    bool owns_camera;
    volatile bool running;
    bool config_event_posted;
    beken_thread_t thread;
    uint32_t frame_index;
    uint8_t *frame;
    zbar_qr_context_t *decoder;
    zbar_qr_result_t results[PT_QR_MAX_RESULTS];
    uint8_t *payloads;
} pt_qr_provision_service_ctx_t;

static pt_qr_provision_service_ctx_t s_qr_service;

static void pt_qr_provision_service_free_config(pt_provision_config_t *config)
{
    if (config == NULL) {
        return;
    }

    os_memset(config, 0, sizeof(*config));
    os_free(config);
}

static void pt_qr_provision_service_post_config_ready(
    pt_provision_config_t *config)
{
    bk_err_t ret;

    if (config == NULL) {
        return;
    }

    ret = pt_state_machine_post_event(PT_EVT_PROVISION_CONFIG_READY,
                                      BK_OK,
                                      config,
                                      sizeof(*config));

    if (ret != BK_OK) {
        LOGW("post state event %s failed: %d\r\n",
             pt_state_machine_event_name(PT_EVT_PROVISION_CONFIG_READY), ret);
    }
    pt_qr_provision_service_free_config(config);
}

static bk_err_t pt_qr_provision_service_save_string(char *dst,
                                                    size_t dst_len,
                                                    const char *src,
                                                    const char *name)
{
    size_t src_len;

    if (dst == NULL || dst_len == 0 || src == NULL) {
        return BK_ERR_PARAM;
    }

    src_len = os_strlen(src);
    if (src_len >= dst_len) {
        LOGE("%s too long, len=%u max=%u\r\n",
             name, (unsigned int)src_len, (unsigned int)(dst_len - 1));
        return BK_ERR_PARAM;
    }

    os_memset(dst, 0, dst_len);
    os_memcpy(dst, src, src_len);
    return BK_OK;
}

static const char *pt_qr_provision_service_get_json_string(cJSON *object,
                                                           const char *name)
{
    cJSON *item;

    if (object == NULL || name == NULL) {
        return NULL;
    }

    item = cJSON_GetObjectItem(object, name);
    if (item == NULL || !cJSON_IsString(item) || item->valuestring == NULL) {
        return NULL;
    }

    return item->valuestring;
}

static pt_provision_config_t *pt_qr_provision_service_parse_config(
    const uint8_t *payload,
    uint32_t payload_len)
{
    char *json = NULL;
    cJSON *root = NULL;
    cJSON *version = NULL;
    const char *code;
    const char *url;
    const char *ssid;
    const char *password;
    pt_provision_config_t *config = NULL;

    if (payload == NULL || payload_len == 0) {
        return NULL;
    }

    json = (char *)os_malloc(payload_len + 1);
    if (json == NULL) {
        LOGE("malloc QR json failed, len=%u\r\n",
             (unsigned int)payload_len);
        return NULL;
    }
    os_memcpy(json, payload, payload_len);
    json[payload_len] = '\0';

    root = cJSON_Parse(json);
    if (root == NULL || !cJSON_IsObject(root)) {
        LOGW("ignore non-json QR payload\r\n");
        goto out;
    }

    ssid = pt_qr_provision_service_get_json_string(root, "s");
    password = pt_qr_provision_service_get_json_string(root, "p");
    code = pt_qr_provision_service_get_json_string(root, "id");
    url = pt_qr_provision_service_get_json_string(root, "url");
    if (ssid == NULL || ssid[0] == '\0' ||
        password == NULL ||
        code == NULL || code[0] == '\0' ||
        url == NULL || url[0] == '\0') {
        LOGW("QR provision payload missing s/p/id/url\r\n");
        goto out;
    }

    config = (pt_provision_config_t *)os_malloc(sizeof(*config));
    if (config == NULL) {
        LOGE("malloc provision config failed\r\n");
        goto out;
    }
    os_memset(config, 0, sizeof(*config));

    version = cJSON_GetObjectItem(root, "v");
    if (version != NULL && cJSON_IsNumber(version)) {
        config->provision_version = version->valueint;
    }

    if (pt_qr_provision_service_save_string(config->wifi_ssid,
                                            sizeof(config->wifi_ssid),
                                            ssid,
                                            "wifi_ssid") != BK_OK ||
        pt_qr_provision_service_save_string(config->wifi_password,
                                            sizeof(config->wifi_password),
                                            password,
                                            "wifi_password") != BK_OK ||
        pt_qr_provision_service_save_string(config->provision_code,
                                            sizeof(config->provision_code),
                                            code,
                                            "provision_code") != BK_OK ||
        pt_qr_provision_service_save_string(config->provision_url,
                                            sizeof(config->provision_url),
                                            url,
                                            "provision_url") != BK_OK) {
        pt_qr_provision_service_free_config(config);
        config = NULL;
        goto out;
    }

    LOGI("QR provision config parsed v=%d code=%s ssid=%s url=%s\r\n",
         config->provision_version,
         config->provision_code,
         config->wifi_ssid,
         config->provision_url);

out:
    if (root != NULL) {
        cJSON_Delete(root);
    }
    if (json != NULL) {
        os_memset(json, 0, payload_len + 1);
        os_free(json);
    }
    return config;
}

static bk_err_t pt_qr_provision_service_camera_open(void)
{
    camera_board_config_t *config = app_camera_board_config_get();
    bk_isp_camera_ctlr_handle_t handle;
    int ret;

    if (config == NULL) {
        return BK_ERR_STATE;
    }

    config->isp.sp_enable = true;
    config->isp.sp_flexa = false;
    config->isp.sp_width = PT_QR_WIDTH;
    config->isp.sp_height = PT_QR_HEIGHT;
    config->isp.sp_format = PT_QR_FORMAT;

    if (app_isp_handle_get() == NULL) {
        ret = app_isp_mipi_camera_sp_turn_on(config);
        if (ret == BK_OK) {
            s_qr_service.owns_camera = true;
        } else {
            LOGE("open SP-only MIPI camera failed: %d\r\n", ret);
        }
        return ret;
    }

    handle = app_isp_camera_ctlr_handle_get();
    if (handle != NULL &&
        bk_isp_camera_channel_state_get(handle, APP_ISP_SP_CHN_ID) ==
            ISP_CHANNEL_STATE_TURN_ON) {
        return BK_OK;
    }

    ret = app_isp_camera_sp_channel_turn_on(config);
    if (ret != BK_OK) {
        LOGE("open ISP SP channel failed: %d\r\n", ret);
    }
    return ret;
}

static bk_err_t pt_qr_provision_service_open_buffers(void)
{
    size_t payloads_size = PT_QR_MAX_RESULTS * PT_QR_PAYLOAD_SIZE;

    s_qr_service.frame = bk_frame_buffer_malloc(MEM_SLAB_HEAP_UNCODED,
                                                PT_QR_FRAME_BYTES);
    if (s_qr_service.frame == NULL) {
        LOGE("malloc QR frame failed, size=%u\r\n",
             (unsigned int)PT_QR_FRAME_BYTES);
        return BK_ERR_NO_MEM;
    }

    s_qr_service.payloads = bk_frame_buffer_malloc(MEM_SLAB_HEAP_UNCODED,
                                                   payloads_size);
    if (s_qr_service.payloads == NULL) {
        LOGE("malloc QR payload buffers failed, size=%u\r\n",
             (unsigned int)payloads_size);
        return BK_ERR_NO_MEM;
    }

    for (uint32_t i = 0; i < PT_QR_MAX_RESULTS; i++) {
        s_qr_service.results[i].payload =
            s_qr_service.payloads + i * PT_QR_PAYLOAD_SIZE;
        s_qr_service.results[i].payload_capacity = PT_QR_PAYLOAD_SIZE;
        s_qr_service.results[i].payload_len = 0;
    }

    /* zbar's per-frame binarization buffer (640x360 = 225KB) goes to the
     * PSRAM uncoded slab (MEM_SLAB_HEAP_UNCODED): the internal SRAM heap is
     * too small and Wi-Fi/MQTT allocations would make it fail. */
    zbar_qr_set_mem_type(ZBAR_QR_MEM_TYPE_PSRAM_UNCODED);

    s_qr_service.decoder = zbar_qr_create();
    if (s_qr_service.decoder == NULL) {
        LOGE("zbar_qr_create failed\r\n");
        return BK_ERR_NO_MEM;
    }

    LOGI("QR input ready: SP %ux%u NV12 frame=%u gray=%u\r\n",
         (unsigned int)PT_QR_WIDTH,
         (unsigned int)PT_QR_HEIGHT,
         (unsigned int)PT_QR_FRAME_BYTES,
         (unsigned int)PT_QR_GRAY_SIZE);
    return BK_OK;
}

static void pt_qr_provision_service_free_resources(void)
{
    if (s_qr_service.decoder != NULL) {
        zbar_qr_destroy(s_qr_service.decoder);
        s_qr_service.decoder = NULL;
    }
    if (s_qr_service.payloads != NULL) {
        bk_frame_buffer_free(s_qr_service.payloads);
        s_qr_service.payloads = NULL;
    }
    if (s_qr_service.frame != NULL) {
        bk_frame_buffer_free(s_qr_service.frame);
        s_qr_service.frame = NULL;
    }
}

static void pt_qr_provision_service_log_result(int count)
{
    for (int i = 0; i < count; i++) {
        const zbar_qr_result_t *result = &s_qr_service.results[i];

        LOGI("QR[%d] len=%u data=%.*s\r\n",
             i,
             (unsigned int)result->payload_len,
             (int)result->payload_len,
             (const char *)result->payload);
    }
}

static void pt_qr_provision_service_process_frame(void)
{
    int count = zbar_qr_scan(s_qr_service.decoder,
                             s_qr_service.frame,
                             PT_QR_WIDTH,
                             PT_QR_HEIGHT,
                             PT_QR_WIDTH,
                             s_qr_service.results,
                             PT_QR_MAX_RESULTS);

    s_qr_service.frame_index++;
    if (count < 0) {
        LOGW("zbar scan failed=%d\r\n", count);
        return;
    }
    if (count == 0) {
        return;
    }

    LOGI("frame=%u found %d QR code(s)\r\n",
         (unsigned int)s_qr_service.frame_index, count);
    pt_qr_provision_service_log_result(count);

    if (!s_qr_service.config_event_posted) {
        pt_provision_config_t *config = NULL;

        for (int i = 0; i < count; i++) {
            config = pt_qr_provision_service_parse_config(
                s_qr_service.results[i].payload,
                s_qr_service.results[i].payload_len);
            if (config != NULL) {
                break;
            }
        }

        if (config == NULL) {
            return;
        }

        s_qr_service.config_event_posted = true;
        pt_qr_provision_service_post_config_ready(config);
    }
}

static void pt_qr_provision_service_task(void *arg)
{
    (void)arg;

    LOGI("QR provision SP thread start\r\n");
    while (s_qr_service.running) {
        int ret = app_isp_camera_channel_read(APP_ISP_SP_CHN_ID,
                                              s_qr_service.frame,
                                              PT_QR_FRAME_BYTES,
                                              PT_QR_READ_TIMEOUT_MS);

        if (ret != BK_OK) {
            if (s_qr_service.running) {
                LOGE("read ISP SP frame failed: %d\r\n", ret);
                rtos_delay_milliseconds(10);
            }
            continue;
        }

        pt_qr_provision_service_process_frame();
        rtos_delay_milliseconds(PT_QR_SCAN_INTERVAL_MS);
    }

    LOGI("QR provision SP thread exit, frames=%u\r\n",
         (unsigned int)s_qr_service.frame_index);
    s_qr_service.thread = NULL;
    rtos_delete_thread(NULL);
}

static bk_err_t pt_qr_provision_service_start(void)
{
    bk_err_t ret;

    if (s_qr_service.opened) {
        LOGW("QR provision already started\r\n");
        return BK_OK;
    }

    os_memset(&s_qr_service, 0, sizeof(s_qr_service));
    s_qr_service.initialized = true;

    ret = pt_qr_provision_service_camera_open();
    if (ret != BK_OK) {
        goto error;
    }

    ret = pt_qr_provision_service_open_buffers();
    if (ret != BK_OK) {
        goto error;
    }

    s_qr_service.running = true;
    ret = rtos_create_thread(&s_qr_service.thread,
                             BEKEN_DEFAULT_WORKER_PRIORITY,
                             "pt_qr",
                             (beken_thread_function_t)pt_qr_provision_service_task,
                             PT_QR_THREAD_STACK_SIZE,
                             NULL);
    if (ret != BK_OK) {
        LOGE("create QR provision thread failed: %d\r\n", ret);
        s_qr_service.running = false;
        goto error;
    }

    s_qr_service.opened = true;
    LOGI("QR provision started on SP %ux%u\r\n",
         (unsigned int)PT_QR_WIDTH, (unsigned int)PT_QR_HEIGHT);
    return BK_OK;

error:
    (void)pt_qr_provision_service_deinit();
    LOGE("QR provision start failed: %d\r\n", ret);
    return ret;
}

static bk_err_t pt_qr_provision_service_stop(void)
{
    bool had_opened = s_qr_service.opened;

    if (s_qr_service.thread != NULL) {
        s_qr_service.running = false;
        while (s_qr_service.thread != NULL) {
            rtos_delay_milliseconds(10);
        }
    }

    pt_qr_provision_service_free_resources();
    if (s_qr_service.owns_camera && app_isp_handle_get() != NULL) {
        int ret = app_isp_camera_turn_off();

        if (ret != BK_OK) {
            LOGE("turn off QR camera failed: %d\r\n", ret);
            return ret;
        }
    }

    os_memset(&s_qr_service, 0, sizeof(s_qr_service));
    s_qr_service.initialized = true;
    if (had_opened) {
        LOGI("QR provision stopped\r\n");
    }
    return BK_OK;
}

bk_err_t pt_qr_provision_service_init(void)
{
    if (s_qr_service.initialized) {
        return BK_OK;
    }

    os_memset(&s_qr_service, 0, sizeof(s_qr_service));
    s_qr_service.initialized = true;
    LOGI("init\r\n");
    return BK_OK;
}

bk_err_t pt_qr_provision_service_deinit(void)
{
    if (!s_qr_service.initialized) {
        return BK_OK;
    }

    (void)pt_qr_provision_service_stop();
    os_memset(&s_qr_service, 0, sizeof(s_qr_service));
    return BK_OK;
}

bk_err_t pt_qr_provision_service_handle(const pt_command_t *cmd)
{
    if (!s_qr_service.initialized) {
        return BK_ERR_STATE;
    }
    if (cmd == NULL || cmd->target != PT_SERVICE_QR_PROVISION) {
        return BK_ERR_PARAM;
    }

    switch (cmd->id) {
    case PT_CMD_QR_PROVISION_START:
        return pt_qr_provision_service_start();

    case PT_CMD_QR_PROVISION_STOP:
        return pt_qr_provision_service_stop();

    default:
        LOGW("unhandled cmd=%d\r\n", cmd->id);
        break;
    }

    return BK_OK;
}

bool pt_qr_provision_service_is_running(void)
{
    return s_qr_service.initialized && s_qr_service.opened;
}
