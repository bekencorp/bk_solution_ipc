#include <os/mem.h>
#include <os/str.h>
#include <os/os.h>
#include <time.h>
#include "doorbell_comm.h"

#include "doorbell_cmd.h"
#include "doorbell_devices.h"
#include "network_transfer.h"
#include "modules/wifi.h"
#include "app_camera.h"
#include "app_display.h"
#include "app_codec.h"
#include "app_gpu.h"
#include "app_jpeg_decode.h"
#include <components/bk_uvc_camera_types.h>
#include "mds_img_manager.h"
#include <lcd/lcd_mipi_hx8399c_1080x1920.h>
#include "devices_mgmt.h"
#include "h264_stream_hub.h"
#include "h264_frame_pump.h"
#include <sys_types.h>
#include <modules/pm.h>
#if CONFIG_MDS_SNAPSHOT || CONFIG_H264_QP_PRESET_QUALITY || CONFIG_H264_QP_PRESET_FIXED_QP || CONFIG_H264_QP_PRESET_BALANCED || CONFIG_H264_QP_PRESET_ANTI_STUTTER || CONFIG_H264_QP_PRESET_LAN_HD
#include <components/bk_encode/bk_h264_encode_ctlr.h>
#endif
#ifdef CONFIG_MDS_SNAPSHOT
#include "bk_snapshot.h"
#include "bk_snapshot_sw.h"
#endif
#include <driver/aon_rtc.h>
#if CONFIG_VIDEO_OSD
#include "video_osd.h"
#endif
#if CONFIG_INTEGRATION_DOORBELL_KVS
#include "doorbell_kvs_network_transfer.h"
#endif
#if CONFIG_BK_H264E_DEBUG_SEI
#include "components/bk_encode/bk_h264_debug_sei.h"
#if CONFIG_L2_CACHE_ENABLE || CONFIG_DCACHE
#include "cache.h"
#endif
#endif
#define TAG "db-device"

#define LOGI(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)
#define LOGD(...) BK_LOGD(TAG, ##__VA_ARGS__)
#define LOGV(...) BK_LOGV(TAG, ##__VA_ARGS__)

#if CONFIG_PTZ_CAMERA_3DNR_SUPPORT
/*
 * Runtime 3DNR mode gate (session-level pipeline selection).
 *
 * Read once per camera turn-on and latched into s_session_3dnr below, so the
 * teardown paths (turn_off / turn_on error rollback) always remove whichever
 * pipeline this session actually built: a flag change during a live preview
 * takes effect at the next session. Provided by the project (RAM-only, like
 * every other APK setting, default off = stock flexa path). The weak default
 * keeps every project linking smart_ipc without the 3DNR framework on the
 * stock flexa path.
 */
__attribute__((weak)) bool pt_3dnr_mode_enabled(void)
{
    return false;
}

static bool s_session_3dnr = false;
#endif /* CONFIG_PTZ_CAMERA_3DNR_SUPPORT */

typedef enum
{
    LCD_STATUS_CLOSE,
    LCD_STATUS_OPEN,
    LCD_STATUS_UNKNOWN,
} lcd_status_t;

db_device_info_t *db_device_info = NULL;

#if CONFIG_VIDEO_OSD
#define DOORBELL_OSD_MIN_NTP_EPOCH 1704067200L /* 2024-01-01 00:00:00 */
#define DOORBELL_OSD_RETRY_MS 5000U

static beken2_timer_t s_osd_retry_timer;
static bool s_osd_retry_timer_inited = false;
static bool s_osd_wait_logged = false;
static void *s_osd_pending_enc = NULL;

static void doorbell_video_osd_try(void);

static void doorbell_video_osd_retry_cb(void *larg, void *rarg)
{
    (void)larg;
    (void)rarg;
    doorbell_video_osd_try();
}

static void doorbell_video_osd_schedule_retry(void)
{
    bk_err_t ret;

    if (s_osd_retry_timer_inited) {
        ret = rtos_oneshot_reload_timer_ex(&s_osd_retry_timer,
                                           DOORBELL_OSD_RETRY_MS,
                                           doorbell_video_osd_retry_cb,
                                           NULL, NULL);
    } else {
        ret = rtos_init_oneshot_timer(&s_osd_retry_timer,
                                      DOORBELL_OSD_RETRY_MS,
                                      doorbell_video_osd_retry_cb,
                                      NULL, NULL);
        if (ret == BK_OK) {
            s_osd_retry_timer_inited = true;
            ret = rtos_start_oneshot_timer(&s_osd_retry_timer);
        }
    }
    if (ret != BK_OK) {
        LOGW("start OSD retry timer failed: %d\n", ret);
    }
}

static void doorbell_video_osd_try(void)
{
    struct timeval tv = {0};
    struct tm tm_info = {0};
    time_t now;
    char datetime[32];

    if (s_osd_pending_enc == NULL) {
        return;
    }

    /* Keep retrying periodically while NTP is not ready (matching the retry
     * policy of ntp_sync_task itself), so the time OSD is not lost forever
     * when H264/camera becomes ready before NTP at boot. */
    if (bk_rtc_gettimeofday(&tv, NULL) != BK_OK ||
        tv.tv_sec < DOORBELL_OSD_MIN_NTP_EPOCH) {
        if (!s_osd_wait_logged) {
            LOGW("time OSD waiting for NTP, retry every %ums\n",
                 (unsigned)DOORBELL_OSD_RETRY_MS);
            s_osd_wait_logged = true;
        }
        doorbell_video_osd_schedule_retry();
        return;
    }

    now = (time_t)tv.tv_sec;
    if (localtime_r(&now, &tm_info) == NULL) {
        LOGW("skip time OSD: invalid RTC time\n");
        return;
    }

    os_snprintf(datetime, sizeof(datetime), "%04d-%02d-%02d %02d:%02d:%02d",
                tm_info.tm_year + 1900, tm_info.tm_mon + 1, tm_info.tm_mday,
                tm_info.tm_hour, tm_info.tm_min, tm_info.tm_sec);

    if (video_osd_time_on((bk_h264_encode_ctlr_handle_t)s_osd_pending_enc,
                          datetime) != AVDK_ERR_OK) {
        LOGE("start time OSD failed\n");
        return;
    }

    s_osd_pending_enc = NULL;
    s_osd_wait_logged = false;
    if (s_osd_retry_timer_inited &&
        rtos_is_oneshot_timer_running(&s_osd_retry_timer)) {
        (void)rtos_stop_oneshot_timer(&s_osd_retry_timer);
    }
    LOGI("time osd on, seed=%s\n", datetime);
}

void doorbell_video_osd_start(void *encode_handle)
{
    if (encode_handle == NULL) {
        LOGW("skip time OSD: encoder is not ready\n");
        return;
    }
    /* Record the encoder handle pending OSD overlay; applied immediately once
     * the RTC time is valid, otherwise retried periodically. */
    s_osd_pending_enc = encode_handle;
    doorbell_video_osd_try();
}

void doorbell_video_osd_stop(void)
{
    s_osd_pending_enc = NULL;
    s_osd_wait_logged = false;
    if (s_osd_retry_timer_inited &&
        rtos_is_oneshot_timer_running(&s_osd_retry_timer)) {
        (void)rtos_stop_oneshot_timer(&s_osd_retry_timer);
    }
    video_osd_time_off();
}
#endif

#if CONFIG_H264_QP_PRESET_QUALITY || CONFIG_H264_QP_PRESET_FIXED_QP || CONFIG_H264_QP_PRESET_BALANCED || CONFIG_H264_QP_PRESET_ANTI_STUTTER || CONFIG_H264_QP_PRESET_LAN_HD
static bk_err_t doorbell_apply_h264_qp_preset(void *encode_handle)
{
    bk_h264_encode_rate_ctrl_t rate_ctrl = {0};
    const char *preset_name = NULL;
    avdk_err_t ret;

    if (encode_handle == NULL)
    {
        return BK_ERR_PARAM;
    }

#if CONFIG_H264_QP_PRESET_QUALITY
    preset_name = "quality";
    rate_ctrl.bitrate = 2000000;
    rate_ctrl.qp_min_i = 20;
    rate_ctrl.qp_max_i = 40;
    rate_ctrl.qp_min_p = 24;
    rate_ctrl.qp_max_p = 40;
#elif CONFIG_H264_QP_PRESET_FIXED_QP
    preset_name = "fixed-qp";
    rate_ctrl.bitrate = 0;
    rate_ctrl.qp_min_i = 21;
    rate_ctrl.qp_max_i = 21;
    rate_ctrl.qp_min_p = 26;
    rate_ctrl.qp_max_p = 26;
#elif CONFIG_H264_QP_PRESET_BALANCED
    preset_name = "balanced";
    rate_ctrl.bitrate = 1500000;
    rate_ctrl.qp_min_i = 26;
    rate_ctrl.qp_max_i = 43;
    rate_ctrl.qp_min_p = 34;
    rate_ctrl.qp_max_p = 43;
#elif CONFIG_H264_QP_PRESET_ANTI_STUTTER
    preset_name = "anti-stutter";
    rate_ctrl.bitrate = 1200000;
    rate_ctrl.qp_min_i = 24;
    rate_ctrl.qp_max_i = 45;
    rate_ctrl.qp_min_p = 28;
    rate_ctrl.qp_max_p = 48;
#elif CONFIG_H264_QP_PRESET_LAN_HD
    preset_name = "lan-hd";
    rate_ctrl.bitrate = 3000000;
    rate_ctrl.qp_min_i = 18;
    rate_ctrl.qp_max_i = 36;
    rate_ctrl.qp_min_p = 22;
    rate_ctrl.qp_max_p = 38;
#endif

    ret = bk_h264_encode_set_rate_ctrl((bk_h264_encode_ctlr_handle_t)encode_handle, &rate_ctrl);
    if (ret != AVDK_ERR_OK)
    {
        LOGE("%s, apply h264 qp preset failed, ret = %d\n", __func__, ret);
        return BK_FAIL;
    }

    LOGI("h264 qp preset %s: bitrate=%u i=[%u,%u] p=[%u,%u]\n",
         preset_name, rate_ctrl.bitrate, rate_ctrl.qp_min_i, rate_ctrl.qp_max_i,
         rate_ctrl.qp_min_p, rate_ctrl.qp_max_p);

    return BK_OK;
}
#endif

typedef struct
{
    uint8_t enable;
    uint8_t port_id;
    bk_image_format_t img_format;
    beken_semaphore_t sem;
    beken_thread_t transfer_thread;
} db_trans_cfg_t;
static db_trans_cfg_t *s_db_trans_cfg = NULL;

static bk_err_t doorbell_h264_hub_start(void)
{
    bk_err_t ret = h264_stream_hub_init(
        H264_STREAM_HUB_DEFAULT_CAPACITY_BYTES,
        H264_STREAM_HUB_DEFAULT_MAX_NODES,
        CONFIG_BK_ENCODER_H264_MAX_OUTPUT_BUFFER);
    if (ret != BK_OK)
    {
        LOGE("h264 hub init failed: %d\n", ret);
        return ret;
    }
    ret = h264_frame_pump_start();
    if (ret != BK_OK)
    {
        LOGE("h264 pump start failed: %d\n", ret);
        (void)h264_stream_hub_deinit();
    }
    return ret;
}

static void doorbell_h264_hub_stop(void)
{
    bk_err_t ret;

    (void)h264_frame_pump_stop();
    ret = h264_stream_hub_deinit();
    if (ret != BK_OK)
    {
        LOGE("h264 hub deinit failed: %d\n", ret);
    }
}

int doorbell_get_supported_camera_devices(int opcode)
{
    db_evt_head_t *evt = psram_malloc(sizeof(db_evt_head_t) + DEVICE_RESPONSE_SIZE);
    char *p = (char *)(evt + 1);

    evt->opcode = opcode;
    evt->status = EVT_STATUS_OK;
    evt->flags = EVT_FLAGS_CONTINUE;

    LOGD("DBCMD_GET_CAMERA_SUPPORTED_DEVICES\n");

    os_memset(p, 0, DEVICE_RESPONSE_SIZE);

    sprintf(p, "{\"name\": \"%s\", \"id\": \"%d\", \"type\": \"UVC\", \"ppi\":[\"%dX%d\"]}",
            "UVC", UVC_DEVICE_ID, 1920, 1080);
    evt->length = CHECK_ENDIAN_UINT16(strlen(p));
    evt->flags = EVT_FLAGS_COMPLETE;

    ntwk_trans_ctrl_send((uint8_t *)evt, sizeof(db_evt_head_t) + evt->length);

    os_free(evt);

    return 0;
}

int doorbell_get_supported_lcd_devices(int opcode)
{
    db_evt_head_t *evt = psram_malloc(sizeof(db_evt_head_t) + DEVICE_RESPONSE_SIZE);
    char *p = (char *)(evt + 1);

    evt->opcode = opcode;
    evt->status = EVT_STATUS_OK;
    evt->flags = EVT_FLAGS_CONTINUE;

    LOGD("DBCMD_GET_LCD_SUPPORTED_DEVICES\n");

    // sprintf(p, "{\"name\": \"%s\", \"id\": \"%d\", \"type\": \"%s\", \"ppi\":\"%dX%d\"}",
    //     "aml01", LCD_PANEL_AML01, "rgb", 720, 1280);

    evt->length = CHECK_ENDIAN_UINT16(strlen(p));

    evt->flags = EVT_FLAGS_COMPLETE;
    ntwk_trans_ctrl_send((uint8_t *)evt, sizeof(db_evt_head_t) + evt->length);

    os_free(evt);

    return 0;
}

int doorbell_get_lcd_status(int opcode)
{
    uint32_t lcd_status = db_device_info->lcd_enable ? LCD_STATUS_OPEN : LCD_STATUS_CLOSE;

    db_evt_head_t *evt = psram_malloc(sizeof(db_evt_head_t) + DEVICE_RESPONSE_SIZE);
    char *p = (char *)(evt + 1);

    evt->opcode = opcode;
    evt->status = EVT_STATUS_OK;
    evt->flags = EVT_FLAGS_CONTINUE;

    LOGD("DBCMD_GET_LCD_STATUS\n");
    os_memset(p, 0, DEVICE_RESPONSE_SIZE);

    if (lcd_status != LCD_STATUS_CLOSE && lcd_status != LCD_STATUS_OPEN)
    {
        lcd_status = LCD_STATUS_UNKNOWN;
    }
    sprintf(p, "{\"status\": \"%u\"}", lcd_status);
    LOGD("dump: %s\n", p);
    evt->length = CHECK_ENDIAN_UINT16(strlen(p));

    evt->flags = EVT_FLAGS_COMPLETE;

    ntwk_trans_ctrl_send((uint8_t *)evt, sizeof(db_evt_head_t) + evt->length);

    os_free(evt);

    return 0;
}

#if CONFIG_VG_LITE_GPU
static int gpu_pipeline_attach(db_device_info_t *info)
{
    int ret;

    if (info == NULL)
    {
        return BK_FAIL;
    }
    if (info->gpu_handle != NULL)
    {
        return BK_OK;
    }

    display_source_t *src = devices_mgmt_get_display_source();
    if (src == NULL)
    {
        LOGE("%s, display_source not found\n", __func__);
        return BK_FAIL;
    }

    if (src->id == DISPLAY_STREAM_ID_MIPI_CSI)
    {
        if (info->isp_handle == NULL)
        {
            LOGE("%s, isp_handle is NULL\n", __func__);
            return BK_FAIL;
        }

        ret = app_gpu_turn_on(app_gpu_board_config_get());
        if (ret != BK_OK)
        {
            LOGE("%s, app_gpu_turn_on failed, ret = %d\n", __func__, ret);
            return ret;
        }

        info->gpu_handle = app_gpu_handle_get();
        if (info->gpu_handle == NULL)
        {
            LOGE("%s, app_gpu_handle_get failed\n", __func__);
            return BK_FAIL;
        }

        ret = bk_flexa_isp_gpu_bond_start(&info->gpu_bond, info->isp_handle, info->gpu_handle);
        if (ret != BK_OK)
        {
            LOGE("%s, bk_flexa_isp_gpu_bond_start failed, ret = %d\n", __func__, ret);
            (void)app_gpu_turn_off(info->gpu_handle);
            info->gpu_handle = NULL;
            return ret;
        }
    }
    else
    {
#ifdef CONFIG_USB_CAMERA
        if (info->decode_handle == NULL)
        {
            LOGE("%s, decode_handle is NULL\n", __func__);
            return BK_FAIL;
        }

        app_uvc_device_t *uvc_device = devices_mgmt_get_uvc_device(0);
        if (uvc_device == NULL)
        {
            LOGE("%s, uvc_device not found\n", __func__);
            return BK_FAIL;
        }

        display_board_config_t *display_board = app_display_board_config_get();
        if (display_board != NULL && display_board->mipi.panel != NULL)
        {
            gpu_board_config_t *gpu_board = app_gpu_board_config_get();
            if (gpu_board != NULL &&
                (uvc_device->width != display_board->mipi.panel->timing.h_size ||
                 uvc_device->height != display_board->mipi.panel->timing.v_size))
            {
                gpu_board->flexa.scale = true;
            }
        }

        ret = app_gpu_v2_turn_on(uvc_device->width, uvc_device->height);
        if (ret != BK_OK)
        {
            LOGE("%s, app_gpu_v2_turn_on failed, ret = %d\n", __func__, ret);
            return ret;
        }

        info->gpu_handle = app_gpu_handle_get();
        if (info->gpu_handle == NULL)
        {
            LOGE("%s, app_gpu_handle_get failed\n", __func__);
            return BK_FAIL;
        }

        ret = bk_flexa_mjpegd_gpu_bond_start(&info->gpu_bond, info->decode_handle, info->gpu_handle);
        if (ret != BK_OK)
        {
            LOGE("%s, bk_flexa_mjpegd_gpu_bond_start failed, ret = %d\n", __func__, ret);
            (void)app_gpu_turn_off(info->gpu_handle);
            info->gpu_handle = NULL;
            return ret;
        }
#else
        LOGE("%s, UVC source but CONFIG_USB_CAMERA not enabled\n", __func__);
        return BK_FAIL;
#endif
    }

    return BK_OK;
}

static int gpu_pipeline_detach(db_device_info_t *info)
{
    if (info == NULL)
    {
        LOGE("%s, info is NULL\n", __func__);
        return BK_FAIL;
    }

    if (info->gpu_bond != NULL)
    {
        display_source_t *src = devices_mgmt_get_display_source();
        if (src != NULL && src->id == DISPLAY_STREAM_ID_MIPI_CSI)
        {
            bk_flexa_isp_gpu_bond_stop(info->gpu_bond);
        }
        else
        {
#ifdef CONFIG_USB_CAMERA
            bk_flexa_mjpegd_gpu_bond_stop(info->gpu_bond);
#endif
        }
        info->gpu_bond = NULL;
    }

    if (info->gpu_handle != NULL)
    {
        avdk_err_t off_ret = app_gpu_turn_off(info->gpu_handle);
        if (off_ret != BK_OK)
        {
            LOGE("%s, app_gpu_turn_off failed, ret = %d\n", __func__, off_ret);
        }
        info->gpu_handle = NULL;
    }

    return BK_OK;
}
#else
static int gpu_pipeline_attach(db_device_info_t *info)
{
    (void)info;
    return BK_ERR_NOT_SUPPORT;
}

static int gpu_pipeline_detach(db_device_info_t *info)
{
    (void)info;
    return BK_OK;
}
#endif

int doorbell_camera_turn_on(camera_parameters_t *parameters)
{
    bk_err_t ret = BK_FAIL;
    LOGD("%s, id: %d, %d X %d, format: %d, Protocol: %d\n", __func__,
         parameters->id, parameters->width, parameters->height,
         parameters->format, parameters->protocol);

    db_device_info_t *info = db_device_info;
    if (info == NULL)
    {
        LOGE("%s, info not init  %d\n", __func__, __LINE__);
        return ret;
    }

    if (info->video_enable)
    {
        LOGE("%s, already open %d\n", __func__, __LINE__);
        ret = BK_OK;
        return ret;
    }

    info->camera_id = parameters->id;
    if (parameters->format)
    {
        info->transfer_format = BK_IMAGE_FORMAT_H264;
    }
    else
    {
        info->transfer_format = BK_IMAGE_FORMAT_MJPEG;
    }
    if (parameters->id == UVC_DEVICE_ID)
    {
#ifdef CONFIG_USB_CAMERA
        camera_parameters_ext_t ext_parameters = {
            .camera_width = parameters->width,
            .camera_height = parameters->height,
            .camera_out_format = parameters->format,
            .port = 1,
        };
        ret = app_uvc_turn_on(&ext_parameters);
        if (ret != BK_OK)
        {
            LOGE("%s, app_uvc_turn_on failed, ret = %d\n", __func__, ret);
            goto err;
        }

        ret = app_jpeg_decode_open(parameters->width, parameters->height, BK_IMAGE_FORMAT_MJPEG, 1);
        if (ret != BK_OK)
        {
            LOGE("%s, decode_test_open failed, ret = %d\n", __func__, ret);
            goto err;
        }
        ret = app_jpeg_decode_get_handle(&info->decode_handle);
        if (ret != BK_OK)
        {
            LOGE("%s, app_jpeg_decode_get_handle failed, ret = %d\n", __func__, ret);
            goto err;
        }
        ret = app_h264_encode_open(parameters->width, parameters->height);
        if (ret != BK_OK)
        {
            LOGE("%s, h264_encode_open failed, ret = %d\n", __func__, ret);
            goto err;
        }

        ret = app_h264_encode_get_handle(&info->encode_handle);
        if (ret != BK_OK)
        {
            LOGE("%s, app_h264_encode_get_handle failed, ret = %d\n", __func__, ret);
            goto err;
        }

#if CONFIG_H264_QP_PRESET_QUALITY || CONFIG_H264_QP_PRESET_FIXED_QP || CONFIG_H264_QP_PRESET_BALANCED || CONFIG_H264_QP_PRESET_ANTI_STUTTER || CONFIG_H264_QP_PRESET_LAN_HD
        ret = doorbell_apply_h264_qp_preset(info->encode_handle);
        if (ret != BK_OK)
        {
            goto err;
        }
#endif

        LOGI("%s %d decode_handle = %p, encode_handle = %p\r\n", __func__, __LINE__, info->decode_handle, info->encode_handle);

        ret = doorbell_h264_hub_start();
        if (ret != BK_OK)
        {
            goto err;
        }

        ret = bk_flexa_mjpegd_h264e_bond_start(&info->h264e_bond, info->decode_handle, info->encode_handle);
        if (ret != BK_OK)
        {
            LOGE("%s, bk_flexa_mjpegd_h264e_bond_start failed, ret = %d\n", __func__, ret);
            goto err;
        }

        if (info->lcd_enable) {
            ret = gpu_pipeline_attach(info);
            if (ret != BK_OK) {
                LOGE("%s, gpu_pipeline_attach failed, ret = %d\n", __func__, ret);
                goto err;
            }
        }
#endif
    }
    else
    {
        ret = app_isp_mipi_camera_turn_on(app_camera_board_config_get());
        if (ret != BK_OK)
        {
            LOGE("app_isp_mipi_camera_turn_on failed: %d\n", ret);
            goto err;
        }

        ret = devices_mgmt_set_display_source(DISPLAY_STREAM_ID_MIPI_CSI, NULL);

        if (ret != BK_OK)
        {
            LOGE("devices_mgmt_set_display_source failed\n");
            goto err;
        }

#if CONFIG_PTZ_CAMERA_3DNR_SUPPORT
        /*
         * Session-level mode gate: latch the current flag so turn_off and the
         * error rollback below tear down whichever pipeline is built here.
         */
        s_session_3dnr = pt_3dnr_mode_enabled();

        if (s_session_3dnr)
        {
            /*
             * 3DNR frame path: a project-local bring-up creates a frame-mode
             * H264 encoder and starts a zero-copy temporal-NDR bond (which
             * takes over the MP channel), replacing the stock flexa encoder +
             * flexa ISP->H264 bond below.
             */
            extern int pt_camera_frame_codec_bond_start(void);

            info->isp_handle = app_isp_handle_get();
            if (info->isp_handle == NULL) {
                LOGE("%s, app_isp_handle_get failed\n", __func__);
                goto err;
            }

            ret = pt_camera_frame_codec_bond_start();
            if (ret != BK_OK) {
                LOGE("%s, pt_camera_frame_codec_bond_start failed, ret = %d\n", __func__, ret);
                goto err;
            }
        }
        else
#endif
        {
            ret = app_h264e_turn_on();

            if (ret != BK_OK)
            {
                LOGE("app_h264e_turn_on failed\n");
                goto err;
            }

            info->isp_handle = app_isp_handle_get();
            if (info->isp_handle == NULL) {
                LOGE("%s, app_isp_handle_get failed\n", __func__);
                goto err;
            }

            info->encode_handle = app_h264_encode_handle_get();
            if (info->encode_handle == NULL) {
                LOGE("%s, app_h264_encode_handle_get failed\n", __func__);
                goto err;
            }

#if CONFIG_H264_QP_PRESET_QUALITY || CONFIG_H264_QP_PRESET_FIXED_QP || CONFIG_H264_QP_PRESET_BALANCED || CONFIG_H264_QP_PRESET_ANTI_STUTTER || CONFIG_H264_QP_PRESET_LAN_HD
            ret = doorbell_apply_h264_qp_preset(info->encode_handle);
            if (ret != BK_OK)
            {
                goto err;
            }
#endif

            ret = bk_flexa_isp_h264e_bond_start(&info->h264e_bond, info->isp_handle, info->encode_handle);
            if (ret != BK_OK) {
                LOGE("%s, bk_flexa_isp_bond_start failed, ret = %d\n", __func__, ret);
                goto err;
            }
        }

        /* Shared by both flexa and 3DNR frame modes: the hub consumes the
         * encoder output, so downstream sees a consistent source. */
        ret = doorbell_h264_hub_start();
        if (ret != BK_OK)
        {
            goto err;
        }

#ifdef CONFIG_MDS_SNAPSHOT
        /* Pre-allocate snapshot buffers only; open SP on capture to avoid idle ISP load. */
        (void)bk_snapshot_sw_prepare();
#endif

        if (info->lcd_enable) {
            ret = gpu_pipeline_attach(info);
            if (ret != BK_OK) {
                LOGE("%s, gpu_pipeline_attach failed, ret = %d\n", __func__, ret);
                goto err;
            }
        }

    }

    if (ret != BK_OK)
    {
        LOGE("%s, camera turn on failed, ret = %d\n", __func__, ret);
        goto err;
    }

    info->video_enable = true;

#if CONFIG_VIDEO_OSD
    doorbell_video_osd_start(info->encode_handle);
#endif

    LOGD("%s success\n", __func__);

    return BK_OK;

err:
    gpu_pipeline_detach(info);

    if (info->camera_id == UVC_DEVICE_ID)
    {
#ifdef CONFIG_USB_CAMERA
        if (info->h264e_bond != NULL)
        {
            bk_flexa_mjpegd_h264e_bond_stop(info->h264e_bond);
            info->h264e_bond = NULL;
        }
        app_uvc_turn_off(1);
        doorbell_h264_hub_stop();
        app_h264_encode_close();
        app_jpeg_decode_close();
        info->decode_handle = NULL;
        info->encode_handle = NULL;
#endif
    }
    else
    {
        doorbell_h264_hub_stop();
#if CONFIG_PTZ_CAMERA_3DNR_SUPPORT
        /* Roll back the pipeline this session latched at turn-on. */
        if (s_session_3dnr)
        {
            extern int pt_camera_frame_codec_bond_stop(void);
            pt_camera_frame_codec_bond_stop();
        }
        else
#endif
        {
            if (info->h264e_bond != NULL)
            {
                bk_flexa_isp_h264e_bond_stop(info->h264e_bond);
                info->h264e_bond = NULL;
            }
            app_h264e_turn_off();
        }
        info->isp_handle = NULL;
        info->encode_handle = NULL;
#ifdef CONFIG_MDS_SNAPSHOT
        (void)bk_snapshot_sw_deinit();
#endif
        app_isp_camera_turn_off();
    }

    info->video_enable = false;
    return ret;
}

int doorbell_camera_turn_off(void)
{
    int ret = BK_OK;

    db_device_info_t *info = db_device_info;
    if (info == NULL || info->video_enable == false)
    {
        LOGE("%s, already close %d\n", __func__, __LINE__);
        return ret;
    }

#if CONFIG_VIDEO_OSD
    doorbell_video_osd_stop();
#endif

    if (info->camera_id == UVC_DEVICE_ID)
    {
#ifdef CONFIG_USB_CAMERA
        gpu_pipeline_detach(info);

        if (info->h264e_bond != NULL) {
            bk_flexa_mjpegd_h264e_bond_stop(info->h264e_bond);
            info->h264e_bond = NULL;
        }

        doorbell_h264_hub_stop();
        ret = app_uvc_turn_off(1);//default port id is 1
        if (ret != BK_OK)
        {
            LOGE("%s, app_uvc_turn_off failed, ret = %d\n", __func__, ret);
            return ret;
        }
        ret = app_h264_encode_close();
        if (ret != BK_OK)
        {
            LOGE("%s, h264_encode_close failed, ret = %d\n", __func__, ret);
            return ret;
        }
        ret = app_jpeg_decode_close();
        if (ret != BK_OK)
        {
            LOGE("%s, jpeg_decode_close failed, ret = %d\n", __func__, ret);
            return ret;
        }
        info->decode_handle = NULL;
        info->encode_handle = NULL;
#endif
    }
    else
    {
        gpu_pipeline_detach(info);

        doorbell_h264_hub_stop();

#if CONFIG_PTZ_CAMERA_3DNR_SUPPORT
        /* Tear down the pipeline this session latched at turn-on. */
        if (s_session_3dnr)
        {
            extern int pt_camera_frame_codec_bond_stop(void);
            pt_camera_frame_codec_bond_stop();

            info->isp_handle = NULL;
            info->encode_handle = NULL;
            info->h264e_bond = NULL;
        }
        else
#endif
        {
            bk_flexa_isp_h264e_bond_stop(info->h264e_bond);

            info->isp_handle = NULL;
            info->encode_handle = NULL;
            info->h264e_bond = NULL;

            ret = app_h264e_turn_off();
            if (ret != BK_OK)
            {
                LOGE("%s, app_h264e_turn_off failed, ret = %d\n", __func__, ret);
                ret = BK_FAIL;
                return ret;
            }
        }

#ifdef CONFIG_MDS_SNAPSHOT
        (void)bk_snapshot_sw_deinit();
#endif
        ret = app_isp_camera_turn_off();

    }

    if (ret != BK_OK)
    {
        LOGE("%s, camera turn off failed, ret = %d\n", __func__, ret);
        ret = BK_FAIL;
        return ret;
    }
    info->video_enable = false;
    LOGD("%s success\n", __func__);

    return ret;
}

bk_err_t smart_ipc_h264_attach(void)
{
    db_device_info_t *info = db_device_info;
    bk_err_t ret;

    if (info == NULL)
    {
        return BK_ERR_STATE;
    }
    if (info->video_enable)
    {
        return BK_OK;
    }
    if (app_isp_handle_get() == NULL ||
        app_isp_camera_ctlr_handle_get() == NULL)
    {
        LOGE("%s, ISP is not ready\n", __func__);
        return BK_ERR_STATE;
    }

    info->camera_id = 0U;
    info->transfer_format = BK_IMAGE_FORMAT_H264;
    ret = devices_mgmt_set_display_source(DISPLAY_STREAM_ID_MIPI_CSI, NULL);
    if (ret != BK_OK)
    {
        return ret;
    }

#if CONFIG_PTZ_CAMERA_3DNR_SUPPORT
    /*
     * Session-level mode gate, mirroring doorbell_camera_turn_on(): this
     * attach path is what actually builds the encoder pipeline for the
     * ptz_camera project (state-machine start_monitoring calls it at boot),
     * so the 3DNR selection must be latched here too. The flag is read once
     * per attach so detach and the error rollback below always tear down
     * whichever pipeline this session built.
     */
    s_session_3dnr = pt_3dnr_mode_enabled();
#endif

#if CONFIG_PTZ_CAMERA_3DNR_SUPPORT
    if (s_session_3dnr)
    {
        /*
         * 3DNR frame path: a project-local bring-up creates a frame-mode
         * H264 encoder and a zero-copy temporal-NDR assembler (which takes
         * over the MP channel), replacing the stock flexa encoder +
         * flexa ISP->H264 bond below. Encoded frames still reach the hub
         * through the shared encoded-data manager that h264_pump drains.
         */
        extern int pt_camera_frame_codec_bond_start(void);

        info->isp_handle = app_isp_handle_get();
        if (info->isp_handle == NULL)
        {
            LOGE("%s, app_isp_handle_get failed\n", __func__);
            ret = BK_ERR_STATE;
            goto fail;
        }

        ret = pt_camera_frame_codec_bond_start();
        if (ret != BK_OK)
        {
            LOGE("%s, pt_camera_frame_codec_bond_start failed, ret = %d\n",
                 __func__, ret);
            goto fail;
        }
    }
    else
#endif
    {
        ret = app_h264e_turn_on();
        if (ret != BK_OK)
        {
            goto fail;
        }
        info->isp_handle = app_isp_handle_get();
        info->encode_handle = app_h264_encode_handle_get();
        if (info->isp_handle == NULL || info->encode_handle == NULL)
        {
            ret = BK_ERR_STATE;
            goto fail;
        }

#if CONFIG_H264_QP_PRESET_QUALITY || CONFIG_H264_QP_PRESET_FIXED_QP || CONFIG_H264_QP_PRESET_BALANCED || CONFIG_H264_QP_PRESET_ANTI_STUTTER || CONFIG_H264_QP_PRESET_LAN_HD
        ret = doorbell_apply_h264_qp_preset(info->encode_handle);
        if (ret != BK_OK)
        {
            goto fail;
        }
#endif
    }

    /* Shared by both modes: the pump drains the encoded-data manager into
     * the hub, so downstream readers are pipeline-agnostic. */
    ret = doorbell_h264_hub_start();
    if (ret != BK_OK)
    {
        goto fail;
    }

#if CONFIG_PTZ_CAMERA_3DNR_SUPPORT
    if (!s_session_3dnr)
#endif
    {
        ret = bk_flexa_isp_h264e_bond_start(
            &info->h264e_bond, info->isp_handle, info->encode_handle);
        if (ret != BK_OK)
        {
            goto fail;
        }
    }

#ifdef CONFIG_MDS_SNAPSHOT
    (void)bk_snapshot_sw_prepare();
#endif
    info->video_enable = true;
#if CONFIG_VIDEO_OSD
    doorbell_video_osd_start(info->encode_handle);
#endif
    LOGI("%s success\n", __func__);
    return BK_OK;

fail:
#if CONFIG_PTZ_CAMERA_3DNR_SUPPORT
    if (s_session_3dnr)
    {
        extern int pt_camera_frame_codec_bond_stop(void);

        doorbell_h264_hub_stop();
        pt_camera_frame_codec_bond_stop();
    }
    else
#endif
    {
        if (info->h264e_bond != NULL)
        {
            bk_flexa_isp_h264e_bond_stop(info->h264e_bond);
            info->h264e_bond = NULL;
        }
        doorbell_h264_hub_stop();
        (void)app_h264e_turn_off();
    }
    info->isp_handle = NULL;
    info->encode_handle = NULL;
    info->video_enable = false;
    return ret;
}

bk_err_t smart_ipc_h264_detach(void)
{
    db_device_info_t *info = db_device_info;
    bk_err_t ret = BK_OK;

    if (info == NULL || !info->video_enable)
    {
        return BK_OK;
    }
#if CONFIG_VIDEO_OSD
    doorbell_video_osd_stop();
#endif
#if CONFIG_PTZ_CAMERA_3DNR_SUPPORT
    /* Tear down the pipeline this session latched at attach. */
    if (s_session_3dnr)
    {
        extern int pt_camera_frame_codec_bond_stop(void);

        doorbell_h264_hub_stop();
        pt_camera_frame_codec_bond_stop();

        info->isp_handle = NULL;
        info->encode_handle = NULL;
        info->h264e_bond = NULL;
    }
    else
#endif
    {
        if (info->h264e_bond != NULL)
        {
            bk_flexa_isp_h264e_bond_stop(info->h264e_bond);
            info->h264e_bond = NULL;
        }
        doorbell_h264_hub_stop();
        if (app_h264e_turn_off() != BK_OK)
        {
            ret = BK_FAIL;
        }
    }
#ifdef CONFIG_MDS_SNAPSHOT
    (void)bk_snapshot_sw_deinit();
#endif
    info->isp_handle = NULL;
    info->encode_handle = NULL;
    info->video_enable = false;
    LOGI("%s ret=%d\n", __func__, ret);
    return ret;
}

bool smart_ipc_h264_is_ready(void)
{
    return db_device_info != NULL && db_device_info->video_enable &&
           h264_stream_hub_is_ready() && h264_frame_pump_is_running();
}

int doorbell_video_transfer_turn_on(void)
{
    int ret = BK_FAIL;

    db_device_info_t *info = db_device_info;
    if (info == NULL)
    {
        LOGE("%s, info not init  %d\n", __func__, __LINE__);
        return ret;
    }

    if (info->video_enable == false || !smart_ipc_h264_is_ready())
    {
        LOGE("%s: H264 source not ready!\n", __func__);
        return ret;
    }

#if CONFIG_PTZ_CAMERA_3DNR_SUPPORT
    /*
     * Apply a pending 3DNR pipeline-selection change before the first
     * transfer reader opens: the flag may have been toggled (CLI
     * "pt_dnr mode on|off") while the
     * boot-time pipeline kept running, and without this the new selection
     * would only apply after a manual "pt_dnr restart" or a reboot. This
     * is a safe point: the transfer is still off, so no transfer reader
     * pins the hub ring. On failure return the error so the preview
     * request fails explicitly instead of silently streaming the stale
     * pipeline.
     */
    if (pt_3dnr_mode_enabled() != s_session_3dnr)
    {
        LOGI("%s: 3DNR selection changed, rebuilding pipeline\n", __func__);
        ret = smart_ipc_h264_detach();
        if (ret != BK_OK)
        {
            LOGE("%s: pipeline detach failed: %d\n", __func__, ret);
            return ret;
        }
        ret = smart_ipc_h264_attach();
        if (ret != BK_OK)
        {
            LOGE("%s: pipeline attach failed: %d\n", __func__, ret);
            return ret;
        }
    }
#endif

    ret = doorbell_devices_start(info->transfer_format);
    if (ret == BK_OK)
    {
        LOGD("%s, success\n", __func__);
    }

    return ret;
}

int doorbell_video_transfer_turn_off(void)
{
    int ret = BK_OK;
    db_device_info_t *info = db_device_info;
    if (info == NULL)
    {
        LOGE("%s, info not init  %d\n", __func__, __LINE__);
        return ret;
    }

    if (info->video_enable == false)
    {
        LOGE("%s: video not open!\n", __func__);
        return ret;
    }

    ret = doorbell_devices_stop();
    if (ret == BK_OK)
    {
        LOGD("%s, success\n", __func__);
    }

   // ntwk_trans_cs2_video_timer_deinit();

    return ret;
}

bool doorbell_preview_is_on(void)
{
    return s_db_trans_cfg != NULL && s_db_trans_cfg->enable;
}

#ifdef CONFIG_MDS_SNAPSHOT
bk_err_t doorbell_isp_snapshot_sw_capture(bk_snapshot_image_t *out_image)
{
    bk_snapshot_sw_config_t cfg = {0};
    avdk_err_t ret;

    if (out_image == NULL)
    {
        return BK_ERR_PARAM;
    }

    os_memset(out_image, 0, sizeof(*out_image));

    if (db_device_info == NULL || db_device_info->video_enable == false)
    {
        LOGE("%s, video pipeline not running\n", __func__);
        return BK_FAIL;
    }

    if (db_device_info->camera_id == UVC_DEVICE_ID)
    {
        LOGE("%s, UVC path not supported\n", __func__);
        return BK_ERR_NOT_SUPPORT;
    }

    cfg.camera_handle = app_isp_camera_ctlr_handle_get();
    if (cfg.camera_handle == NULL)
    {
        LOGE("%s, camera handle is null\n", __func__);
        return BK_FAIL;
    }

    cfg.width = BK_SNAPSHOT_SW_DEFAULT_WIDTH;
    cfg.height = BK_SNAPSHOT_SW_DEFAULT_HEIGHT;
    cfg.jpeg_quality = BK_SNAPSHOT_SW_DEFAULT_QUALITY;
    cfg.read_timeout_ms = BK_SNAPSHOT_SW_DEFAULT_TIMEOUT_MS;

    ret = bk_snapshot_sw_capture(&cfg, out_image);
    if (ret != AVDK_ERR_OK || out_image->size == 0)
    {
        LOGE("%s, bk_snapshot_sw_capture failed ret=%d size=%u\n", __func__, ret, out_image->size);
        return BK_FAIL;
    }

    if (db_device_info->encode_handle != NULL) {
        (void)bk_h264_encode_force_idr((bk_h264_encode_ctlr_handle_t)db_device_info->encode_handle);
    }

    LOGI("%s, ok size=%u %ux%u\n", __func__, out_image->size, out_image->width, out_image->height);
    return BK_OK;
}

bk_err_t doorbell_isp_snapshot_capture(bk_snapshot_image_t *out_image)
{
    db_device_info_t *info = db_device_info;
    bk_snapshot_config_t cfg = {0};
    avdk_err_t ret;

    if (out_image == NULL)
    {
        return BK_ERR_PARAM;
    }

    os_memset(out_image, 0, sizeof(*out_image));

    if (info == NULL)
    {
        LOGE("%s, info not init\n", __func__);
        return BK_FAIL;
    }

    if (info->video_enable == false)
    {
        LOGE("%s, video not open, turn on camera first\n", __func__);
        return BK_FAIL;
    }

    if (info->camera_id == UVC_DEVICE_ID)
    {
        LOGE("%s, UVC path not supported\n", __func__);
        return BK_ERR_NOT_SUPPORT;
    }

    if (info->isp_handle == NULL || info->encode_handle == NULL || info->h264e_bond == NULL)
    {
        LOGE("%s, isp/h264 pipeline not ready\n", __func__);
        return BK_FAIL;
    }

    cfg.source_handle = info->isp_handle;
    cfg.h264_handle = info->encode_handle;
    cfg.h264_bond = &info->h264e_bond;
    cfg.jpeg_quality = 5;
    cfg.timeout_ms = 3000;

    ret = bk_snapshot_capture(&cfg, out_image);
    if (ret != AVDK_ERR_OK || out_image->size == 0)
    {
        LOGE("%s, bk_snapshot_capture failed ret=%d size=%u\n", __func__, ret, out_image->size);
        return BK_FAIL;
    }

    LOGI("%s, ok size=%u %ux%u\n", __func__, out_image->size, out_image->width, out_image->height);
    return BK_OK;
}
#endif

#if CONFIG_BK_DISPLAY
int doorbell_display_turn_on(display_board_config_t *config)
{
    int ret = BK_FAIL;

    db_device_info_t *info = db_device_info;

    //LOGD("%s, id: %d, rotate: %d fmt: %d\n", __func__, parameters->id, parameters->rotate_angle, parameters->pixel_format);

    if (info->lcd_enable == true)
    {
        //LOGD("%s, id: %d already open\n", __func__, parameters->id);
        return ret;
    }


    ret = app_mipi_lcd_turn_on(config);
    if (ret != BK_OK)
    {
        LOGE("%s, app_mipi_lcd_turn_on failed, ret = %d\n", __func__, ret);
        return ret;
    }

    info->lcd_enable = true;

    if (info->video_enable && info->lcd_enable)
    {
        ret = gpu_pipeline_attach(info);
        if (ret != BK_OK)
        {
            LOGE("%s, gpu_pipeline_attach failed, ret = %d\n", __func__, ret);
            goto error;
        }
    }

    LOGD("%s success\n", __func__);
    return BK_OK;

error:
    gpu_pipeline_detach(info);
    ret = app_mipi_lcd_turn_off();
    if (ret != BK_OK)
    {
        LOGE("%s, app_mipi_lcd_turn_off failed, ret = %d\n", __func__, ret);
    }
    info->lcd_enable = false;
    LOGD("%s failed\n", __func__);
    return BK_FAIL;
}

int doorbell_display_turn_off(void)
{
    int ret = BK_OK;
    db_device_info_t *info = db_device_info;

    if (info->lcd_enable == false)
    {
        LOGD("%s, %d already close\n", __func__);
        return EVT_STATUS_ALREADY;
    }

    gpu_pipeline_detach(info);

    ret = app_mipi_lcd_turn_off();
    if (ret != BK_OK)
    {
        LOGE("%s, app_mipi_lcd_turn_off failed, ret = %d\n", __func__, ret);
        return ret;
    }

    info->lcd_enable = false;
    LOGD("%s success\n", __func__);

    return ret;
}
#else
int doorbell_display_turn_on(display_board_config_t *config)
{
    (void)config;
    return BK_ERR_NOT_SUPPORT;
}

int doorbell_display_turn_off(void)
{
    return BK_ERR_NOT_SUPPORT;
}
#endif

int doorbell_devices_init(void)
{
    if (db_device_info == NULL)
    {
        db_device_info = os_malloc(sizeof(db_device_info_t));
    }

    if (db_device_info == NULL)
    {
        LOGE("malloc db_device_info failed");
        return  BK_FAIL;
    }

    os_memset(db_device_info, 0, sizeof(db_device_info_t));

    return BK_OK;
}

void doorbell_devices_deinit(void)
{
    if (db_device_info)
    {
        if (db_device_info->video_enable == true)
        {
            LOGW("%s, video not close, please turn off manually\n", __func__);
            return;
        }

        if (db_device_info->lcd_enable == true)
        {
            LOGW("%s, display not close, please turn off manually\n", __func__);
            return;
        }

        os_free(db_device_info);
        db_device_info = NULL;
    }
}

bk_err_t doorbell_devices_stop(void)
{
    if (s_db_trans_cfg == NULL)
    {
        return BK_OK;
    }

    if (!s_db_trans_cfg->enable)
    {
        LOGE("%s, have been close!\r\n", __func__);
        return BK_FAIL;
    }

    s_db_trans_cfg->enable = 0;
    ntwk_trans_chan_abort(NTWK_TRANS_CHAN_VIDEO, true);
    rtos_get_semaphore(&s_db_trans_cfg->sem, BEKEN_NEVER_TIMEOUT);

    bk_wifi_set_wifi_media_mode(false);

    //bk_wifi_set_video_quality(WIFI_VIDEO_QUALITY_HD);
    s_db_trans_cfg->transfer_thread = NULL;
    if (s_db_trans_cfg->sem)
    {
        rtos_deinit_semaphore(&s_db_trans_cfg->sem);
        s_db_trans_cfg->sem = NULL;
    }
    os_free(s_db_trans_cfg);
    s_db_trans_cfg = NULL;

    LOGD("%s, close success!\r\n", __func__);

    return BK_OK;
}

bk_err_t doorbell_devices_set_transfer_port(uint8_t port_id)
{
    // only used for uvc
    if (s_db_trans_cfg == NULL)
    {
        return BK_FAIL;
    }
    if (port_id > UVC_PORT_MAX)
    {
        LOGE("%s, port_id out of range\n", __func__);
        return BK_FAIL;
    }
    s_db_trans_cfg->port_id = port_id;
    return BK_OK;
}

/* Preview resyncs to the newest IDR once the reader is more than 50 frames
 * behind, i.e. 2.5 s at the 20 fps encode rate. */
#define DOORBELL_PREVIEW_MAX_LAG_FRAMES 50U
/* Upper bound for waiting on the IDR requested when preview starts. */
#define DOORBELL_PREVIEW_IDR_WAIT_MS    1000U
#define DOORBELL_PREVIEW_LAG_LOG_MS     1000U

static uint64_t s_preview_idr_request_ms = 0U;
static uint64_t s_preview_lag_log_ms = 0U;

static void doorbell_devices_task_entry(beken_thread_arg_t data)
{
    db_trans_cfg_t *cfg = (db_trans_cfg_t *)data;
    h264_stream_hub_reader_t reader = NULL;
    h264_stream_hub_frame_t hub_frame = {0};
    frame_buffer_t frame_view = {0};
    cfg->enable = true;
    rtos_set_semaphore(&cfg->sem);
    uint8_t log_enable = 0;
    uint32_t lag_frames = 0U;
    uint64_t first_idr_ms = 0U;
    bk_err_t ret = BK_OK;

    ret = h264_stream_hub_reader_open(&reader);
    if (ret != BK_OK)
    {
        LOGE("%s, reader open failed: %d\n", __func__, ret);
        cfg->enable = false;
    }
    else
    {
        (void)h264_stream_hub_reader_seek_latest_idr(reader);
        first_idr_ms = s_preview_idr_request_ms;
    }

    while (cfg->enable)
    {
        (void)h264_stream_hub_reader_get_lag(reader, &lag_frames);
        if (first_idr_ms == 0U && lag_frames > DOORBELL_PREVIEW_MAX_LAG_FRAMES)
        {
            uint64_t now_ms = bk_aon_rtc_get_ms();

            if (now_ms - s_preview_lag_log_ms >= DOORBELL_PREVIEW_LAG_LOG_MS)
            {
                LOGW("%s, preview lag %u frames, resync IDR\n",
                     __func__, (unsigned int)lag_frames);
                s_preview_lag_log_ms = now_ms;
            }
            (void)h264_stream_hub_reader_seek_latest_idr(reader);
            continue;
        }

        ret = h264_stream_hub_reader_acquire(reader, &hub_frame, 50U);
        if (ret == H264_STREAM_HUB_ERR_OVERRUN)
        {
            LOGW("%s, reader overrun, resync IDR\n", __func__);
            (void)h264_stream_hub_reader_seek_latest_idr(reader);
            continue;
        }
        if (ret != BK_OK)
        {
            log_enable ++;
            if (log_enable > 100)
            {
                LOGD("%s, wait hub frame ret=%d format:%x\n",
                     __func__, ret, cfg->img_format);
                log_enable = 0;
            }
            continue;
        }

        if (first_idr_ms != 0U)
        {
            if (hub_frame.is_idr && hub_frame.aon_timestamp_ms >= first_idr_ms)
            {
                first_idr_ms = 0U;
            }
            else
            {
                h264_stream_hub_reader_release(reader, &hub_frame);
                if (bk_aon_rtc_get_ms() - first_idr_ms >=
                    DOORBELL_PREVIEW_IDR_WAIT_MS)
                {
                    first_idr_ms = 0U;
                    (void)h264_stream_hub_reader_seek_latest_idr(reader);
                }
                continue;
            }
        }

        if (hub_frame.sequence < 5)
        {
            #if CONFIG_INTEGRATION_DOORBELL_KVS
            char buf[64];
            doorbell_kvs_get_format_utc_ts(buf, sizeof(buf));
            LOGD("%s, frame sequence %d, utc: %s\n", __func__, hub_frame.sequence, buf);
            #else
            LOGD("%s, frame sequence %d\n", __func__, hub_frame.sequence);
            #endif
        }

        log_enable = 0;
        os_memset(&frame_view, 0, sizeof(frame_view));
        frame_view.fmt = PIXEL_FMT_H264;
        frame_view.frame = (uint8_t *)hub_frame.data;
        frame_view.length = hub_frame.length;
        frame_view.size = hub_frame.length;
        frame_view.sequence = hub_frame.sequence;
        /* Preserve the key-frame flag parity with the pre-hub path (the encoder
         * used to fill h264_type): VCENC_OUT_IFRAME(0) for IDR, VCENC_OUT_PFRAME(1)
         * otherwise. */
        frame_view.h264_type = hub_frame.is_idr ? 0U : 1U;

        if (cfg->port_id == 0)
        {
            ret = ntwk_trans_video_send((uint8_t *)&frame_view,
                                        frame_view.length,
                                        cfg->img_format);
            if (ret != BK_OK)
            {
                LOGV("%s,failed, ret = %d\n", __func__, ret);
            }
        }
        else
        {
            // if (frame->h264_type == cfg->port_id)
            {
                ret = ntwk_trans_video_send((uint8_t *)&frame_view,
                                            frame_view.length,
                                            BK_IMAGE_FORMAT_H264);
                if (ret != BK_OK)
                {
                    LOGV("%s,failed1, ret = %d\n", __func__, ret);
                }
            }
        }

        h264_stream_hub_reader_release(reader, &hub_frame);
    }

    if (reader != NULL)
    {
        h264_stream_hub_reader_close(reader);
    }
    cfg->transfer_thread = NULL;
    rtos_set_semaphore(&cfg->sem);
    rtos_delete_thread(NULL);
}

bk_err_t doorbell_devices_start(uint16_t img_format)
{
    if (s_db_trans_cfg)
    {
        LOGW("%s, already opened, img_format: %d", __func__, s_db_trans_cfg->img_format);
        return BK_OK;
    }

    s_db_trans_cfg = os_malloc(sizeof(db_trans_cfg_t));
    if (s_db_trans_cfg == NULL)
    {
        LOGE("%s malloc failed\r\n", __func__);
        return BK_ERR_NO_MEM;
    }

    memset(s_db_trans_cfg, 0, sizeof(db_trans_cfg_t));

    ntwk_trans_chan_abort(NTWK_TRANS_CHAN_VIDEO, false);

    s_db_trans_cfg->img_format = img_format;

    if (rtos_init_semaphore(&s_db_trans_cfg->sem, 1) != BK_OK)
    {
        LOGE("%s rtos_init_semaphore failed\n", __func__);
        goto error;
    }

    /* Force a fresh IDR so preview starts on a frame encoded after this
     * request instead of the previous GOP boundary. */
    s_preview_idr_request_ms = 0U;
    s_preview_lag_log_ms = 0U;
    if (db_device_info != NULL && db_device_info->encode_handle != NULL)
    {
        (void)bk_h264_encode_force_idr(
            (bk_h264_encode_ctlr_handle_t)db_device_info->encode_handle);
        s_preview_idr_request_ms = bk_aon_rtc_get_ms();
    }

    // need create task to read frame
    bk_err_t ret = rtos_create_hsram_thread(&s_db_trans_cfg->transfer_thread,
                                BEKEN_DEFAULT_WORKER_PRIORITY,
                                "trs_task",
                                (beken_thread_function_t)doorbell_devices_task_entry,
                                4096,
                                (beken_thread_arg_t)s_db_trans_cfg);

    if (BK_OK != ret)
    {
        LOGE("%s transfer_app_task init failed\n", __func__);
        ret = BK_ERR_NO_MEM;
        goto error;
    }

    rtos_get_semaphore(&s_db_trans_cfg->sem, BEKEN_NEVER_TIMEOUT);

    bk_wifi_set_wifi_media_mode(true);

    //bk_wifi_set_video_quality(WIFI_VIDEO_QUALITY_SD);

    return BK_OK;

error:
    doorbell_devices_stop();
    return BK_FAIL;
}


