#include "aov_ap_record.h"

#include <common/bk_include.h>
#include <components/bk_flexa_bond.h>
#include <components/log.h>
#include <driver/aon_rtc.h>
#include <modules/vcenc/vcenc_types.h>
#include <os/mem.h>
#include <os/os.h>

#include "app_camera.h"
#include "app_codec.h"
#include "mds_img_manager.h"

#include "aov_debug.h"

#define TAG "aov_ap_rec"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)
#define LOGD(...) BK_LOGD(TAG, ##__VA_ARGS__)

/* Encoded frames are only timed here, so a short poll keeps the consumer
 * thread responsive without adding latency to the event teardown. */
#define AOV_REC_QUEUE_TIMEOUT_MS      (20u)
#define AOV_REC_TASK_STACK_SIZE       (4096)

/* Latched by the AP ISP ISR on the first MP 16-line event after the record
 * channel opens (see aov_ap_motion_isp_line_isr). */
extern volatile uint64_t g_isp_mp_first_line_us;

static void *s_bond;
static beken_thread_t s_enc_thread;
/* Signalled by the consumer thread just before it deletes itself. Waiting on
 * this instead of rtos_thread_join() avoids joining a TCB that is already gone
 * (configASSERT in xTaskIsTaskFinished). */
static beken_semaphore_t s_enc_exit_sem;
static volatile bool s_enc_running;
static bool s_active;

/* Stage stamps (AON RTC us) of one event. */
static uint64_t s_motion_us;
static uint64_t s_mp_open_us;
static uint64_t s_enc_open_us;
static uint64_t s_bond_us;
static uint64_t s_first_idr_us;

/* Encoded-frame statistics. */
static uint32_t s_frames;
static uint32_t s_idr_frames;
static uint32_t s_bytes;
static uint64_t s_first_frame_us;
static uint64_t s_last_frame_us;
static uint32_t s_max_gap_us;

static void aov_ap_record_stats_reset(void)
{
    s_motion_us = 0;
    s_mp_open_us = 0;
    s_enc_open_us = 0;
    s_bond_us = 0;
    s_first_idr_us = 0;
    s_frames = 0;
    s_idr_frames = 0;
    s_bytes = 0;
    s_first_frame_us = 0;
    s_last_frame_us = 0;
    s_max_gap_us = 0;
}

/* Drain the encoder's completed-frame queue. Without a consumer the ready
 * queue fills up and the encoder would stall, so this thread is mandatory. */
static void aov_enc_task(beken_thread_arg_t arg)
{
    (void)arg;

    while (s_enc_running) {
        frame_buffer_t *frame = (frame_buffer_t *)
            bk_encoded_complete_data_request(AOV_REC_QUEUE_TIMEOUT_MS);
        if (frame == NULL) {
            continue;
        }

        uint64_t now_us = bk_aon_rtc_get_us();
        if (s_first_idr_us == 0 && frame->h264_type == VCENC_OUT_IFRAME) {
            s_first_idr_us = now_us;
        }
        if (s_first_frame_us == 0) {
            s_first_frame_us = now_us;
        } else {
            uint32_t gap_us = (uint32_t)(now_us - s_last_frame_us);
            if (gap_us > s_max_gap_us) {
                s_max_gap_us = gap_us;
            }
        }
        s_last_frame_us = now_us;
        s_frames++;
        s_bytes += frame->length;
        if (frame->h264_type == VCENC_OUT_IFRAME) {
            s_idr_frames++;
        }

        (void)bk_encoded_data_free_request((uint8_t *)frame);
    }

    rtos_set_semaphore(&s_enc_exit_sem);
    rtos_delete_thread(NULL);
}

int aov_ap_record_start(uint64_t motion_us)
{
    camera_board_config_t *config = app_camera_board_config_get();
    if (config == NULL) {
        return BK_ERR_STATE;
    }
    if (s_active) {
        return BK_OK;
    }

    aov_ap_record_stats_reset();
    s_motion_us = motion_us;
    g_isp_mp_first_line_us = 0;

    config->isp.mp_enable = true;

    int ret = app_isp_camera_mp_channel_turn_on(config);
    s_mp_open_us = bk_aon_rtc_get_us();
    if (ret != BK_OK) {
        LOGE("open MP channel failed: %d\n", ret);
        return ret;
    }

    ret = app_h264e_turn_on();
    s_enc_open_us = bk_aon_rtc_get_us();
    if (ret != BK_OK) {
        LOGE("h264 encoder on failed: %d\n", ret);
        return ret;
    }

    void *isp = app_isp_handle_get();
    void *enc = app_h264_encode_handle_get();
    if (isp == NULL || enc == NULL) {
        LOGE("isp/enc handle missing\n");
        (void)app_h264e_turn_off();
        return BK_ERR_STATE;
    }

    avdk_err_t bond_ret = bk_flexa_isp_h264e_bond_start(
        &s_bond, isp, (bk_h264_encode_ctlr_handle_t)enc);
    s_bond_us = bk_aon_rtc_get_us();
    if (bond_ret != AVDK_ERR_OK) {
        s_bond = NULL;
        LOGE("flexa isp->h264e bond failed: %d\n", bond_ret);
        (void)app_h264e_turn_off();
        return BK_FAIL;
    }

    s_enc_running = true;
    if (rtos_init_semaphore(&s_enc_exit_sem, 1) != BK_OK) {
        s_enc_running = false;
        LOGE("encode exit semaphore init failed\n");
        bk_flexa_isp_h264e_bond_stop(s_bond);
        s_bond = NULL;
        (void)app_h264e_turn_off();
        return BK_FAIL;
    }
    if (rtos_create_thread(&s_enc_thread, BEKEN_DEFAULT_WORKER_PRIORITY,
                           "aov_enc", aov_enc_task,
                           AOV_REC_TASK_STACK_SIZE, NULL) != BK_OK) {
        s_enc_running = false;
        LOGE("create encode consumer failed\n");
        rtos_deinit_semaphore(&s_enc_exit_sem);
        s_enc_exit_sem = NULL;
        bk_flexa_isp_h264e_bond_stop(s_bond);
        s_bond = NULL;
        (void)app_h264e_turn_off();
        return BK_FAIL;
    }

    s_active = true;
    LOGI("event record start: mp_open=%u.%u enc_open=%u.%u bond=%u.%u ms\n",
         AOV_US_TO_MS_DEC(s_mp_open_us - s_motion_us),
         AOV_US_TO_MS_DEC(s_enc_open_us - s_mp_open_us),
         AOV_US_TO_MS_DEC(s_bond_us - s_enc_open_us));
    return BK_OK;
}

int aov_ap_record_stop(void)
{
    if (!s_active) {
        return BK_OK;
    }

    uint64_t t_stop_begin_us = bk_aon_rtc_get_us();

    bk_flexa_isp_h264e_bond_stop(s_bond);
    s_bond = NULL;

    s_enc_running = false;
    if (s_enc_exit_sem != NULL) {
        /* The consumer is either polling the encoded queue (20 ms) or already
         * exiting; give it a bounded amount of time and never join its TCB. */
        (void)rtos_get_semaphore(&s_enc_exit_sem, 100);
        rtos_deinit_semaphore(&s_enc_exit_sem);
        s_enc_exit_sem = NULL;
    }
    s_enc_thread = NULL;

    (void)app_h264e_turn_off();
    uint64_t stop_us = bk_aon_rtc_get_us();
    s_active = false;

    /* The AON RTC deltas must be materialised before AOV_US_TO_MS_DEC(): that
     * macro expands to two printf arguments, so it cannot sit inside a ?:. */
    uint64_t mp_first_us = g_isp_mp_first_line_us;
    uint64_t mp_open_us = s_mp_open_us - s_motion_us;
    uint64_t enc_open_us = s_enc_open_us - s_mp_open_us;
    uint64_t bond_us = s_bond_us - s_enc_open_us;
    uint64_t mp_first_delta_us =
        (mp_first_us != 0 && mp_first_us >= s_mp_open_us) ?
            (mp_first_us - s_mp_open_us) : 0;
    uint64_t first_idr_delta_us =
        (s_first_idr_us != 0 && s_first_idr_us >= s_bond_us) ?
            (s_first_idr_us - s_bond_us) : 0;
    uint64_t e2_us =
        (s_first_idr_us != 0 && s_first_idr_us >= s_motion_us) ?
            (s_first_idr_us - s_motion_us) : 0;

    LOGI("AP_EVENT mp_open=%u.%u enc_open=%u.%u bond=%u.%u "
         "mp_first=%u.%u first_idr=%u.%u e2=%u.%u ms\n",
         AOV_US_TO_MS_DEC(mp_open_us),
         AOV_US_TO_MS_DEC(enc_open_us),
         AOV_US_TO_MS_DEC(bond_us),
         AOV_US_TO_MS_DEC(mp_first_delta_us),
         AOV_US_TO_MS_DEC(first_idr_delta_us),
         AOV_US_TO_MS_DEC(e2_us));

    uint32_t avg_us = 0;
    if (s_frames > 1 && s_last_frame_us > s_first_frame_us) {
        avg_us = (uint32_t)((s_last_frame_us - s_first_frame_us) /
                            (s_frames - 1));
    }
    LOGI("AP_ENC frames=%u idr=%u bytes=%u avg=%u.%u max=%u.%u "
         "duration=%u.%u teardown=%u.%u ms\n",
         (unsigned)s_frames, (unsigned)s_idr_frames, (unsigned)s_bytes,
         AOV_US_TO_MS_DEC(avg_us), AOV_US_TO_MS_DEC(s_max_gap_us),
         AOV_US_TO_MS_DEC(t_stop_begin_us - s_bond_us),
         AOV_US_TO_MS_DEC(stop_us - t_stop_begin_us));
    return BK_OK;
}

bool aov_ap_record_active(void)
{
    return s_active;
}

uint64_t aov_ap_record_first_idr_us(void)
{
    return s_first_idr_us;
}
