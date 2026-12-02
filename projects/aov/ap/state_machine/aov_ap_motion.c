#include "aov_ap_motion.h"

#include <common/bk_include.h>
#include <components/bk_frame_buffer.h>
#include <components/bk_isp_camera.h>
#include <components/log.h>
#include <driver/aon_rtc.h>
#include <os/mem.h>
#include <os/os.h>
#include "cache.h"

#include "aov_state_protocol.h"
#include "aov_debug.h"
#include "app_camera.h"
#include "modules/motion_detect.h"
#include "aov_ap_state_machine.h"

#define TAG "aov_ap_motion"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)
#define LOGD(...) BK_LOGD(TAG, ##__VA_ARGS__)

/* ---- frame / flow ---- */
/* SP and MP both use NV12: SP Y plane feeds the detector, MP feeds the encoder. */
#define AOV_ISP_PIXEL_FORMAT              BK_PIXEL_FORMAT_NV12
/* 3 SP buffers (~260 KB) absorb a slow consumer without dropping ISP frames. */
#define AOV_SP_BUF_CNT                    (3u)
/* Later reads reuse a proven-live stream, so a wedged read must not block long. */
#define AOV_MOTION_READ_TIMEOUT_MS        (200u)
/* First frame after arming measures 30~34 ms; 100 ms flags a half-dead arm. */
#define AOV_FIRST_FRAME_TIMEOUT_MS        (100u)

/* ---- motion criteria: retune on resolution/sensor change ---- */
#define AOV_MOTION_DIFF_THRESHOLD         (32u)
#define AOV_MOTION_COUNT_THRESHOLD        (64u)
/* Frame-mean jump that means a lighting change, not movement. */
#define AOV_MOTION_LIGHT_JUMP_LEVEL       (16u)
/* Diagnostic only: block counts as "changed" in the spread statistic. */
#define AOV_MOTION_LIGHT_BLOCK_MIN_COUNT  (500u)
/* Lighting pushes the brighter/darker split one way; a moving object mixes it. */
#define AOV_MOTION_LIGHT_DIR_BALANCE      (80u)
/* Release the frozen seed when the image becomes unusable... */
#define AOV_AE_MEAN_MIN                   (20u)
#define AOV_AE_MEAN_MAX                   (200u)
/* ...or when the mean moved this far from the seed's own mean, */
#define AOV_AE_MEAN_DRIFT_PCT             (30u)
/* ...twice in a row in the same direction (AE compensation alternates). */
#define AOV_AE_DRIFT_STREAK               (2u)
/* Sensor mode the seed was tuned on. */
#define AOV_SENSOR_FPS                    (30u)
/* AE cannot expose longer than one frame; a larger seed is corruption. */
#define AOV_AE_SEED_MAX_EXP_TIME_US       (1000000u / AOV_SENSOR_FPS)
/* Let AE converge after resuming, else a no-motion cycle powers off too early. */
#define AOV_AE_REPAIR_TIMEOUT_MS          (1500u)
/* The first SP frame after stream-on does not use the configured exposure
 * (measured about 2.2x brighter than the seeded value on F37C), so read one
 * more frame and compare that one; the first only serves the exposure check. */
#define AOV_MOTION_SECOND_FRAME           (1)

/* ---- build switch ---- */
/* 1: park the sensor across AP power-off (hot start); 0: cold start. */
#ifndef AOV_CAMERA_FAST_START
#define AOV_CAMERA_FAST_START             (1)
#endif

/* Compile-time size, cross-checked against motion_detect_get_count_buffer_size()
 * at detect() entry so a library grouping change fails instead of overrunning. */
#define AOV_MOTION_COUNT_BUFFER_SIZE      \
    ((AOV_GRAY_WIDTH / MOTION_DETECT_GROUP_PIXELS) * AOV_GRAY_HEIGHT)

/* Detector work buffer; too large for the stack. */
static uint8_t s_motion_counts[AOV_MOTION_COUNT_BUFFER_SIZE];
/* Fallback SP buffer, allocated on the first non-zerocopy read. */
static uint8_t *s_motion_sp_frame;

/* Consecutive capture failures before keep-alive is dropped, and the counter. */
#define AOV_CAPTURE_FAIL_LIMIT 2
static uint8_t s_capture_fail_streak;

/* AE state of the current power cycle. */
static struct {
    bool resumed;          /* auto AE handed back this cycle */
    bool manual_seed;      /* warm-start exposure forced this cycle */
    uint32_t seed_mean;    /* mean produced by the seed; 0 = unknown */
    uint32_t last_mean;    /* mean of the last captured frame */
    int drift_dir;         /* last drift direction */
    uint32_t drift_streak; /* consecutive same-direction breaches */
} s_ae;

/* Frame-mean cache: detect() reuses what capture_gray() measured. */
static struct {
    const uint8_t *capture_ptr; /* buffer capture_gray() filled last */
    uint32_t capture;
    uint32_t prev;
    bool prev_valid;
} s_mean;

/* First MP 16-line event; aov_ap_record reads it even with timing off. */
volatile uint64_t g_isp_mp_first_line_us;

#if AOV_DEBUG_TIMER
/* Bring-up costs, exported to the state machine. */
static struct {
    uint64_t open_us;
    uint64_t frame_us;
} s_bringup;

/* Wake-stage stamps in AON RTC us, reset per wake. */
extern volatile uint64_t g_camera_cfg_done_us;
extern volatile uint64_t g_isp_cfg_done_us;

static struct {
    uint64_t resume_us;
    uint64_t open_us;
    uint64_t cfg_us;
    uint64_t start_us;
    volatile uint64_t isp_first_line_us;
    volatile uint64_t isp_frame_end_us;
    uint64_t pop_us;
} s_stage;

/* Non-NULL token required by the ISR registration API. */
static int s_isp_stage_isr_arg;
#endif /* AOV_DEBUG_TIMER */

static void aov_ap_motion_note_capture(int ret)
{
    if (ret == BK_OK) {
        s_capture_fail_streak = 0;
    } else if (s_capture_fail_streak < 255) {
        s_capture_fail_streak++;
    }
}

/* Must run after the channel is closed: release frees the parked sensor/bus so
 * the next camera_open() takes the cold path. */
static void aov_ap_motion_release_if_streak(void)
{
    if (s_capture_fail_streak < AOV_CAPTURE_FAIL_LIMIT) {
        return;
    }

    LOGW("capture failed %u times in a row, release keepalive for cold start\n",
         (unsigned)s_capture_fail_streak);
    (void)app_camera_keepalive_release();
    s_capture_fail_streak = 0;
}

static int aov_ap_motion_y_to_gray(const uint8_t *src, uint8_t *dst)
{
    if (src == NULL || dst == NULL) {
        return BK_ERR_PARAM;
    }

    uint64_t start_us = bk_aon_rtc_get_us();

    AOV_DBG_GRAY_CONV_START();
    /* ISP wrote the frame through DMA: drop stale D-cache lines (Y plane only). */
    bk_dcache_invalidate_for_consumer((void *)src,
        (size_t)AOV_GRAY_BUFFER_SIZE);
    os_memcpy(dst, src, AOV_GRAY_BUFFER_SIZE);
    AOV_DBG_GRAY_CONV_END();

    LOGD("sp y plane to gray cost %u.%u ms\n",
         AOV_US_TO_MS_DEC(bk_aon_rtc_get_us() - start_us));
    return BK_OK;
}

#if AOV_DEBUG_TIMER
static void aov_ap_motion_isp_line_isr(uint32_t seq, uint32_t line,
                                       uint8_t chnl, uint8_t error, void *param)
{
    (void)seq;
    (void)error;
    (void)param;
    if (chnl == APP_ISP_SP_CHN_ID && line == 1U &&
        s_stage.isp_first_line_us == 0U) {
        s_stage.isp_first_line_us = bk_aon_rtc_get_us();
    }
    if (chnl == APP_ISP_MP_CHN_ID && line == 1U &&
        g_isp_mp_first_line_us == 0U) {
        g_isp_mp_first_line_us = bk_aon_rtc_get_us();
    }
}

static void aov_ap_motion_isp_frame_end_isr(uint32_t seq, uint32_t line,
                                            uint8_t chnl, uint8_t error,
                                            void *param)
{
    (void)seq;
    (void)line;
    (void)error;
    (void)param;
    if (chnl == APP_ISP_SP_CHN_ID && s_stage.isp_frame_end_us == 0U) {
        s_stage.isp_frame_end_us = bk_aon_rtc_get_us();
    }
}
#endif /* AOV_DEBUG_TIMER */

static void aov_ap_motion_isp_stage_register(void)
{
#if AOV_DEBUG_TIMER
    bk_isp_camera_ctlr_handle_t handle = app_isp_camera_ctlr_handle_get();

    if (handle == NULL) {
        return;
    }
    (void)bk_isp_camera_register_isr_callback(
        handle, ISR_TYPE_16LINE_DONE, aov_ap_motion_isp_line_isr,
        &s_isp_stage_isr_arg);
    (void)bk_isp_camera_register_isr_callback(
        handle, ISR_TYPE_FRAME_COMPLETE, aov_ap_motion_isp_frame_end_isr,
        &s_isp_stage_isr_arg);
#endif
}

static void aov_ap_motion_isp_stage_unregister(void)
{
#if AOV_DEBUG_TIMER
    bk_isp_camera_ctlr_handle_t handle = app_isp_camera_ctlr_handle_get();

    if (handle == NULL) {
        return;
    }
    (void)bk_isp_camera_deregister_isr_callback(
        handle, ISR_TYPE_16LINE_DONE, &s_isp_stage_isr_arg);
    (void)bk_isp_camera_deregister_isr_callback(
        handle, ISR_TYPE_FRAME_COMPLETE, &s_isp_stage_isr_arg);
#endif
}

void aov_ap_motion_stage_mark_resume(void)
{
#if AOV_DEBUG_TIMER
    s_stage.resume_us = bk_aon_rtc_get_us();
    s_stage.isp_first_line_us = 0;
    s_stage.isp_frame_end_us = 0;
    g_camera_cfg_done_us = 0;
    g_isp_cfg_done_us = 0;
#endif
}

uint64_t aov_ap_motion_last_open_us(void)
{
#if AOV_DEBUG_TIMER
    return s_bringup.open_us;
#else
    return 0;
#endif
}

uint64_t aov_ap_motion_last_frame_us(void)
{
#if AOV_DEBUG_TIMER
    return s_bringup.frame_us;
#else
    return 0;
#endif
}

/* Zero-copy: pop one completed SP frame, convert its Y plane, hand it back. */
static int aov_ap_motion_read_gray_zerocopy(uint8_t *dst, uint32_t timeout_ms)
{
    bk_isp_camera_ctlr_handle_t handle = app_isp_camera_ctlr_handle_get();
    if (handle == NULL) {
        return BK_ERR_STATE;
    }

    uint8_t channel = APP_ISP_SP_CHN_ID;

    bk_isp_camera_frame_info_t info = {0};
    info.channel = channel;
    /* port_id is an input filter; INVALID accepts any port. */
    info.port_id = BK_ISP_CAMERA_INVALID_PORT_ID;
    info.timeout = timeout_ms;

    int ret = BK_FAIL;
#if AOV_DEBUG_TIMER
    uint64_t start_us = bk_aon_rtc_get_us();
#endif
    AOV_DBG_FRAME_READ_START();
    if (bk_isp_camera_ctlr_ioctl(handle, BK_CAM_IOCTL_FRAME_DQBUF, &info) == BK_OK) {
        AOV_DBG_FRAME_READ_END();
#if AOV_DEBUG_TIMER
        s_stage.pop_us = bk_aon_rtc_get_us();
        LOGD("zerocopy pop cost %u.%u ms addr=0x%x size=%u\n",
             AOV_US_TO_MS_DEC(s_stage.pop_us - start_us),
             (unsigned)info.addr, (unsigned)info.length);
#endif
        ret = aov_ap_motion_y_to_gray((const uint8_t *)info.addr, dst);
        (void)bk_isp_camera_ctlr_ioctl(handle, BK_CAM_IOCTL_FRAME_QBUF, &info);
    } else {
        AOV_DBG_FRAME_READ_END();
        LOGE("zerocopy pop failed\n");
    }

    return ret;
}

/* Average luminance, used to tell a lighting change from a moving object. */
static uint32_t aov_ap_motion_gray_mean(const uint8_t *gray, uint32_t len)
{
    uint32_t sum = 0;
    uint32_t count = 0;

    /* Every 4th pixel is accurate enough and 4x cheaper. */
    for (uint32_t i = 0; i < len; i += 4) {
        sum += gray[i];
        count++;
    }
    return (count > 0) ? (sum / count) : 0;
}

/* Reject a seed that converged AE could not have produced in this mode. */
static bool aov_ap_motion_seed_sane(const aov_ae_warm_start_t *seed)
{
    return seed->composite_exposure != 0u &&
           seed->exposure_time_us != 0u &&
           seed->exposure_time_us <= AOV_AE_SEED_MAX_EXP_TIME_US &&
           seed->analog_gain != 0u &&
           seed->digital_gain != 0u &&
           seed->mean_luminance <= 255u;
}

/* Read and validate the persisted seed once; NULL means nothing usable. */
static const aov_ae_warm_start_t *aov_ap_motion_seed_read(
    aov_ae_warm_start_t *storage)
{
    if (aov_ap_state_machine_get_ae_warm_start(storage) != BK_OK ||
        !aov_ap_motion_seed_sane(storage)) {
        return NULL;
    }
    return storage;
}

/* Apply last cycle's exposure to sensor and ISP. Best effort.
 * Must run after app_isp_camera_sp_prepare() and before channel_turn_on(). */
static void aov_ap_motion_isp_seed(const aov_ae_warm_start_t *warm_start)
{
    bk_isp_camera_ctlr_handle_t handle = app_isp_camera_ctlr_handle_get();

    s_ae.manual_seed = false;
    s_ae.seed_mean = 0;

    if (handle == NULL) {
        LOGW("ISP seed skipped: ctlr handle is NULL\n");
        return;
    }

    if (warm_start == NULL) {
        LOGI("no usable AE warm start; ISP AE uses default\n");
        return;
    }

    bk_isp_camera_exposure_info_t info = {0};
    info.exposure_time_us = warm_start->exposure_time_us;
    info.analog_gain = warm_start->analog_gain;
    info.digital_gain = warm_start->digital_gain;
    info.composite_exposure = warm_start->composite_exposure;
    info.iso = warm_start->iso;
    info.mean_luminance = warm_start->mean_luminance;

    int ret = bk_isp_camera_ctlr_ioctl(
        handle, BK_CAM_IOCTL_SET_INITIAL_EXPOSURE, &info);
    if (ret == BK_OK) {
        LOGI("seed ISP AE: exposure=%u time=%u again=%u dgain=%u\n",
             (unsigned)warm_start->composite_exposure,
             (unsigned)warm_start->exposure_time_us,
             (unsigned)warm_start->analog_gain,
             (unsigned)warm_start->digital_gain);
        s_ae.manual_seed = true;
        s_ae.seed_mean = warm_start->mean_luminance;
    } else {
        LOGW("seed ISP AE failed: %d\n", ret);
    }
}

/* Bring the SP stream up. fast=true reuses the parked sensor; on failure the
 * parked state is dropped so the caller can cold start. */
static int aov_ap_motion_camera_start(const camera_board_config_t *config,
                                      bool fast,
                                      const aov_ae_warm_start_t *warm_start)
{
    int ret;

    if (fast) {
        ret = app_isp_camera_sp_prepare_fast(config);
        if (ret != BK_OK) {
            LOGW("hot start prepare failed: %d\n", ret);
            (void)app_camera_keepalive_release();
            return ret;
        }
    } else {
        ret = app_isp_camera_sp_prepare(config);
        if (ret != BK_OK) {
            LOGE("cold start prepare failed: %d\n", ret);
            return ret;
        }
    }

    aov_ap_motion_isp_seed(warm_start);

    /* Sensor configured; the rest only arms the stream and waits for MIPI. */
#if AOV_DEBUG_TIMER
    s_stage.cfg_us = bk_aon_rtc_get_us();
#endif
    aov_ap_motion_isp_stage_register();
    ret = app_isp_camera_sp_channel_turn_on(config);
#if AOV_DEBUG_TIMER
    s_stage.start_us = bk_aon_rtc_get_us();
#endif
    if (ret != BK_OK) {
        if (fast) {
            LOGW("hot start stream failed: %d\n", ret);
        } else {
            LOGE("cold start stream failed: %d\n", ret);
        }
        aov_ap_motion_isp_stage_unregister();
        (void)app_isp_camera_turn_off();
        if (fast) {
            /* Registers/PLL parked on I2C are stale: force a cold start. */
            (void)app_camera_keepalive_release();
        }
    }
    return ret;
}

static int aov_ap_motion_camera_open(bool *opened)
{
    camera_board_config_t *config = app_camera_board_config_get();
    int ret;

    *opened = false;

    if (config == NULL) {
        return BK_ERR_STATE;
    }

    config->isp.sp_enable = true;
    config->isp.sp_flexa = false;
    config->isp.sp_width = AOV_GRAY_WIDTH;
    config->isp.sp_height = AOV_GRAY_HEIGHT;
    config->isp.sp_format = AOV_ISP_PIXEL_FORMAT;
    config->isp.sp_buf_cnt = AOV_SP_BUF_CNT;

    /* MP is opened on the first motion event; parameters live here so the
     * record path does not depend on board defaults. */
    config->isp.mp_enable = true;
    config->isp.mp_flexa = true;
    config->isp.mp_width = config->mipi.sensor_max_width;
    config->isp.mp_height = config->mipi.sensor_max_height;
    config->isp.mp_format = AOV_ISP_PIXEL_FORMAT;

    /* Camera already prepared in this power cycle: only ensure SP streams. */
    if (app_isp_handle_get() != NULL) {
        bk_isp_camera_ctlr_handle_t handle = app_isp_camera_ctlr_handle_get();

        if (handle != NULL &&
            bk_isp_camera_channel_state_get(handle, APP_ISP_SP_CHN_ID) ==
                ISP_CHANNEL_STATE_TURN_ON) {
            return BK_OK;
        }

        AOV_DBG_WAKE_WINDOW_START();
        ret = app_isp_camera_sp_channel_turn_on(config);
        AOV_DBG_WAKE_WINDOW_END();
        if (ret != BK_OK) {
            LOGE("open ISP SP channel failed: %d\n", ret);
        } else {
            *opened = true;
        }
        return ret;
    }

    /* The early return above stays silent, so the hold-window loop does not
     * toggle GPIO32 once per frame. */
    AOV_DBG_WAKE_WINDOW_START();

    /* Read the shared seed once and use it for both sensor and ISP. */
    aov_ae_warm_start_t warm_start = {0};
    const aov_ae_warm_start_t *seed = aov_ap_motion_seed_read(&warm_start);

    if (seed != NULL) {
        int warm_ret = app_isp_camera_set_sensor_init_exposure(
            seed->composite_exposure);
        if (warm_ret == BK_OK) {
            LOGD("prepare Sensor initExposure=%u\n",
                 (unsigned)seed->composite_exposure);
        } else {
            LOGW("prepare Sensor initExposure failed: %d\n", warm_ret);
        }
    }

    /* Park the sensor across AP power-off so the next wake is a hot start. */
    (void)app_camera_keepalive_enable(AOV_CAMERA_FAST_START);

    /* Hot start first; a cold boot has no parked sensor handle. */
    ret = BK_FAIL;
    if (AOV_CAMERA_FAST_START && app_isp_camera_sensor_handle_get() != NULL) {
        ret = aov_ap_motion_camera_start(config, true, seed);
        if (ret != BK_OK) {
            LOGW("hot start failed: %d, fall back to cold start\n", ret);
        }
    }

    if (ret != BK_OK) {
        ret = aov_ap_motion_camera_start(config, false, seed);
        if (ret != BK_OK) {
            AOV_DBG_WAKE_WINDOW_END();
            LOGE("open SP-only MIPI camera failed: %d\n", ret);
            return ret;
        }
        LOGI("camera cold start ok\n");
    }
    AOV_DBG_WAKE_WINDOW_END();

    *opened = true;

    return BK_OK;
}

/* Recover a wedged SP path in the same wake. Close/open is not enough: the
 * last close resets the sensor without reloading its register table, so a cold
 * start is the only path that rebuilds CSI/ISP and produces valid frames. */
static int aov_ap_motion_camera_cold_restart(void)
{
    camera_board_config_t *config = app_camera_board_config_get();
    aov_ae_warm_start_t warm_start = {0};
    int ret;

    if (config == NULL) {
        return BK_ERR_STATE;
    }

    /* The registration table outlives the controller; drop the old entries
     * first or re-registering fails and leaves AP_T3 stamps stale. */
    aov_ap_motion_isp_stage_unregister();

    (void)app_isp_camera_turn_off();
    (void)app_camera_keepalive_release();

    ret = aov_ap_motion_camera_start(config, false,
                                     aov_ap_motion_seed_read(&warm_start));
    if (ret != BK_OK) {
        LOGE("cold restart failed: %d\n", ret);
    }
    return ret;
}

/* Hand exposure back to ISP AE. Not called from the normal check path: both
 * compared frames must share one exposure, or an AE step looks like a scene
 * change. */
int aov_ap_motion_resume_ae(void)
{
    bk_isp_camera_ctlr_handle_t handle = app_isp_camera_ctlr_handle_get();

    if (handle == NULL || s_ae.resumed) {
        return BK_OK;
    }

    int ret = bk_isp_camera_ctlr_ioctl(
        handle, BK_CAM_IOCTL_RESUME_AUTO_EXPOSURE, NULL);
    if (ret != BK_OK) {
        LOGW("resume ISP auto AE failed: %d\n", ret);
        return ret;
    }

    s_ae.resumed = true;
    LOGI("auto AE enabled\n");
    return BK_OK;
}

/* Pop frames until AE converges into the usable band or the timeout hits. */
static int aov_ap_motion_ae_repair(uint8_t *dst)
{
    uint64_t start_us = bk_aon_rtc_get_us();
    uint64_t deadline_us = start_us + (uint64_t)AOV_AE_REPAIR_TIMEOUT_MS * 1000u;
    uint32_t frames = 0;

    while (bk_aon_rtc_get_us() < deadline_us) {
        int ret = aov_ap_motion_read_gray_zerocopy(dst,
                                                   AOV_MOTION_READ_TIMEOUT_MS);
        if (ret != BK_OK) {
            LOGW("AE repair: frame read failed: %d\n", ret);
            return ret;
        }
        frames++;
        s_ae.last_mean = aov_ap_motion_gray_mean(dst, AOV_GRAY_BUFFER_SIZE);
        if (s_ae.last_mean >= AOV_AE_MEAN_MIN &&
            s_ae.last_mean <= AOV_AE_MEAN_MAX) {
            LOGI("AE repair converged: mean=%u frames=%u cost=%u.%u ms\n",
                 (unsigned)s_ae.last_mean, (unsigned)frames,
                 AOV_US_TO_MS_DEC(bk_aon_rtc_get_us() - start_us));
            return BK_OK;
        }
    }

    LOGW("AE repair timeout: mean=%u frames=%u\n",
         (unsigned)s_ae.last_mean, (unsigned)frames);
    return BK_ERR_TIMEOUT;
}

/* Pop one SP frame into dst. The first read after a real arm doubles as the
 * stream check: on timeout the camera is cold restarted in the same wake. */
static int aov_ap_motion_read_frame(uint8_t *dst, bool opened)
{
    int ret = aov_ap_motion_read_gray_zerocopy(
        dst, opened ? AOV_FIRST_FRAME_TIMEOUT_MS : AOV_MOTION_READ_TIMEOUT_MS);

    if (ret != BK_OK && opened) {
        LOGW("no first frame in %u ms, cold restart camera\n",
             (unsigned)AOV_FIRST_FRAME_TIMEOUT_MS);
        if (aov_ap_motion_camera_cold_restart() == BK_OK) {
            ret = aov_ap_motion_read_gray_zerocopy(dst,
                                                   AOV_FIRST_FRAME_TIMEOUT_MS);
        }
    }

    if (ret == BK_OK) {
        return BK_OK;
    }

    /* Fall back to the reader-copy path if the direct pop fails. */
    uint32_t frame_size = bk_image_size_get(AOV_GRAY_WIDTH, AOV_GRAY_HEIGHT,
                                            AOV_ISP_PIXEL_FORMAT);
    if (frame_size == 0u) {
        return BK_ERR_PARAM;
    }
    if (s_motion_sp_frame == NULL) {
        s_motion_sp_frame = bk_frame_buffer_malloc(MEM_SLAB_HEAP_UNCODED,
                                                   frame_size);
        if (s_motion_sp_frame == NULL) {
            return BK_ERR_NO_MEM;
        }
    }

    AOV_DBG_FRAME_READ_START();
    ret = app_isp_camera_channel_read(APP_ISP_SP_CHN_ID, s_motion_sp_frame,
                                      frame_size, AOV_MOTION_READ_TIMEOUT_MS);
    AOV_DBG_FRAME_READ_END();

    if (ret != BK_OK) {
        LOGE("read ISP SP frame failed: %d\n", ret);
        return ret;
    }

    return aov_ap_motion_y_to_gray(s_motion_sp_frame, dst);
}

#if AOV_DEBUG_TIMER
/* Per-wake stage log: subtract any two stamps to get one segment of T1/T3. */
static void aov_ap_motion_log_first_frame(uint64_t frame_start_us)
{
    LOGI("first frame after stream on: %u.%u ms\n",
         AOV_US_TO_MS_DEC(s_stage.pop_us - frame_start_us));
    LOGI("AP_STAGE resume=%llu open=%llu cam=%llu ispc=%llu cfg=%llu start=%llu isp=%llu end=%llu pop=%llu\n",
         (unsigned long long)s_stage.resume_us,
         (unsigned long long)s_stage.open_us,
         (unsigned long long)g_camera_cfg_done_us,
         (unsigned long long)g_isp_cfg_done_us,
         (unsigned long long)s_stage.cfg_us,
         (unsigned long long)s_stage.start_us,
         (unsigned long long)s_stage.isp_first_line_us,
         (unsigned long long)s_stage.isp_frame_end_us,
         (unsigned long long)s_stage.pop_us);
    /* T3-a split: camera (power/PHY/CSI), ISP device+port, AE seed. */
    if (g_camera_cfg_done_us >= s_stage.open_us &&
        g_isp_cfg_done_us >= g_camera_cfg_done_us &&
        s_stage.cfg_us >= g_isp_cfg_done_us) {
        LOGI("AP_T3A camera=%u.%u isp=%u.%u seed=%u.%u ms\n",
             AOV_US_TO_MS_DEC(g_camera_cfg_done_us - s_stage.open_us),
             AOV_US_TO_MS_DEC(g_isp_cfg_done_us - g_camera_cfg_done_us),
             AOV_US_TO_MS_DEC(s_stage.cfg_us - g_isp_cfg_done_us));
    }
    if (s_stage.isp_first_line_us >= s_stage.cfg_us) {
        /* cfg2isp: config -> first line; isp2end: ISP processing;
         * end2pop: queue delivery. */
        if (s_stage.isp_frame_end_us >= s_stage.isp_first_line_us &&
            s_stage.pop_us >= s_stage.isp_frame_end_us) {
            LOGI("AP_T3 cfg2isp=%u.%u isp2end=%u.%u end2pop=%u.%u ms\n",
                 AOV_US_TO_MS_DEC(s_stage.isp_first_line_us - s_stage.cfg_us),
                 AOV_US_TO_MS_DEC(s_stage.isp_frame_end_us -
                                  s_stage.isp_first_line_us),
                 AOV_US_TO_MS_DEC(s_stage.pop_us - s_stage.isp_frame_end_us));
        } else {
            LOGI("AP_T3 cfg2isp=%u.%u isp2pop=%u.%u ms\n",
                 AOV_US_TO_MS_DEC(s_stage.isp_first_line_us - s_stage.cfg_us),
                 AOV_US_TO_MS_DEC(s_stage.pop_us -
                                  s_stage.isp_first_line_us));
        }
    }
}
#endif

/* Keep the seeded exposure frozen while frames are compared. AE takes over
 * only when the image is unusable or its mean drifted from the seed's. */
static int aov_ap_motion_ae_guard(uint8_t *dst)
{
    uint32_t mean = s_ae.last_mean;
    bool unusable = (mean < AOV_AE_MEAN_MIN) || (mean > AOV_AE_MEAN_MAX);
    bool drifted = false;

    if (s_ae.seed_mean > 0u) {
        uint32_t delta = (mean > s_ae.seed_mean) ? (mean - s_ae.seed_mean)
                                                 : (s_ae.seed_mean - mean);
        bool breach = ((delta * 100u) / s_ae.seed_mean) >= AOV_AE_MEAN_DRIFT_PCT;

        if (breach) {
            int dir = (mean > s_ae.seed_mean) ? 1 : -1;

            s_ae.drift_streak = (dir == s_ae.drift_dir) ?
                (s_ae.drift_streak + 1u) : 1u;
            s_ae.drift_dir = dir;
            drifted = (s_ae.drift_streak >= AOV_AE_DRIFT_STREAK);
        } else {
            s_ae.drift_dir = 0;
            s_ae.drift_streak = 0;
        }
    }

    if (!unusable && !drifted) {
        return BK_OK;
    }

    bool need_repair = true;

#if AOV_MOTION_SECOND_FRAME
    /* Frame 1 is only an exposure check; pop frame 2 and compare that one. */
    {
        uint32_t mean2 = 0;

        if (aov_ap_motion_read_gray_zerocopy(dst, AOV_MOTION_READ_TIMEOUT_MS) ==
            BK_OK) {
            mean2 = aov_ap_motion_gray_mean(dst, AOV_GRAY_BUFFER_SIZE);
            s_ae.last_mean = mean2;
#if AOV_DEBUG_TIMER
            LOGI("frame2 mean=%u (%s)\n",
                 (unsigned)mean2,
                 (mean2 >= AOV_AE_MEAN_MIN && mean2 <= AOV_AE_MEAN_MAX)
                     ? "usable" : "still bad");
#endif
            need_repair = !(mean2 >= AOV_AE_MEAN_MIN &&
                            mean2 <= AOV_AE_MEAN_MAX);
        }
    }
#endif
    if (!need_repair) {
        return BK_OK;
    }

    /* Reached only when frame 2 is still unusable (or the experiment is off):
     * AE is really resumed below. */
    LOGI("frame mean %u (seed mean %u): enable auto AE\n",
         (unsigned)s_ae.last_mean, (unsigned)s_ae.seed_mean);
    if (aov_ap_motion_resume_ae() != BK_OK) {
        return BK_OK;
    }

    /* A no-motion cycle would power off within 1-2 frames; hold streaming so
     * the repaired exposure, not the broken one, is saved. */
    return aov_ap_motion_ae_repair(dst);
}

/* Complete the (exposure, mean) pair when the saved exposure has no
 * trustworthy mean. */
static void aov_ap_motion_ae_resync_seed(void)
{
    uint32_t mean = s_ae.last_mean;
    aov_ae_warm_start_t warm_start = {0};

    if (mean < AOV_AE_MEAN_MIN || mean > AOV_AE_MEAN_MAX) {
        return;
    }
    if (aov_ap_state_machine_get_ae_warm_start(&warm_start) != BK_OK) {
        return;
    }

    warm_start.mean_luminance = mean;
    if (aov_ap_state_machine_save_ae_warm_start(&warm_start) != BK_OK) {
        return;
    }

    s_ae.seed_mean = mean;
    /* The reference changed; any streak counted against the old one is void. */
    s_ae.drift_dir = 0;
    s_ae.drift_streak = 0;
    LOGI("re-arm AE seed mean=%u\n", (unsigned)mean);
}

void aov_ap_motion_begin_cycle(void)
{
    /* The rotated previous mean is stale; the freshly captured one is kept. */
    s_mean.prev_valid = false;
}

int aov_ap_motion_capture_gray(void *user_data, uint8_t *dst, uint32_t size)
{
    (void)user_data;
    if (dst == NULL || size < AOV_GRAY_BUFFER_SIZE) {
        return BK_ERR_PARAM;
    }

#if AOV_DEBUG_TIMER
    uint64_t open_start_us = bk_aon_rtc_get_us();
    s_stage.open_us = open_start_us;
#endif
    bool opened = false;
    /* camera_open() drives GPIO32 only on a real bring-up, so repeated
     * captures in the hold window leave it idle. */
    int ret = aov_ap_motion_camera_open(&opened);
    if (ret != BK_OK) {
        aov_ap_motion_note_capture(ret);
        return ret;
    }
#if AOV_DEBUG_TIMER
    s_bringup.open_us = bk_aon_rtc_get_us() - open_start_us;
    uint64_t frame_start_us = bk_aon_rtc_get_us();
#endif

    ret = aov_ap_motion_read_frame(dst, opened);
    if (ret != BK_OK) {
        aov_ap_motion_note_capture(ret);
        return ret;
    }

#if AOV_DEBUG_TIMER
    if (opened) {
        aov_ap_motion_log_first_frame(frame_start_us);
    }
#endif

    uint32_t frame1_mean = aov_ap_motion_gray_mean(dst, AOV_GRAY_BUFFER_SIZE);
    s_ae.last_mean = frame1_mean;
#if AOV_DEBUG_TIMER
    if (opened) {
        LOGI("frame1 mean=%u (seed mean=%u)\n",
             (unsigned)frame1_mean, (unsigned)s_ae.seed_mean);
    }
#endif

    if (!s_ae.resumed) {
        ret = aov_ap_motion_ae_guard(dst);
    }
    if (ret == BK_OK && !s_ae.resumed && s_ae.seed_mean == 0u) {
        aov_ap_motion_ae_resync_seed();
    }

#if AOV_DEBUG_TIMER
    if (opened && s_ae.last_mean != frame1_mean) {
        LOGI("kept frame mean=%u (frame1 replaced)\n",
             (unsigned)s_ae.last_mean);
    }
    if (ret == BK_OK) {
        s_bringup.frame_us = bk_aon_rtc_get_us() - frame_start_us;
    }
#endif

    /* Publish after the AE guard so the cached mean matches the frame dst
     * actually holds. */
    if (ret == BK_OK) {
        s_mean.prev_valid = (s_mean.capture_ptr != NULL);
        s_mean.prev = s_mean.capture;
        s_mean.capture = s_ae.last_mean;
        s_mean.capture_ptr = dst;
    }

    aov_ap_motion_note_capture(ret);
    return ret;
}

int aov_ap_motion_detect(void *user_data,
                         const uint8_t *previous,
                         const uint8_t *current,
                         uint16_t width,
                         uint16_t height,
                         bool *motion)
{
    (void)user_data;
    if (current == NULL || motion == NULL ||
        width != AOV_GRAY_WIDTH || height != AOV_GRAY_HEIGHT) {
        return BK_ERR_PARAM;
    }

    if (previous == NULL) {
        *motion = false;
        return BK_OK;
    }

    /* Verify the compile-time count buffer against the library's grouping. */
    uint32_t need = motion_detect_get_count_buffer_size(width, height);
    if (need > sizeof(s_motion_counts)) {
        LOGE("motion count buffer too small: need=%u have=%u\n",
             (unsigned)need, (unsigned)sizeof(s_motion_counts));
        return BK_ERR_NO_MEM;
    }

    motion_detect_config_t config = {
        .width = width,
        .height = height,
        .diff_threshold = AOV_MOTION_DIFF_THRESHOLD,
        .count_threshold = AOV_MOTION_COUNT_THRESHOLD,
    };
    motion_detect_result_t result = {0};
    AOV_DBG_FRAME_DIFF_START();
    uint64_t start_us = bk_aon_rtc_get_us();
    int ret = motion_detect_compare_gray(&config, current, previous,
                                         s_motion_counts, &result);
    uint64_t cost_us = bk_aon_rtc_get_us() - start_us;
    AOV_DBG_FRAME_DIFF_END();
    if (ret != MOTION_DETECT_OK) {
        LOGE("motion compare failed: %d cost=%u.%u ms\n",
             ret, AOV_US_TO_MS_DEC(cost_us));
        return BK_FAIL;
    }

    /* Use the cached means only when the pair came from consecutive captures;
     * any other caller falls back to scanning. */
    bool cached_pair = (current == s_mean.capture_ptr) && s_mean.prev_valid;
    uint32_t cur_mean = (current == s_mean.capture_ptr)
        ? s_mean.capture
        : aov_ap_motion_gray_mean(current, AOV_GRAY_BUFFER_SIZE);
    uint32_t prev_mean = cached_pair
        ? s_mean.prev
        : aov_ap_motion_gray_mean(previous, AOV_GRAY_BUFFER_SIZE);
    uint32_t mean_delta = (cur_mean > prev_mean) ? (cur_mean - prev_mean)
                                                 : (prev_mean - cur_mean);
    uint32_t ratio = (prev_mean > 0) ? ((mean_delta * 100u) / prev_mean) : 0;

    /* Changed blocks beyond a count, kept for the log only. Camera shake also
     * changes many blocks, so the verdict uses direction instead. */
    uint32_t spread = 0;
    for (uint32_t i = 0; i < MOTION_DETECT_BLOCK_COUNT; i++) {
        if (result.block_counts[i] >= AOV_MOTION_LIGHT_BLOCK_MIN_COUNT) {
            spread++;
        }
    }

    uint32_t changed = result.pos_count + result.neg_count;
    uint32_t imbalance = (result.pos_count > result.neg_count) ?
        (result.pos_count - result.neg_count) :
        (result.neg_count - result.pos_count);
    uint32_t balance = (changed > 0u) ? (imbalance * 100u / changed) : 0u;

    uint32_t light = 0;
    *motion = result.moving != 0;
    if (*motion) {
        if ((mean_delta >= AOV_MOTION_LIGHT_JUMP_LEVEL) &&
            (balance >= AOV_MOTION_LIGHT_DIR_BALANCE)) {
            light = 1;
            *motion = false;
        }
    }

    /* One summary line per comparison; inside the hold window print only a
     * verdict change (or a lighting rejection) at info level. */
    static int s_last_motion_log = -1;
    bool verdict_changed = ((int)(*motion) != s_last_motion_log) || light;
    s_last_motion_log = (int)(*motion);
    if (!verdict_changed) {
        LOGD("motion=%u total=%u cost=%u.%u ms\n",
             (unsigned)*motion, (unsigned)result.total_count,
             AOV_US_TO_MS_DEC(cost_us));
        return BK_OK;
    }

    LOGI("motion=%u total=%u max_block=%u count=%u mean=%u/%u ratio=%u "
         "spread=%u dir=%u/%u bal=%u light=%u "
         "blocks=%u,%u,%u,%u,%u,%u,%u,%u,%u cost=%u.%u ms\n",
         (unsigned)*motion, (unsigned)result.total_count,
         (unsigned)result.max_block_index,
         (unsigned)result.max_block_count,
         (unsigned)prev_mean, (unsigned)cur_mean, (unsigned)ratio,
         (unsigned)spread, (unsigned)result.pos_count,
         (unsigned)result.neg_count, (unsigned)balance, (unsigned)light,
         (unsigned)result.block_counts[0], (unsigned)result.block_counts[1],
         (unsigned)result.block_counts[2], (unsigned)result.block_counts[3],
         (unsigned)result.block_counts[4], (unsigned)result.block_counts[5],
         (unsigned)result.block_counts[6], (unsigned)result.block_counts[7],
         (unsigned)result.block_counts[8],
         AOV_US_TO_MS_DEC(cost_us));
    return BK_OK;
}

uint32_t aov_ap_motion_sp_frame_size(void)
{
    return bk_image_size_get(AOV_GRAY_WIDTH, AOV_GRAY_HEIGHT,
                             AOV_ISP_PIXEL_FORMAT);
}

void aov_ap_motion_sp_geometry(uint16_t *width, uint16_t *height)
{
    if (width != NULL) {
        *width = (uint16_t)AOV_GRAY_WIDTH;
    }
    if (height != NULL) {
        *height = (uint16_t)AOV_GRAY_HEIGHT;
    }
}

int aov_ap_motion_copy_sp_frame(uint8_t *dst, uint32_t size)
{
    uint32_t frame_size = aov_ap_motion_sp_frame_size();

    if (dst == NULL || size < frame_size) {
        return BK_ERR_PARAM;
    }

    bk_isp_camera_ctlr_handle_t handle = app_isp_camera_ctlr_handle_get();
    if (handle == NULL) {
        return BK_ERR_STATE;
    }

    uint8_t channel = APP_ISP_SP_CHN_ID;

    bk_isp_camera_frame_info_t info = {0};
    info.channel = channel;
    info.port_id = BK_ISP_CAMERA_INVALID_PORT_ID;
    info.timeout = AOV_MOTION_READ_TIMEOUT_MS;

    int ret = BK_FAIL;
    if (bk_isp_camera_ctlr_ioctl(handle, BK_CAM_IOCTL_FRAME_DQBUF, &info) == BK_OK) {
        os_memcpy(dst, (const void *)info.addr, frame_size);
        (void)bk_isp_camera_ctlr_ioctl(handle, BK_CAM_IOCTL_FRAME_QBUF, &info);
        ret = BK_OK;
    } else {
        LOGE("copy SP frame: pop failed\n");
    }

    return ret;
}

int aov_ap_motion_stop(void *user_data)
{
    bool ae_ran;
    bool manual_seed;

    (void)user_data;
    ae_ran = s_ae.resumed;
    manual_seed = s_ae.manual_seed;
    s_ae.resumed = false;
    s_ae.manual_seed = false;
    if (s_motion_sp_frame != NULL) {
        bk_frame_buffer_free(s_motion_sp_frame);
        s_motion_sp_frame = NULL;
    }

    if (app_isp_handle_get() == NULL) {
        aov_ap_motion_release_if_streak();
        return BK_OK;
    }

    bk_isp_camera_exposure_info_t info = {0};
    int ae_ret = app_isp_camera_query_exposure_info(&info);
    /* Adopt the result as next seed only when AE actually ran: a manual-seeded
     * cycle would just report the seed back. */
    if (ae_ret == BK_OK && info.composite_exposure != 0 &&
        (!manual_seed || ae_ran)) {
        aov_ae_warm_start_t warm_start = {
            .composite_exposure = info.composite_exposure,
            .exposure_time_us = info.exposure_time_us,
            .analog_gain = info.analog_gain,
            .digital_gain = info.digital_gain,
            .iso = info.iso,
            /* AE set this exposure after the last measured frame, so no mean
             * belongs to it. 0 = unknown; the next frame re-arms it. */
            .mean_luminance = 0,
            .valid = 1,
        };
        int save_ret =
            aov_ap_state_machine_save_ae_warm_start(&warm_start);
        if (save_ret == BK_OK) {
            LOGD("save AE warm-start: exposure=%u time=%u again=%u dgain=%u mean=%u\n",
                 (unsigned)info.composite_exposure,
                 (unsigned)info.exposure_time_us,
                 (unsigned)info.analog_gain,
                 (unsigned)info.digital_gain,
                 (unsigned)warm_start.mean_luminance);
        } else {
            LOGW("save AE warm-start failed: %d\n", save_ret);
        }
    } else {
        /* Expected when AE did not run; keep it out of WARN noise. */
        LOGD("query AE warm-start failed: %d\n", ae_ret);
    }

    aov_ap_motion_isp_stage_unregister();
    int ret = app_isp_camera_turn_off();
    aov_ap_motion_release_if_streak();
    return ret;
}
