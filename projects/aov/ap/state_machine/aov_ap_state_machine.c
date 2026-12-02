#include "aov_ap_state_machine.h"

#include <common/bk_include.h>
#include <components/log.h>
#include <components/system.h>
#include <modules/wdrv_common.h>
#include <os/mem.h>
#include "cache.h"
#include <os/os.h>
#include <stdint.h>
#include <driver/gpio.h>
#include <driver/aon_rtc.h>
#include "aov_debug.h"
#include "aov_ap_motion.h"
#include "aov_ap_record.h"
#if CONFIG_PM_AP_FAST_BOOT_ENABLE
#include <modules/pm.h>
#endif

#define TAG "aov_ap_sm"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)
#define LOGD(...) BK_LOGD(TAG, ##__VA_ARGS__)

typedef struct {
    bool initialized;
    bool started;
    uint32_t sequence;
    aov_ap_job_t job;
    aov_ap_state_t state;
    aov_shared_env_t *shared;
    aov_ap_backend_ops_t ops;
} aov_ap_sm_env_t;

static aov_ap_sm_env_t s_ap_sm;
/*
 * The 56 KB gray frame is allocated from the SRAM heap at init instead of
 * being a .bss array: with the fast-boot DTCM backup (64 KB) sitting in
 * .noinit, keeping the array in .bss would shrink the linker heap region
 * below the required 90 KB and fail the link.
 */
static uint8_t *s_current_gray;
static uint8_t *s_current_gray_alloc; /* base for os_free(); aligned view kept */
#if AOV_DEBUG_TIMER
static uint64_t s_wake_us;
#endif
#define AOV_GRAY_ALIGN (64u)

/* First powered cycle after a CP boot has no AE seed, and a normal wake keeps
 * the camera up for only ~100 ms (~3 frames), nowhere near converged. Run the
 * camera once for this long so the value saved at shutdown is a usable seed
 * for every later 1 s wake. 0 disables the warm-up. */
#ifndef AOV_AE_WARMUP_MS
#define AOV_AE_WARMUP_MS (10000u)
#endif

#if CONFIG_PM_AP_FAST_BOOT_ENABLE
/*
 * AP fast boot keeps the FreeRTOS execution point across AP power-off, so
 * main() and aov_ap_state_machine_start() run once for the whole product
 * lifetime. Each AP wake is a PM app_resume callback instead; the job is
 * dispatched from this worker thread so the PM task only has to post it.
 */
/* Same priority/stack as the "app" thread that used to run the job in main(). */
#define AOV_AP_JOB_TASK_PRIORITY   (BEKEN_APPLICATION_PRIORITY)
#define AOV_AP_JOB_TASK_STACK_SIZE (4096)
static beken_thread_t s_ap_job_thread;
static beken_semaphore_t s_ap_job_sem;
static volatile bool s_ap_job_requested;
static volatile bool s_ap_job_running;
#endif

static const char *const s_ap_state_names[AOV_AP_STATE_MAX] = {
    [AOV_AP_STATE_OFF] = "OFF",
    [AOV_AP_STATE_BOOTING] = "BOOTING",
    [AOV_AP_STATE_READY] = "READY",
    [AOV_AP_STATE_QR_PROVISION_CAPTURE] = "QR_PROVISION_CAPTURE",
    [AOV_AP_STATE_MOTION_DETECTING] = "MOTION_DETECTING",
    [AOV_AP_STATE_EVENT_ACTIVE] = "EVENT_ACTIVE",
    [AOV_AP_STATE_LIVE_STREAMING] = "LIVE_STREAMING",
    [AOV_AP_STATE_STOPPING] = "STOPPING",
    [AOV_AP_STATE_POWERDOWN_READY] = "POWERDOWN_READY",
    [AOV_AP_STATE_ERROR] = "ERROR",
};

const char *aov_ap_state_name(aov_ap_state_t state)
{
    if (state >= AOV_AP_STATE_MAX || s_ap_state_names[state] == NULL) {
        return "UNKNOWN";
    }
    return s_ap_state_names[state];
}

static uint32_t aov_gray_crc32(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFu;

    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint32_t bit = 0; bit < 8; bit++) {
            uint32_t mask = (uint32_t)-(int32_t)(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }

    return ~crc;
}

static void aov_ap_set_state(aov_ap_state_t state)
{
    aov_ap_state_t previous = s_ap_sm.state;

    if (state >= AOV_AP_STATE_MAX) {
        return;
    }

    s_ap_sm.state = state;
    if (s_ap_sm.shared) {
        s_ap_sm.shared->ap_state = state;
    }
    LOGI("AOV state: %s -> %s, job=%u seq=%u\n",
         aov_ap_state_name(previous), aov_ap_state_name(state),
         (unsigned)s_ap_sm.job, (unsigned)s_ap_sm.sequence);
}

static bk_err_t aov_ap_send_report(aov_ap_report_id_t report_id, int result,
                                   const aov_gray_frame_desc_t *gray)
{
    aov_ap_report_t report = {
        .magic = AOV_PROTOCOL_MAGIC,
        .version = AOV_PROTOCOL_VERSION,
        .size = sizeof(aov_ap_report_t),
        .sequence = s_ap_sm.sequence,
        .report_id = report_id,
        .ap_state = s_ap_sm.state,
        .result = result,
    };

    if (gray) {
        os_memcpy(&report.gray, gray, sizeof(report.gray));
    }

    int ret = bk_wdrv_customer_transfer(AOV_IPC_CMD_AP_REPORT,
                                        (uint8_t *)&report,
                                        sizeof(report));
    if (ret != BK_OK) {
        LOGE("send report %u failed: %d\n", (unsigned)report_id, ret);
    }
    return ret;
}

static bk_err_t aov_ap_query_shared_env(void)
{
    uint8_t response[sizeof(uint32_t)] = {0};
    uint16_t response_len = 0;

    int ret = bk_wdrv_customer_transfer_rsp(AOV_IPC_CMD_GET_SHARED_ENV_ADDR,
                                            NULL, 0,
                                            response, sizeof(response),
                                            &response_len);
    if (ret != BK_OK || response_len < sizeof(uint32_t)) {
        LOGW("query shared env failed: ret=%d len=%u\n", ret, response_len);
        return BK_FAIL;
    }

    uint32_t address;
    os_memcpy(&address, response, sizeof(address));
    s_ap_sm.shared = (aov_shared_env_t *)(uintptr_t)address;
    if (s_ap_sm.shared == NULL ||
        s_ap_sm.shared->magic != AOV_PROTOCOL_MAGIC ||
        s_ap_sm.shared->version != AOV_PROTOCOL_VERSION ||
        s_ap_sm.shared->size != sizeof(aov_shared_env_t)) {
        LOGE("invalid shared env: %p\n", s_ap_sm.shared);
        s_ap_sm.shared = NULL;
        return BK_FAIL;
    }

    s_ap_sm.sequence = s_ap_sm.shared->sequence;
    s_ap_sm.job = (aov_ap_job_t)s_ap_sm.shared->pending_job;
    if (s_ap_sm.job >= AOV_AP_JOB_MAX) {
        LOGE("invalid pending job=%u\n", (unsigned)s_ap_sm.job);
        s_ap_sm.job = AOV_AP_JOB_NONE;
        return BK_FAIL;
    }

    if (s_ap_sm.shared->previous_gray.valid) {
        LOGI("AP boot found saved gray: frame=%u timestamp=%u crc=0x%x addr=0x%x\n",
             (unsigned)s_ap_sm.shared->previous_gray.frame_id,
             (unsigned)s_ap_sm.shared->previous_gray.timestamp_ms,
             (unsigned)s_ap_sm.shared->previous_gray.crc32,
             (unsigned)s_ap_sm.shared->previous_gray.buffer_addr);
    } else {
        LOGI("AP boot has no saved gray; create baseline from current session\n");
    }

    if (s_ap_sm.shared->previous_ae.valid) {
        const aov_ae_warm_start_t *ae = &s_ap_sm.shared->previous_ae;
        LOGI("AP boot found AE warm-start: exposure=%u time=%u again=%u dgain=%u\n",
             (unsigned)ae->composite_exposure,
             (unsigned)ae->exposure_time_us,
             (unsigned)ae->analog_gain,
             (unsigned)ae->digital_gain);
    } else {
        LOGI("AP boot has no AE warm-start; use Sensor default\n");
    }

    return BK_OK;
}

static void aov_ap_copy_current_gray_to_cp(aov_gray_frame_desc_t *desc)
{
    os_memset(desc, 0, sizeof(*desc));
    if (s_ap_sm.shared == NULL) {
        return;
    }

    uint8_t *dst = (uint8_t *)(uintptr_t)
        s_ap_sm.shared->previous_gray.buffer_addr;
    if (dst == NULL ||
        s_ap_sm.shared->previous_gray.data_length < AOV_GRAY_BUFFER_SIZE) {
        LOGE("invalid CP gray buffer\n");
        return;
    }

    os_memcpy(dst, s_current_gray, AOV_GRAY_BUFFER_SIZE);
    bk_dcache_clean_for_producer(dst, AOV_GRAY_BUFFER_SIZE);
    desc->frame_id = s_ap_sm.shared->previous_gray.frame_id + 1;
    desc->timestamp_ms = rtos_get_time();
    desc->buffer_addr = (uint32_t)(uintptr_t)dst;
    desc->data_length = AOV_GRAY_BUFFER_SIZE;
    desc->crc32 = aov_gray_crc32(s_current_gray, AOV_GRAY_BUFFER_SIZE);
    desc->width = AOV_GRAY_WIDTH;
    desc->height = AOV_GRAY_HEIGHT;
    desc->stride = AOV_GRAY_STRIDE;
    desc->format = 0;
    desc->valid = 1;
}

static void aov_ap_stop_and_report_ready(bool save_gray)
{
    aov_gray_frame_desc_t gray = {0};

    /* MP + H.264 must be unbound and powered down before the camera pipeline
     * is torn down, on both the normal and the error path. */
    (void)aov_ap_record_stop();

    AOV_DBG_AP_OFF_START();
#if AOV_DEBUG_TIMER
    uint64_t t_start_us = bk_aon_rtc_get_us();
#endif

    /*
     * Preserve the final gray frame before stopping the camera pipeline.
     * Report it after stop completes so CP still gates power-off on a fully
     * quiesced AP.
     */
    if (save_gray) {
        aov_ap_copy_current_gray_to_cp(&gray);
    }
#if AOV_DEBUG_TIMER
    uint64_t t_gray_us = bk_aon_rtc_get_us();
#endif

    aov_ap_set_state(AOV_AP_STATE_STOPPING);
    if (s_ap_sm.ops.stop_all) {
        s_ap_sm.ops.stop_all(s_ap_sm.ops.user_data);
    }
#if AOV_DEBUG_TIMER
    uint64_t t_stop_us = bk_aon_rtc_get_us();
#endif
#if CONFIG_PM_AP_FAST_BOOT_ENABLE
    /* Camera/ISP are now quiesced, so PM may power the AP off again. */
    s_ap_job_running = false;
#endif

    if (gray.valid) {
        aov_ap_send_report(AOV_AP_REPORT_LAST_GRAY_READY, BK_OK, &gray);
    }

    aov_ap_set_state(AOV_AP_STATE_POWERDOWN_READY);
    aov_ap_send_report(AOV_AP_REPORT_POWERDOWN_READY, BK_OK, NULL);
    /* Drop the debug pin before the log: end_rtc_us must be the real
     * AP_OFF_END edge, because the CP subtracts it from its own powerdown
     * start to measure the low segment before POWERDOWN_START. */
    AOV_DBG_AP_OFF_END();
#if AOV_DEBUG_TIMER
    {
        uint64_t t_end_us = bk_aon_rtc_get_us();

        LOGI("AP_TIME stop gray=%u stop_all=%u report=%u total=%u end_rtc_us=%llu\n",
             (unsigned)(t_gray_us - t_start_us),
             (unsigned)(t_stop_us - t_gray_us),
             (unsigned)(t_end_us - t_stop_us),
             (unsigned)(t_end_us - t_start_us),
             (unsigned long long)t_end_us);
    }
#endif
}

static void aov_ap_fail_and_stop(int result)
{
    aov_ap_set_state(AOV_AP_STATE_ERROR);
    aov_ap_send_report(AOV_AP_REPORT_ERROR, result, NULL);
    aov_ap_stop_and_report_ready(false);
}

static bk_err_t aov_ap_prepare_previous_gray(uint8_t **previous)
{
    if (previous == NULL || s_ap_sm.shared == NULL) {
        return BK_ERR_STATE;
    }

    if (!s_ap_sm.shared->previous_gray.valid) {
        return BK_ERR_NOT_FOUND;
    }

    *previous = (uint8_t *)(uintptr_t)
        s_ap_sm.shared->previous_gray.buffer_addr;
    LOGI("use saved gray for first comparison: frame=%u crc=0x%x\n",
         (unsigned)s_ap_sm.shared->previous_gray.frame_id,
         (unsigned)s_ap_sm.shared->previous_gray.crc32);
    return (*previous != NULL) ? BK_OK : BK_ERR_STATE;
}

#if AOV_AE_WARMUP_MS > 0
/* Keep capturing (and discarding) frames so ISP AE keeps stepping. The last
 * gray frame stays in s_current_gray and its mean is what gets saved as the
 * seed reference when the camera is stopped. */
static void aov_ap_run_ae_warmup(void)
{
    uint64_t start_us = bk_aon_rtc_get_us();
    uint32_t frames = 0;

    LOGI("no AE seed: warm up %u ms before saving one\n",
         (unsigned)AOV_AE_WARMUP_MS);
    while ((bk_aon_rtc_get_us() - start_us) <
           ((uint64_t)AOV_AE_WARMUP_MS * 1000u)) {
        int ret = s_ap_sm.ops.capture_gray(s_ap_sm.ops.user_data,
                                           s_current_gray,
                                           AOV_GRAY_BUFFER_SIZE);
        if (ret != BK_OK) {
            LOGE("AE warmup capture failed: %d after %u frames\n",
                 ret, (unsigned)frames);
            break;
        }
        frames++;
    }
    LOGI("AE warmup done: frames=%u cost=%u.%u ms\n", (unsigned)frames,
         AOV_US_TO_MS_DEC(bk_aon_rtc_get_us() - start_us));
}
#endif

static void aov_ap_run_motion_check(void)
{
    bool motion = false;
    bool motion_seen = false;
    bool first_motion_pending = false;
    uint32_t last_motion_ms = 0;
    uint32_t event_start_ms = 0;
    uint32_t comparison_count = 0;
    int ret;

    aov_ap_set_state(AOV_AP_STATE_MOTION_DETECTING);
    if (!s_ap_sm.ops.capture_gray) {
        aov_ap_fail_and_stop(BK_ERR_NOT_SUPPORT);
        return;
    }

    ret = s_ap_sm.ops.capture_gray(s_ap_sm.ops.user_data,
                                   s_current_gray,
                                   AOV_GRAY_BUFFER_SIZE);
    if (ret != BK_OK) {
        aov_ap_fail_and_stop(ret);
        return;
    }

#if AOV_AE_WARMUP_MS > 0
    /* No seed yet means this is the first powered cycle after a CP boot (or
     * the previous seed was dropped). A 1 s wake gives AE only ~3 frames, so
     * converge once here; aov_ap_motion_stop() then saves this result as the
     * seed for every later cycle. Detection is skipped this cycle anyway, so
     * the extra time does not cost a comparison. */
    {
        aov_ae_warm_start_t seed = {0};
        if (aov_ap_state_machine_get_ae_warm_start(&seed) != BK_OK) {
            aov_ap_run_ae_warmup();
        }
    }
#endif

    if (!s_ap_sm.shared || !s_ap_sm.shared->previous_gray.valid) {
        /*
         * First cycle after a cold boot: there is no baseline to compare
         * against. Seed the baseline with the frame just captured and finish
         * the job without running detection, instead of comparing two samples
         * taken moments apart (which only yields unreliable motion results).
         */
        LOGI("no saved gray; seed baseline only, skip detection this cycle\n");
        aov_ap_stop_and_report_ready(true);
        aov_ap_send_report(AOV_AP_REPORT_NO_MOTION, BK_OK, NULL);
        return;
    }

    uint8_t *previous = NULL;
    ret = aov_ap_prepare_previous_gray(&previous);
    if (ret != BK_OK) {
        aov_ap_fail_and_stop(ret);
        return;
    }
    /* Comparison 1 uses a baseline from another session, so the detector's
     * cached "previous frame" mean does not describe it. */
    aov_ap_motion_begin_cycle();

    if (!s_ap_sm.ops.motion_detect) {
        aov_ap_fail_and_stop(BK_ERR_NOT_SUPPORT);
        return;
    }
    while (true) {
        /* Compare the frame captured this iteration against the previous one.
         * First pass uses the baseline saved by the last AP session; later
         * passes use the frame just before the current one. */
        ret = s_ap_sm.ops.motion_detect(s_ap_sm.ops.user_data,
                                        previous, s_current_gray,
                                        AOV_GRAY_WIDTH, AOV_GRAY_HEIGHT,
                                        &motion);
        if (ret != BK_OK) {
            aov_ap_fail_and_stop(ret);
            return;
        }
#if AOV_DEBUG_FORCE_MOTION_FRAMES > 0
        /* Bring-up: pretend motion for the first few frames of the cycle so the
         * MP + H.264 event path can be measured on a static scene. */
        {
            static uint32_t s_forced_frames;
            if (s_forced_frames < AOV_DEBUG_FORCE_MOTION_FRAMES) {
                s_forced_frames++;
                motion = true;
                LOGI("FORCED motion (%u/%u)\n", (unsigned)s_forced_frames,
                     (unsigned)AOV_DEBUG_FORCE_MOTION_FRAMES);
            }
        }
#endif
        comparison_count++;
        /* Only the first comparison of a wake cycle is a timeline anchor; the
         * per-frame repeats inside the hold window are pure noise. */
        if (comparison_count == 1) {
#if AOV_DEBUG_TIMER
            uint64_t wake_us = bk_aon_rtc_get_us() - s_wake_us;
            LOGI("motion comparison[1] source=saved_previous result=%u | "
                 "wake->result=%u.%u ms open=%u.%u ms frame=%u.%u ms\n",
                 (unsigned)motion,
                 AOV_US_TO_MS_DEC(wake_us),
                 AOV_US_TO_MS_DEC(aov_ap_motion_last_open_us()),
                 AOV_US_TO_MS_DEC(aov_ap_motion_last_frame_us()));
#else
            LOGI("motion comparison[1] source=saved_previous result=%u\n",
                 (unsigned)motion);
#endif
        } else {
            LOGD("motion comparison[%u] result=%u\n",
                 (unsigned)comparison_count, (unsigned)motion);
        }

        if (motion) {
            if (comparison_count == 1 && !motion_seen) {
                /*
                 * The first comparison uses the baseline saved by the previous
                 * AP session. A single-frame artifact there (sensor warm-up,
                 * unseeded AWB/gamma/black-level) looks exactly like motion,
                 * and entering the hold window would keep the AP awake for
                 * AOV_EVENT_HOLD_MS. Require the next frame to confirm.
                 */
                first_motion_pending = true;
                LOGI("first comparison motion unconfirmed; re-check next frame\n");
            } else {
                last_motion_ms = rtos_get_time();
                if (!motion_seen) {
                    motion_seen = true;
                    event_start_ms = last_motion_ms;
                    first_motion_pending = false;
                    /* Motion is confirmed: the hold window only needs a good
                     * picture, so let AE converge from here on. */
                    (void)aov_ap_motion_resume_ae();
                    aov_ap_send_report(AOV_AP_REPORT_MOTION_DETECTED, BK_OK, NULL);
                    /* Event recording measurement: hot-open MP and encode.
                     * A failure only costs the recording, detection goes on. */
                    if (aov_ap_record_start(bk_aon_rtc_get_us()) != BK_OK) {
                        LOGW("event record start failed; keep motion only\n");
                    }
                }
                LOGD("motion continues; hold window restarted (%u ms)\n",
                     (unsigned)AOV_EVENT_HOLD_MS);
            }
        } else {
            if (!motion_seen) {
                /*
                 * Initial check found no motion: finish this AOV job
                 * immediately. The hold window only applies after motion has
                 * been observed during this job.
                 */
                if (first_motion_pending) {
                    LOGI("first comparison motion not confirmed; stop camera\n");
                } else {
                    LOGI("initial check has no motion; stop camera\n");
                }
                break;
            }

            uint32_t idle_ms = rtos_get_time() - last_motion_ms;
            LOGD("motion ended candidate: idle %u/%u ms\n",
                 (unsigned)idle_ms, (unsigned)AOV_EVENT_HOLD_MS);
            if (idle_ms >= AOV_EVENT_HOLD_MS) {
                break;
            }
        }

        if (motion_seen &&
            (rtos_get_time() - event_start_ms) >= AOV_EVENT_MAX_MS) {
            LOGI("event reached max duration %u ms; stop\n",
                 (unsigned)AOV_EVENT_MAX_MS);
            break;
        }

        /* Current frame becomes the reference for the next frame. */
        os_memcpy(previous, s_current_gray, AOV_GRAY_BUFFER_SIZE);
        ret = s_ap_sm.ops.capture_gray(s_ap_sm.ops.user_data,
                                       s_current_gray,
                                       AOV_GRAY_BUFFER_SIZE);
        if (ret != BK_OK) {
            aov_ap_fail_and_stop(ret);
            return;
        }
    }

    LOGI("motion event finished; close camera before notifying CP\n");
    aov_ap_stop_and_report_ready(true);
    aov_ap_send_report(motion_seen ? AOV_AP_REPORT_EVENT_DONE :
                                     AOV_AP_REPORT_NO_MOTION,
                       BK_OK, NULL);
}

static void aov_ap_run_job(void)
{
    aov_ap_set_state(AOV_AP_STATE_BOOTING);
    aov_ap_send_report(AOV_AP_REPORT_BOOT_READY, BK_OK, NULL);
    aov_ap_set_state(AOV_AP_STATE_READY);

    switch (s_ap_sm.job) {
        case AOV_AP_JOB_QR_PROVISION:
            aov_ap_set_state(AOV_AP_STATE_QR_PROVISION_CAPTURE);
            if (!s_ap_sm.ops.qr_provision_start ||
                s_ap_sm.ops.qr_provision_start(s_ap_sm.ops.user_data) != BK_OK) {
                aov_ap_fail_and_stop(BK_ERR_NOT_SUPPORT);
            }
            break;
        case AOV_AP_JOB_WIFI_CONNECT:
            LOGI("wait for CP WiFi credentials command\n");
            break;
        case AOV_AP_JOB_MOTION_CHECK:
            aov_ap_run_motion_check();
            break;
        case AOV_AP_JOB_LIVE_STREAM:
            aov_ap_set_state(AOV_AP_STATE_LIVE_STREAMING);
            if (!s_ap_sm.ops.live_start ||
                s_ap_sm.ops.live_start(s_ap_sm.ops.user_data) != BK_OK) {
                aov_ap_fail_and_stop(BK_ERR_NOT_SUPPORT);
            } else {
                aov_ap_send_report(AOV_AP_REPORT_LIVE_STARTED, BK_OK, NULL);
            }
            break;
        case AOV_AP_JOB_NORMAL_BOOT:
        case AOV_AP_JOB_NONE:
            LOGI("normal AP boot, state machine remains ready\n");
            break;
        default:
            aov_ap_fail_and_stop(BK_ERR_PARAM);
            break;
    }
}

#if CONFIG_PM_AP_FAST_BOOT_ENABLE
/* CP writes the pending job into the shared env right before it wakes the AP. */
static void aov_ap_refresh_job_from_shared(void)
{
    if (s_ap_sm.shared == NULL) {
        return;
    }
    if (s_ap_sm.shared->pending_job >= AOV_AP_JOB_MAX) {
        LOGE("invalid pending job %u\n",
             (unsigned)s_ap_sm.shared->pending_job);
        return;
    }

    s_ap_sm.sequence = s_ap_sm.shared->sequence;
    s_ap_sm.job = (aov_ap_job_t)s_ap_sm.shared->pending_job;
}

static void aov_ap_request_job(void)
{
    if (s_ap_job_sem == NULL || s_ap_job_requested) {
        return;
    }

    s_ap_job_requested = true;
    if (rtos_set_semaphore(&s_ap_job_sem) != BK_OK) {
        LOGE("request job: set semaphore failed\n");
    }
}

static void aov_ap_job_task(void *arg)
{
    (void)arg;

    for (;;) {
        if (rtos_get_semaphore(&s_ap_job_sem, BEKEN_WAIT_FOREVER) != BK_OK) {
            continue;
        }

        s_ap_job_requested = false;
        if (s_ap_sm.shared == NULL) {
            continue;
        }

        aov_ap_refresh_job_from_shared();
        s_ap_job_running = true;
        aov_ap_run_job();
        s_ap_job_running = false;
    }
}

static bk_err_t aov_ap_pm_prepare_power_off(void *arg)
{
    (void)arg;

    /*
     * Runs from the CPU2 idle path with interrupts disabled: only touch the
     * lock-free flag. A job in progress still owns the camera pipeline and
     * must not be cut by an AP power-off.
     */
    return s_ap_job_running ? BK_ERR_BUSY : BK_OK;
}

static bk_err_t aov_ap_pm_app_resume(void *arg)
{
    (void)arg;

    /* Stage boundary: AP is up and inside app_resume. Everything before this
     * point is AP boot, everything after is job dispatch + camera bring-up.
     * Software stamp for the log, and the GPIO32 split that separates
     * "CP tick -> ap_resume" from "ap_resume -> camera_open". */
    aov_ap_motion_stage_mark_resume();
    AOV_DBG_WAKE_STAGE();

    /* main() already returned on the cold boot; this is the only per-wake hook. */
    LOGI("fast boot resume: pending_job=%u seq=%u\n",
         (unsigned)((s_ap_sm.shared != NULL) ?
                        s_ap_sm.shared->pending_job : AOV_AP_JOB_NONE),
         (unsigned)((s_ap_sm.shared != NULL) ?
                        s_ap_sm.shared->sequence : 0u));
#if AOV_DEBUG_TIMER
    s_wake_us = bk_aon_rtc_get_us();
#endif
    aov_ap_request_job();
    return BK_OK;
}

static const pm_ap_power_ops_t s_aov_ap_pm_ops = {
    .name = "aov_motion",
    .prepare_power_off = aov_ap_pm_prepare_power_off,
    .app_resume = aov_ap_pm_app_resume,
    .priority = PM_AP_POWER_PRIORITY_APPLICATION,
};

static bk_err_t aov_ap_job_task_start(void)
{
    if (s_ap_job_thread != NULL) {
        return BK_OK;
    }

    bk_err_t ret = rtos_init_semaphore(&s_ap_job_sem, 1);
    if (ret != BK_OK) {
        LOGE("init job semaphore failed: %d\n", ret);
        return ret;
    }

    ret = rtos_create_thread(&s_ap_job_thread,
                             AOV_AP_JOB_TASK_PRIORITY,
                             "aov_ap_job",
                             aov_ap_job_task,
                             AOV_AP_JOB_TASK_STACK_SIZE,
                             NULL);
    if (ret != BK_OK) {
        LOGE("create job thread failed: %d\n", ret);
        rtos_deinit_semaphore(&s_ap_job_sem);
        s_ap_job_sem = NULL;
    }
    return ret;
}
#endif /* CONFIG_PM_AP_FAST_BOOT_ENABLE */

bk_err_t aov_ap_state_machine_init(const aov_ap_backend_ops_t *ops)
{
    if (s_ap_sm.initialized) {
        return BK_OK;
    }

    os_memset(&s_ap_sm, 0, sizeof(s_ap_sm));
    if (s_current_gray == NULL) {
        s_current_gray_alloc = os_malloc(AOV_GRAY_BUFFER_SIZE + AOV_GRAY_ALIGN - 1u);
        if (s_current_gray_alloc == NULL) {
            LOGE("alloc gray buffer (%u B) failed\n",
                 (unsigned)AOV_GRAY_BUFFER_SIZE);
            return BK_ERR_NO_MEM;
        }
        s_current_gray = (uint8_t *)(((uintptr_t)s_current_gray_alloc +
                                      AOV_GRAY_ALIGN - 1u) &
                                     ~(uintptr_t)(AOV_GRAY_ALIGN - 1u));
        os_memset(s_current_gray, 0, AOV_GRAY_BUFFER_SIZE);
    }
    s_ap_sm.state = AOV_AP_STATE_OFF;
    s_ap_sm.job = AOV_AP_JOB_NORMAL_BOOT;
    if (ops) {
        os_memcpy(&s_ap_sm.ops, ops, sizeof(s_ap_sm.ops));
    }

    if (aov_ap_query_shared_env() != BK_OK) {
        LOGW("continue as normal AP boot without AOV shared env\n");
        s_ap_sm.job = AOV_AP_JOB_NORMAL_BOOT;
    }
    s_ap_sm.initialized = true;
    return BK_OK;
}

bk_err_t aov_ap_state_machine_start(void)
{
    if (!s_ap_sm.initialized) {
        return BK_FAIL;
    }
    if (s_ap_sm.started) {
        return BK_OK;
    }
    s_ap_sm.started = true;

    if (s_ap_sm.shared == NULL) {
        aov_ap_set_state(AOV_AP_STATE_READY);
        return BK_OK;
    }

#if CONFIG_PM_AP_FAST_BOOT_ENABLE
    /*
     * Fast boot: the first job is posted exactly like a later AP wake-up, so
     * cold boot and resume share the same job dispatch path.
     */
    bk_err_t ret = bk_pm_ap_power_ops_register(&s_aov_ap_pm_ops);
    if (ret == BK_OK && aov_ap_job_task_start() == BK_OK) {
        LOGI("AP fast boot enabled; job runs in worker thread\n");
        aov_ap_request_job();
        return BK_OK;
    }

    LOGE("AP fast boot setup failed (ops=%d); run job synchronously\n", ret);
    if (ret == BK_OK) {
        (void)bk_pm_ap_power_ops_unregister(&s_aov_ap_pm_ops);
    }
#endif

    aov_ap_run_job();
    return BK_OK;
}

bk_err_t aov_ap_state_machine_deinit(void)
{
    if (!s_ap_sm.initialized) {
        return BK_OK;
    }
    if (s_ap_sm.ops.stop_all) {
        s_ap_sm.ops.stop_all(s_ap_sm.ops.user_data);
    }
    if (s_current_gray_alloc != NULL) {
        os_free(s_current_gray_alloc);
        s_current_gray_alloc = NULL;
        s_current_gray = NULL;
    }
    os_memset(&s_ap_sm, 0, sizeof(s_ap_sm));
    s_ap_sm.state = AOV_AP_STATE_OFF;
    return BK_OK;
}

aov_ap_job_t aov_ap_state_machine_get_pending_job(void)
{
    return s_ap_sm.job;
}

aov_ap_state_t aov_ap_state_machine_get_state(void)
{
    return s_ap_sm.state;
}

bk_err_t aov_ap_state_machine_get_ae_warm_start(
    aov_ae_warm_start_t *info)
{
    if (info == NULL || s_ap_sm.shared == NULL) {
        return BK_ERR_PARAM;
    }
    if (!s_ap_sm.shared->previous_ae.valid) {
        return BK_ERR_NOT_FOUND;
    }

    *info = s_ap_sm.shared->previous_ae;
    return BK_OK;
}

bk_err_t aov_ap_state_machine_save_ae_warm_start(
    const aov_ae_warm_start_t *info)
{
    if (info == NULL || s_ap_sm.shared == NULL ||
        info->composite_exposure == 0) {
        return BK_ERR_PARAM;
    }

    aov_ae_warm_start_t copy = *info;
    copy.valid = 0;
    s_ap_sm.shared->previous_ae.valid = 0;
    s_ap_sm.shared->previous_ae = copy;
    s_ap_sm.shared->previous_ae.valid = 1;
    return BK_OK;
}

bk_err_t aov_ap_state_machine_report_qr_credential(const void *data, uint16_t len)
{
    (void)data;
    (void)len;
    if (s_ap_sm.state != AOV_AP_STATE_QR_PROVISION_CAPTURE) {
        return BK_ERR_STATE;
    }
    return aov_ap_send_report(AOV_AP_REPORT_QR_CREDENTIAL, BK_OK, NULL);
}

bk_err_t aov_ap_state_machine_report_wifi_result(bool connected, int result)
{
    if (s_ap_sm.job != AOV_AP_JOB_WIFI_CONNECT) {
        return BK_ERR_STATE;
    }

    return aov_ap_send_report(
        connected ? AOV_AP_REPORT_WIFI_CONNECTED :
                    AOV_AP_REPORT_WIFI_CONNECT_FAILED,
        result,
        NULL);
}

bk_err_t aov_ap_state_machine_test_complete_qr_provision(void)
{
    bk_err_t ret;

    if (!s_ap_sm.initialized || !s_ap_sm.started ||
        (s_ap_sm.job != AOV_AP_JOB_QR_PROVISION &&
         s_ap_sm.job != AOV_AP_JOB_WIFI_CONNECT)) {
        return BK_ERR_STATE;
    }

    if (s_ap_sm.state == AOV_AP_STATE_QR_PROVISION_CAPTURE &&
        s_ap_sm.ops.qr_provision_stop) {
        s_ap_sm.ops.qr_provision_stop(s_ap_sm.ops.user_data);
    }

    s_ap_sm.job = AOV_AP_JOB_WIFI_CONNECT;
    aov_ap_set_state(AOV_AP_STATE_READY);

    ret = aov_ap_state_machine_report_wifi_result(true, BK_OK);
    if (ret != BK_OK) {
        return ret;
    }

    return aov_ap_state_machine_start_motion_check();
}

bk_err_t aov_ap_state_machine_start_motion_check(void)
{
    if (!s_ap_sm.initialized || !s_ap_sm.started ||
        s_ap_sm.job != AOV_AP_JOB_WIFI_CONNECT ||
        s_ap_sm.state != AOV_AP_STATE_READY) {
        return BK_ERR_STATE;
    }

    s_ap_sm.job = AOV_AP_JOB_MOTION_CHECK;
    aov_ap_run_motion_check();
    return BK_OK;
}

bk_err_t aov_ap_state_machine_notify_event_done(int result)
{
    if (s_ap_sm.state != AOV_AP_STATE_EVENT_ACTIVE) {
        return BK_ERR_STATE;
    }
    if (s_ap_sm.ops.event_stop) {
        s_ap_sm.ops.event_stop(s_ap_sm.ops.user_data);
    }
    aov_ap_send_report(AOV_AP_REPORT_EVENT_DONE, result, NULL);
    aov_ap_stop_and_report_ready(true);
    return BK_OK;
}

bk_err_t aov_ap_state_machine_notify_live_stopped(int result)
{
    if (s_ap_sm.state != AOV_AP_STATE_LIVE_STREAMING) {
        return BK_ERR_STATE;
    }
    if (s_ap_sm.ops.live_stop) {
        s_ap_sm.ops.live_stop(s_ap_sm.ops.user_data);
    }
    aov_ap_send_report(AOV_AP_REPORT_LIVE_STOPPED, result, NULL);
    aov_ap_stop_and_report_ready(false);
    return BK_OK;
}
