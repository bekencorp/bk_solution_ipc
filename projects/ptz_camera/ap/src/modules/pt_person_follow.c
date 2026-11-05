#include "pt_person_follow.h"

#include <stddef.h>
#include <stdint.h>

#include <os/os.h>

#include "pt_motor.h"

/* Unified target follow engine:
 * - Mode B (person): pt_person_follow_update() takes the NPU box center;
 * - Mode A (motion): pt_person_follow_update_motion() takes the frame-diff
 *   centroid.
 * Both inputs are normalized to Q7 coordinates (0..512, screen center 256)
 * and share one control law:
 *   5-sample window + trend consistency + median + lead + dead zone +
 *   single-axis priority + pulse motor control + cooldown + settle tail
 * (follows the customer project ty_user_md.c strategy, replacing the
 * original EMA + bang-bang control).
 */
#define PT_FOLLOW_COORD_SCALE    (512u)
#define PT_FOLLOW_CENTER_Q       (256u)
#define PT_FOLLOW_HIST           (5u)     /* centroid sample window length */
#define PT_FOLLOW_MIN_SAMPLES    (3u)     /* minimum samples before deciding */
#define PT_FOLLOW_OPPOSE_MAX     (1u)     /* max steps opposing the trend */
#define PT_FOLLOW_DEAD_ZONE_Q    (56u)    /* center dead zone (Q7) */
#define PT_FOLLOW_PULSE_MIN_MS   (120u)   /* minimum motor pulse */
#define PT_FOLLOW_PULSE_MAX_MS   (600u)   /* maximum motor pulse */
#define PT_FOLLOW_COOLDOWN_MS    (600u)   /* minimum interval between pulses */
#define PT_FOLLOW_SETTLE_MIN_MS  (300u)   /* settle tail lower bound */
#define PT_FOLLOW_SETTLE_MAX_MS  (1500u)  /* settle tail upper bound */
#define PT_FOLLOW_STEP_MS        (2u)     /* motor normal speed: 2ms tick x div=1 = 2ms/step */
#define PT_FOLLOW_SCORE_MIN      (0.60f)  /* mode B person score threshold */

typedef struct {
    uint32_t x[PT_FOLLOW_HIST];
    uint32_t y[PT_FOLLOW_HIST];
    uint32_t count;
} pt_follow_hist_t;

typedef struct {
    pt_follow_hist_t hist;
    uint32_t last_pulse_ms;
    uint32_t settle_until_ms;
    bool has_pulse;
} pt_follow_ctx_t;

static volatile bool s_manual_override;
static pt_follow_ctx_t s_follow;

static void pt_follow_hist_reset(void)
{
    s_follow.hist.count = 0u;
}

static void pt_follow_reset(void)
{
    pt_follow_hist_reset();
    s_follow.settle_until_ms = 0u;
    s_follow.has_pulse = false;
}

static void pt_follow_hist_push(uint32_t x_q7, uint32_t y_q7)
{
    pt_follow_hist_t *hist = &s_follow.hist;
    uint32_t i;

    if (hist->count < PT_FOLLOW_HIST) {
        hist->x[hist->count] = x_q7;
        hist->y[hist->count] = y_q7;
        hist->count++;
        return;
    }
    for (i = 1u; i < PT_FOLLOW_HIST; i++) {
        hist->x[i - 1u] = hist->x[i];
        hist->y[i - 1u] = hist->y[i];
    }
    hist->x[PT_FOLLOW_HIST - 1u] = x_q7;
    hist->y[PT_FOLLOW_HIST - 1u] = y_q7;
}

/* Trend consistency: if steps opposing the overall trend exceed the
 * threshold the window is considered jittery and no decision is made
 * this round (samples are kept accumulating to avoid motor misfires
 * from single-frame false detections) */
static bool pt_follow_trend_ok(const uint32_t *samples, uint32_t count)
{
    uint32_t oppose = 0u;
    uint32_t i;
    int trend = 0;

    if (count < 2u) {
        return true;
    }
    if (samples[count - 1u] > samples[0]) {
        trend = 1;
    } else if (samples[count - 1u] < samples[0]) {
        trend = -1;
    } else {
        /* no net displacement: let the median and dead zone handle it */
        return true;
    }
    for (i = 1u; i < count; i++) {
        int step = 0;

        if (samples[i] > samples[i - 1u]) {
            step = 1;
        } else if (samples[i] < samples[i - 1u]) {
            step = -1;
        }
        if (step != 0 && step != trend) {
            oppose++;
        }
    }
    return oppose <= PT_FOLLOW_OPPOSE_MAX;
}

/* Insertion sort median (window holds at most 5 samples, negligible cost) */
static uint32_t pt_follow_median(uint32_t *buf, uint32_t count)
{
    uint32_t i;
    int j;

    for (i = 1u; i < count; i++) {
        uint32_t key = buf[i];

        j = (int)i - 1;
        while (j >= 0 && buf[j] > key) {
            buf[j + 1] = buf[j];
            j--;
        }
        buf[j + 1] = key;
    }
    return buf[count / 2u];
}

static uint32_t pt_follow_clamp_u32(uint32_t value, uint32_t low, uint32_t high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

void pt_person_follow_stop(void)
{
    if (s_follow.has_pulse && !s_manual_override) {
        (void)pt_motor_stop();
    }
    pt_follow_reset();
}

void pt_person_follow_set_manual_override(bool enabled)
{
    if (s_manual_override == enabled) {
        return;
    }

    if (enabled) {
        s_manual_override = true;
        if (s_follow.has_pulse) {
            (void)pt_motor_stop();
        }
        pt_follow_reset();
    } else {
        pt_follow_reset();
        s_manual_override = false;
    }
}

bool pt_person_follow_in_settle(void)
{
    return (int32_t)(rtos_get_time() - s_follow.settle_until_ms) < 0;
}

void pt_person_follow_suspend(void)
{
    pt_follow_hist_reset();
}

/* Common core: Q7 coordinate input (0..512, center 256),
 * x increases rightward, y increases downward */
static void pt_follow_core(uint32_t cx_q7, uint32_t cy_q7)
{
    uint32_t now_ms = rtos_get_time();
    pt_follow_hist_t *hist = &s_follow.hist;
    uint32_t tmp_x[PT_FOLLOW_HIST];
    uint32_t tmp_y[PT_FOLLOW_HIST];
    uint32_t med_x;
    uint32_t med_y;
    uint32_t count;
    uint32_t i;
    int32_t off_x;
    int32_t off_y;
    uint32_t abs_x;
    uint32_t abs_y;
    uint32_t magnitude;
    uint32_t pulse_ms;
    uint32_t settle_ms;
    uint32_t steps;
    pt_motor_dir_t dir;

    /* Pulse settle tail: the image is being changed by our own motion,
     * do not sample or decide */
    if ((int32_t)(now_ms - s_follow.settle_until_ms) < 0) {
        return;
    }

    pt_follow_hist_push(cx_q7, cy_q7);
    count = hist->count;
    if (count < PT_FOLLOW_MIN_SAMPLES) {
        return;
    }

    /* Trend consistency (x/y judged independently) */
    if (!pt_follow_trend_ok(hist->x, count) ||
        !pt_follow_trend_ok(hist->y, count)) {
        return;
    }

    /* Median centroid + lead (lead = window first-to-last displacement / 2,
     * compensating target motion during the pulse) */
    for (i = 0u; i < count; i++) {
        tmp_x[i] = hist->x[i];
        tmp_y[i] = hist->y[i];
    }
    med_x = pt_follow_median(tmp_x, count);
    med_y = pt_follow_median(tmp_y, count);
    off_x = (int32_t)med_x +
            ((int32_t)hist->x[count - 1u] - (int32_t)hist->x[0]) / 2 -
            (int32_t)PT_FOLLOW_CENTER_Q;
    off_y = (int32_t)med_y +
            ((int32_t)hist->y[count - 1u] - (int32_t)hist->y[0]) / 2 -
            (int32_t)PT_FOLLOW_CENTER_Q;

    abs_x = (off_x < 0) ? (uint32_t)(-off_x) : (uint32_t)off_x;
    abs_y = (off_y < 0) ? (uint32_t)(-off_y) : (uint32_t)off_y;

    /* Dead zone: stop once the target is centered (window kept tracking) */
    if (abs_x <= PT_FOLLOW_DEAD_ZONE_Q && abs_y <= PT_FOLLOW_DEAD_ZONE_Q) {
        if (s_follow.has_pulse) {
            (void)pt_motor_stop();
            s_follow.has_pulse = false;
            s_follow.settle_until_ms = 0u;
            /* the image may still drift slightly after coasting to a stop,
             * rebuilding the window is more stable */
            pt_follow_hist_reset();
        }
        return;
    }

    /* Single-axis priority: drive only the axis with the larger offset,
     * avoiding diagonal dual-axis rotation that drifts the image */
    if (abs_x >= abs_y) {
        dir = (off_x > 0) ? PT_MOTOR_DIR_RIGHT : PT_MOTOR_DIR_LEFT;
        magnitude = abs_x;
    } else {
        dir = (off_y > 0) ? PT_MOTOR_DIR_DOWN : PT_MOTOR_DIR_UP;
        magnitude = abs_y;
    }

    /* Linearly map the offset magnitude to pulse duration:
     * [dead zone, half range] -> [PULSE_MIN, PULSE_MAX] ms */
    pulse_ms = PT_FOLLOW_PULSE_MIN_MS +
               (magnitude - PT_FOLLOW_DEAD_ZONE_Q) *
                   (PT_FOLLOW_PULSE_MAX_MS - PT_FOLLOW_PULSE_MIN_MS) /
                   (PT_FOLLOW_COORD_SCALE / 2u - PT_FOLLOW_DEAD_ZONE_Q);
    pulse_ms = pt_follow_clamp_u32(pulse_ms,
                                   PT_FOLLOW_PULSE_MIN_MS,
                                   PT_FOLLOW_PULSE_MAX_MS);

    /* Cooldown: minimum interval between two pulses (window is kept;
     * once the cooldown expires the latest window decides) */
    if (s_follow.has_pulse &&
        (now_ms - s_follow.last_pulse_ms) < PT_FOLLOW_COOLDOWN_MS) {
        return;
    }

    steps = pulse_ms / PT_FOLLOW_STEP_MS;
    if (steps == 0u) {
        steps = 1u;
    }
    if (pt_motor_move_steps(dir, steps) != BK_OK) {
        return;
    }

    s_follow.last_pulse_ms = now_ms;
    s_follow.has_pulse = true;
    settle_ms = pt_follow_clamp_u32(2u * pulse_ms,
                                    PT_FOLLOW_SETTLE_MIN_MS,
                                    PT_FOLLOW_SETTLE_MAX_MS);
    s_follow.settle_until_ms = now_ms + settle_ms;
    /* The pulse is about to change the image: invalidate the window
     * and re-accumulate samples after it settles */
    pt_follow_hist_reset();
}

void pt_person_follow_update(const pt_person_detect_result_t *result)
{
    const pt_person_detect_box_t *box;
    float cx;
    float cy;
    uint32_t cx_q7;
    uint32_t cy_q7;

    if (s_manual_override) {
        pt_follow_hist_reset();
        return;
    }

    if (result == NULL ||
        result->detected == 0u ||
        result->count == 0u ||
        result->boxes[0].score < PT_FOLLOW_SCORE_MIN) {
        pt_person_follow_stop();
        return;
    }

    box = &result->boxes[0];
    cx = box->x + box->w * 0.5f;
    cy = box->y + box->h * 0.5f;
    cx_q7 = (uint32_t)(cx * (float)PT_FOLLOW_COORD_SCALE /
                       (float)PT_PERSON_INPUT_WIDTH);
    cy_q7 = (uint32_t)(cy * (float)PT_FOLLOW_COORD_SCALE /
                       (float)PT_PERSON_INPUT_HEIGHT);
    cx_q7 = pt_follow_clamp_u32(cx_q7, 0u, PT_FOLLOW_COORD_SCALE - 1u);
    cy_q7 = pt_follow_clamp_u32(cy_q7, 0u, PT_FOLLOW_COORD_SCALE - 1u);

    pt_follow_core(cx_q7, cy_q7);
}

void pt_person_follow_update_motion(uint32_t centroid_x_q7,
                                    uint32_t centroid_y_q7,
                                    bool valid)
{
    if (s_manual_override) {
        pt_follow_hist_reset();
        return;
    }
    if (!valid) {
        pt_person_follow_stop();
        return;
    }
    pt_follow_core(centroid_x_q7, centroid_y_q7);
}
