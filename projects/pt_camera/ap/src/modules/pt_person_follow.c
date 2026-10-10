#include "pt_person_follow.h"

#include <stddef.h>
#include <stdint.h>

#include <os/os.h>

#include "pt_motor.h"

#define PT_PERSON_FOLLOW_CENTER_X        (PT_PERSON_INPUT_WIDTH / 2.0f)
#define PT_PERSON_FOLLOW_CENTER_Y        (PT_PERSON_INPUT_HEIGHT / 2.0f)
#define PT_PERSON_FOLLOW_STOP_X          (24.0f)
#define PT_PERSON_FOLLOW_STOP_Y          (14.0f)
#define PT_PERSON_FOLLOW_START_X         (32.0f)
#define PT_PERSON_FOLLOW_START_Y         (20.0f)
#define PT_PERSON_FOLLOW_JUMP_X          (60.0f)
#define PT_PERSON_FOLLOW_JUMP_Y          (45.0f)
#define PT_PERSON_FOLLOW_SCORE_MIN       (0.60f)
#define PT_PERSON_FOLLOW_EMA_OLD         (0.75f)
#define PT_PERSON_FOLLOW_EMA_NEW         (0.25f)
#define PT_PERSON_FOLLOW_CMD_INTERVAL_MS (200u)
#define PT_PERSON_FOLLOW_DIR_NONE        (-1)

typedef struct {
    bool has_smooth;
    float smooth_cx;
    float smooth_cy;
    int current_pan_dir;
    int current_tilt_dir;
    int current_dir;
    int pending_dir;
    uint8_t pending_count;
    uint32_t last_cmd_ms;
} pt_person_follow_ctx_t;

static volatile bool s_manual_override;

static pt_person_follow_ctx_t s_follow_ctx = {
    false,
    0.0f,
    0.0f,
    0,
    0,
    PT_PERSON_FOLLOW_DIR_NONE,
    PT_PERSON_FOLLOW_DIR_NONE,
    0,
    0,
};

static float pt_person_follow_absf(float value)
{
    return value < 0.0f ? -value : value;
}

static int pt_person_follow_make_dir(int pan_dir, int tilt_dir)
{
    if (pan_dir > 0 && tilt_dir < 0) {
        return PT_MOTOR_DIR_RIGHT_UP;
    }
    if (pan_dir > 0 && tilt_dir > 0) {
        return PT_MOTOR_DIR_RIGHT_DOWN;
    }
    if (pan_dir < 0 && tilt_dir < 0) {
        return PT_MOTOR_DIR_LEFT_UP;
    }
    if (pan_dir < 0 && tilt_dir > 0) {
        return PT_MOTOR_DIR_LEFT_DOWN;
    }
    if (pan_dir > 0) {
        return PT_MOTOR_DIR_RIGHT;
    }
    if (pan_dir < 0) {
        return PT_MOTOR_DIR_LEFT;
    }
    if (tilt_dir < 0) {
        return PT_MOTOR_DIR_UP;
    }
    if (tilt_dir > 0) {
        return PT_MOTOR_DIR_DOWN;
    }
    return PT_PERSON_FOLLOW_DIR_NONE;
}

static int pt_person_follow_dir_from_error(float err_x, float err_y)
{
    int pan_dir = 0;
    int tilt_dir = 0;

    if (err_x > PT_PERSON_FOLLOW_START_X) {
        pan_dir = 1;
    } else if (err_x < -PT_PERSON_FOLLOW_START_X) {
        pan_dir = -1;
    }

    if (err_y > PT_PERSON_FOLLOW_START_Y) {
        tilt_dir = 1;
    } else if (err_y < -PT_PERSON_FOLLOW_START_Y) {
        tilt_dir = -1;
    }

    return pt_person_follow_make_dir(pan_dir, tilt_dir);
}

static void pt_person_follow_reset(void)
{
    s_follow_ctx.has_smooth = false;
    s_follow_ctx.current_pan_dir = 0;
    s_follow_ctx.current_tilt_dir = 0;
    s_follow_ctx.pending_dir = PT_PERSON_FOLLOW_DIR_NONE;
    s_follow_ctx.pending_count = 0;
    s_follow_ctx.current_dir = PT_PERSON_FOLLOW_DIR_NONE;
}

void pt_person_follow_stop(void)
{
    if (!s_manual_override &&
        s_follow_ctx.current_dir != PT_PERSON_FOLLOW_DIR_NONE) {
        (void)pt_motor_stop();
    }
    pt_person_follow_reset();
}

void pt_person_follow_set_manual_override(bool enabled)
{
    if (s_manual_override == enabled) {
        return;
    }

    if (enabled) {
        s_manual_override = true;
        if (s_follow_ctx.current_dir != PT_PERSON_FOLLOW_DIR_NONE) {
            (void)pt_motor_stop();
        }
        pt_person_follow_reset();
    } else {
        pt_person_follow_reset();
        s_manual_override = false;
    }
}

static void pt_person_follow_issue_dir(int dir)
{
    uint32_t now = rtos_get_time();

    if (dir == PT_PERSON_FOLLOW_DIR_NONE) {
        pt_person_follow_stop();
        return;
    }

    if (dir == s_follow_ctx.current_dir &&
        (now - s_follow_ctx.last_cmd_ms) <
            PT_PERSON_FOLLOW_CMD_INTERVAL_MS) {
        return;
    }

    if (pt_motor_move((pt_motor_dir_t)dir) == BK_OK) {
        s_follow_ctx.current_dir = dir;
        s_follow_ctx.last_cmd_ms = now;
    }
}

static void pt_person_follow_issue_axes(int pan_dir, int tilt_dir)
{
    int dir = pt_person_follow_make_dir(pan_dir, tilt_dir);

    if (dir == PT_PERSON_FOLLOW_DIR_NONE) {
        pt_person_follow_stop();
        return;
    }

    pt_person_follow_issue_dir(dir);
    if (s_follow_ctx.current_dir == dir) {
        s_follow_ctx.current_pan_dir = pan_dir;
        s_follow_ctx.current_tilt_dir = tilt_dir;
    }
}

void pt_person_follow_update(const pt_person_detect_result_t *result)
{
    const pt_person_detect_box_t *box;
    float raw_cx;
    float raw_cy;
    float raw_err_x;
    float raw_err_y;
    float smooth_err_x;
    float smooth_err_y;
    int pan_dir = 0;
    int tilt_dir = 0;

    if (s_manual_override) {
        pt_person_follow_reset();
        return;
    }

    if (result == NULL ||
        result->detected == 0 ||
        result->count == 0 ||
        result->boxes[0].score < PT_PERSON_FOLLOW_SCORE_MIN) {
        pt_person_follow_stop();
        return;
    }

    box = &result->boxes[0];
    raw_cx = box->x + box->w * 0.5f;
    raw_cy = box->y + box->h * 0.5f;

    if (!s_follow_ctx.has_smooth) {
        s_follow_ctx.smooth_cx = raw_cx;
        s_follow_ctx.smooth_cy = raw_cy;
        s_follow_ctx.has_smooth = true;
    }

    if (pt_person_follow_absf(raw_cx - s_follow_ctx.smooth_cx) >
            PT_PERSON_FOLLOW_JUMP_X ||
        pt_person_follow_absf(raw_cy - s_follow_ctx.smooth_cy) >
            PT_PERSON_FOLLOW_JUMP_Y) {
        int pending_dir = pt_person_follow_dir_from_error(
            raw_cx - PT_PERSON_FOLLOW_CENTER_X,
            raw_cy - PT_PERSON_FOLLOW_CENTER_Y);

        if (pending_dir == s_follow_ctx.pending_dir) {
            s_follow_ctx.pending_count++;
        } else {
            s_follow_ctx.pending_dir = pending_dir;
            s_follow_ctx.pending_count = 1;
        }

        if (s_follow_ctx.pending_count < 2) {
            return;
        }
    } else {
        s_follow_ctx.pending_dir = PT_PERSON_FOLLOW_DIR_NONE;
        s_follow_ctx.pending_count = 0;
    }

    s_follow_ctx.smooth_cx =
        s_follow_ctx.smooth_cx * PT_PERSON_FOLLOW_EMA_OLD +
        raw_cx * PT_PERSON_FOLLOW_EMA_NEW;
    s_follow_ctx.smooth_cy =
        s_follow_ctx.smooth_cy * PT_PERSON_FOLLOW_EMA_OLD +
        raw_cy * PT_PERSON_FOLLOW_EMA_NEW;

    raw_err_x = raw_cx - PT_PERSON_FOLLOW_CENTER_X;
    raw_err_y = raw_cy - PT_PERSON_FOLLOW_CENTER_Y;
    if (pt_person_follow_absf(raw_err_x) <= PT_PERSON_FOLLOW_STOP_X &&
        pt_person_follow_absf(raw_err_y) <= PT_PERSON_FOLLOW_STOP_Y) {
        pt_person_follow_stop();
        return;
    }

    smooth_err_x = s_follow_ctx.smooth_cx - PT_PERSON_FOLLOW_CENTER_X;
    smooth_err_y = s_follow_ctx.smooth_cy - PT_PERSON_FOLLOW_CENTER_Y;

    if (pt_person_follow_absf(raw_err_x) <= PT_PERSON_FOLLOW_STOP_X) {
        pan_dir = 0;
    } else if (smooth_err_x > PT_PERSON_FOLLOW_START_X) {
        pan_dir = 1;
    } else if (smooth_err_x < -PT_PERSON_FOLLOW_START_X) {
        pan_dir = -1;
    } else {
        pan_dir = s_follow_ctx.current_pan_dir;
    }

    if (pt_person_follow_absf(raw_err_y) <= PT_PERSON_FOLLOW_STOP_Y) {
        tilt_dir = 0;
    } else if (smooth_err_y > PT_PERSON_FOLLOW_START_Y) {
        tilt_dir = 1;
    } else if (smooth_err_y < -PT_PERSON_FOLLOW_START_Y) {
        tilt_dir = -1;
    } else {
        tilt_dir = s_follow_ctx.current_tilt_dir;
    }

    pt_person_follow_issue_axes(pan_dir, tilt_dir);
}
