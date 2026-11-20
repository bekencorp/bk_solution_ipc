// Copyright 2020-2021 Beken
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <stdint.h>
#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Blend weight of the current frame; the MVE kernel is 8-bit so 255 is the cap. */
#define PT_FRAME_DNR_ALPHA_MAX 255U

typedef enum {
	PT_FRAME_DNR_MODE_AUTO = 0,   /**< Blend every frame; alpha from the decision tree. */
	PT_FRAME_DNR_MODE_MANUAL_OFF, /**< Bypass: the ring is published unblended. */
	PT_FRAME_DNR_MODE_MANUAL_ON,  /**< Blend every frame with the manual alpha. */
} pt_frame_dnr_mode_t;

typedef struct {
	uint32_t published;    /**< Frames handed to the encoder. */
	uint32_t drop_busy;    /**< Encoder fell more than ring_seg_cnt blocks behind. */
	uint32_t drop_isp_err; /**< ISP reported a bad frame. */
	uint32_t line_short;   /**< Frames with 1~2 missing 16-line interrupts, still published. */
	uint32_t drop_iframe;  /**< Reserved, always 0: the I-frame guard is gone. */
} pt_frame_dnr_stats_t;

/**
 * @brief Sink for the ring-based 3DNR pipeline.
 *
 * The module never assembles whole frames: it blends the ISP MP ring in place
 * and publishes 16-line blocks to a software-flexa encoder. All callbacks may
 * be invoked from the ISP MI interrupt except @ref abort, which runs on the
 * worker thread.
 */
typedef struct {
	/**
	 * @brief One frame is starting; kick it. ISR context, return 0 on success.
	 *
	 * Called once per frame at the first usable block, or from
	 * pt_frame_dnr_line_on_encode_done() in the frame gap.
	 */
	int (*frame_start)(uint32_t sequence, void *user_data);

	/** @brief Block @p line (1-based) is coherent in the ring. ISR context. */
	void (*lines_ready)(uint32_t line, void *user_data);

	/** @brief Blocks the encoder has consumed (0-based); for the lag guard. */
	uint32_t (*lines_read)(void *user_data);

	/** @brief Intra 8x8 CU count of the last encoded frame; motion proxy. */
	uint32_t (*intra_cu8)(void *user_data);

	/** @brief The current frame is corrupt: stop and resync. Worker context. */
	void (*abort)(void *user_data);

	void *user_data;
} pt_frame_dnr_ops_t;

/**
 * @brief Start blending the ISP MP flexa ring in place.
 *
 * The MP channel must already be open in flexa (line) mode. Every 16-line
 * interrupt blends one ring segment against the retained history frame and
 * immediately publishes it to the sw-flexa encoder; nothing is assembled into
 * a whole PSRAM frame.
 *
 * @param isp_handle ISP handle from app_isp_handle_get() (isp_control_t *).
 * @param camera     ISP camera controller handle, used to arm the ISRs and to
 *                   take the MP channel away from the stock camera reader.
 * @param ops        Consumer callbacks, copied by value; may not be NULL and
 *                   frame_start/lines_ready must be set.
 */
bk_err_t pt_frame_dnr_line_start(void *isp_handle, void *camera,
				 const pt_frame_dnr_ops_t *ops);

/** @brief Disarm the ISRs, stop the threads and release all buffers. */
bk_err_t pt_frame_dnr_line_stop(void);

/**
 * @brief Notify that the encoder has finished the current frame.
 *
 * Called by the consumer after the output buffer is released. If the ISP is
 * already between frames, the next encode is kicked immediately instead of
 * waiting for the next frame's first segment.
 */
void pt_frame_dnr_line_on_encode_done(void);

/**
 * @brief Set the temporal blend weight of the current frame, alpha in [1,255].
 *
 * Switches to MANUAL_ON: in AUTO the decision tree overwrites the alpha every
 * frame, so a manual value only sticks in manual mode.
 */
void pt_frame_dnr_alpha_set(uint32_t alpha);

/** @brief Return the temporal blend weight. */
uint32_t pt_frame_dnr_alpha_get(void);

/**
 * @brief Set one AUTO decision-tree leaf alpha ('a'..'o'), clamped to [1,255].
 *
 * In AUTO the blend runs on every frame and the tree picks its weight from
 * ISO (noise) and the previous encoded frame's intra 8x8 CU count (motion):
 * higher ISO selects stronger denoising, higher motion selects weaker.
 *
 * @return BK_OK on success, BK_ERR_PARAM if name is out of range.
 */
bk_err_t pt_frame_dnr_alpha_param_set(char name, uint32_t value);

/**
 * @brief Get one AUTO decision-tree leaf alpha ('a'..'o').
 * @return BK_OK on success, BK_ERR_PARAM if name is out of range.
 */
bk_err_t pt_frame_dnr_alpha_param_get(char name, uint32_t *value);

/** @brief Log all AUTO decision-tree leaf alphas (for the CLI dump). */
void pt_frame_dnr_alpha_param_dump(void);

/** @brief Enable or disable the per-frame AUTO decision log (tuning aid). */
void pt_frame_dnr_trace_set(uint8_t on);

/** @brief Whether the per-frame AUTO decision log is enabled. */
uint8_t pt_frame_dnr_trace_get(void);

/**
 * @brief Read the most recent AUTO evaluation: the ISO and intra-CU inputs,
 *        the selected leaf ('-' when the tree did not apply) and the alpha
 *        that was in effect afterwards.
 */
void pt_frame_dnr_last_eval_get(uint32_t *iso, uint32_t *intra, char *leaf, uint32_t *alpha);

/** @brief Select automatic policy, forced-off, or forced-on NDR operation. */
void pt_frame_dnr_mode_set(pt_frame_dnr_mode_t mode);

/** @brief Return the currently selected NDR operation mode. */
pt_frame_dnr_mode_t pt_frame_dnr_mode_get(void);

/** @brief Whether the blend is currently running (0 = the ring is passed through). */
uint8_t pt_frame_dnr_is_active(void);

/**
 * @brief Gate state the current policy (manual mode or the per-frame AUTO
 *        eval on the worker) is asking for.
 *
 * The ISR only latches this at a frame boundary, so right after a mode change
 * this can lead @ref pt_frame_dnr_is_active by up to one frame.
 */
uint8_t pt_frame_dnr_is_requested(void);

/** @brief Read the cumulative pipeline counters. */
void pt_frame_dnr_stats_get(pt_frame_dnr_stats_t *stats);

#ifdef __cplusplus
}
#endif
