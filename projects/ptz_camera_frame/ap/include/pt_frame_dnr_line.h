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
#include <components/bk_encode/bk_h264_encode_ctlr.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Blend weight of the current frame; the MVE kernel is 8-bit so 255 is the cap. */
#define PT_FRAME_DNR_ALPHA_MAX 255U

typedef enum {
	PT_FRAME_DNR_MODE_AUTO = 0,   /**< Blend every frame; alpha from the decision tree. */
	PT_FRAME_DNR_MODE_MANUAL_OFF, /**< Bypass: segments are copied through unblended. */
	PT_FRAME_DNR_MODE_MANUAL_ON,  /**< Blend every frame with the manual alpha. */
} pt_frame_dnr_mode_t;

typedef struct {
	uint32_t published;    /**< Frames handed to the consumer. */
	uint32_t drop_busy;    /**< Consumer had not returned the previous frame:
				*   the encoder or the network is the bottleneck. */
	uint32_t drop_isp_err; /**< ISP reported a bad frame: a segment ISR very
				*   likely missed the ring wrap deadline. */
	uint32_t drop_iframe;  /**< Deliberately dropped by the I-frame guard. */
} pt_frame_dnr_stats_t;

/**
 * @brief One complete NV12 frame has been assembled.
 *
 * Raised from the assembler worker thread, not from the ISP ISR. The buffer
 * stays owned by the consumer until pt_frame_dnr_line_release() is called, so a
 * consumer that forgets to release stalls the pipeline instead of having a
 * buffer overwritten underneath it.
 */
typedef void (*pt_frame_dnr_line_ready_cb_t)(uint8_t *frame, uint32_t length,
					     uint32_t sequence, void *user_data);

/**
 * @brief Start assembling full frames out of the ISP MP flexa ring buffer.
 *
 * The MP channel must already be open in flexa (line) mode. Every 16-line
 * interrupt blends one ring segment against the retained history frame and
 * writes it into the frame being filled; the frame-end interrupt publishes it
 * to the worker thread.
 *
 * @param isp_handle ISP handle from app_isp_handle_get() (isp_control_t *).
 * @param camera     ISP camera controller handle, used to arm the ISRs and to
 *                   take the MP channel away from the stock camera reader.
 * @param h264       Frame-mode encoder handle; used for the motion (intra CU)
 *                   gate and for the I-frame deadline guard. Normally NULL here
 *                   because the encoder is built on top of this module's
 *                   buffers; attach it afterwards with
 *                   pt_frame_dnr_line_encoder_set().
 * @param cb         Frame-ready notification, may not be NULL.
 * @param user_data  Opaque pointer handed back to cb.
 */
bk_err_t pt_frame_dnr_line_start(void *isp_handle, void *camera,
				 bk_h264_encode_ctlr_handle_t h264,
				 pt_frame_dnr_line_ready_cb_t cb, void *user_data);

/**
 * @brief Attach or detach the encoder used by the motion gate and I-frame guard.
 *
 * Separate from _start() because the encoder is created against this module's
 * frame buffers and therefore cannot exist yet at start time.
 */
void pt_frame_dnr_line_encoder_set(bk_h264_encode_ctlr_handle_t h264);

/** @brief Disarm the ISRs, stop the threads and release all buffers. */
bk_err_t pt_frame_dnr_line_stop(void);

/** @brief Hand the published frame back to the assembler. */
void pt_frame_dnr_line_release(void);

/** @brief Frame buffer by index, valid while the assembler is started. */
uint8_t *pt_frame_dnr_line_buffer(uint8_t index);

/** @brief Assembled frame size in bytes (NV12, width * height * 3 / 2). */
uint32_t pt_frame_dnr_line_size(void);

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

/**
 * @brief Enable or disable dropping the frame being assembled while an I-frame
 *        is encoding.
 *
 * The guard costs one frame per GOP, but turning it off does not recover that
 * frame: the I-frame encode starves the blend badly enough that the ISP reports
 * the frame short regardless. Switchable so the comparison can be repeated on
 * other sensors or GOP settings.
 *
 * No-op unless CONFIG_PT_DNR_LINE_DROP_ON_IFRAME is set.
 */
void pt_frame_dnr_iframe_guard_set(uint8_t on);

/** @brief Whether the I-frame guard is armed. Always 0 if compiled out. */
uint8_t pt_frame_dnr_iframe_guard_get(void);

/** @brief Select automatic policy, forced-off, or forced-on NDR operation. */
void pt_frame_dnr_mode_set(pt_frame_dnr_mode_t mode);

/** @brief Return the currently selected NDR operation mode. */
pt_frame_dnr_mode_t pt_frame_dnr_mode_get(void);

/** @brief Whether the blend is currently running (0 = segments are copied through). */
uint8_t pt_frame_dnr_is_active(void);

/**
 * @brief Gate state the current policy (manual mode or the per-frame AUTO
 *        eval on the assembler worker) is asking for.
 *
 * The ISR only latches this at a frame boundary, so right after a mode change
 * this can lead @ref pt_frame_dnr_is_active by up to one frame.
 */
uint8_t pt_frame_dnr_is_requested(void);

/** @brief Read the cumulative assembler counters. */
void pt_frame_dnr_stats_get(pt_frame_dnr_stats_t *stats);

#ifdef __cplusplus
}
#endif
