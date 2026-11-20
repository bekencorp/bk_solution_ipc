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

/*
 * Line-interrupt temporal 3DNR on the ISP MP flexa ring (sw-flexa variant).
 *
 * The ISP MP channel runs in flexa (line) mode and writes into a small ring of
 * buf_cnt 16-line segments. Every 16-line interrupt blends the segment that
 * just completed against the retained history frame *in place*:
 *
 *     ring = alpha/256 * ring + (256 - alpha)/256 * history
 *
 * and publishes it to a software-flexa encoder, which reads the ring directly.
 * No whole frame is ever assembled in PSRAM: the only PSRAM traffic is the
 * history plane, read ahead by one channel (RDMA) and written back by another
 * (WDMA).
 *
 *   RDMA: history segment S+1 -> HSRAM slot B (prefetch, overlaps the blend)
 *   MVE : ring segment S = blend(ring S, slot A)   (in place)
 *   enc : SET_FLEXA_LINES_READY(S)                 (encoder reads ring)
 *   WDMA: ring segment S -> history segment S      (write back)
 *
 * The two HSRAM slots alternate, and history access is serialised: the prefetch
 * is waited for before the write-back is issued, so the single history frame is
 * never read and written at the same time.
 *
 * Deadline: the ring holds buf_cnt segments and the MI restarts at segment 0
 * every frame, so a segment ISR must retire within (buf_cnt - 1) segment
 * periods. At 1920x1080@25fps one segment period is about 750us.
 */

#include <os/os.h>
#include <os/mem.h>
#include <components/log.h>
#include <components/bk_frame_buffer.h>
#include <components/bk_isp_camera.h>
#include <driver/int_types.h>
#include <driver/isp.h>
#include <driver/isp_base.h>
#include <driver/isp_types.h>
#include <isp_core.h>
#include <modules/veri_isp/mpi_isp_ae.h>
#include <modules/private/veri_isp/mpi_isp.h>
#include "cache.h"
#include "pt_dma_copy.h"
#include "pt_frame_dnr_line.h"
#include "vsi_awb_sp_stat.h"

#define TAG "pt_dnr_line"

#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

/* Matches FLEXA_LINES in the ISP driver; the ring geometry is derived from it. */
#define PT_DNR_SEG_LUMA_LINES   16
#define PT_DNR_SEG_CHROMA_LINES (PT_DNR_SEG_LUMA_LINES / 2)

#define PT_DNR_SLOT_CNT         2
#define PT_DNR_WORKER_STACK     3072
#define PT_DNR_WORKER_POLL_MS   100

/* Frame-end tolerance for lost 16-line interrupts: the ISP reports the frame as
 * not-ok when its line counter misses total_line, but the pixels are intact and
 * the tail is covered by the frame-end publish. Only larger gaps are fatal. */
#define PT_DNR_LINE_SHORT_TOL   2U

#define PT_DNR_BLEND_UNITY      256U

/*
 * Near-passthrough weight. The blend asm does `vdup.8 q0, alpha`, which keeps
 * only the low 8 bits, so alpha=256 would wrap to 0 and output black. 255 is
 * the strongest usable "ignore history" weight (255/256 of the ring).
 */
#define PT_DNR_BLEND_ALPHA_PASSTHROUGH 255U

/* Why the frame being processed was abandoned. */
enum {
	PT_DNR_DROP_NONE = 0,
	PT_DNR_DROP_ISP_ERR,
	PT_DNR_DROP_BUSY,
	PT_DNR_DROP_RANGE,
};

/* Not exported by any SDK header, same as in the reference project. */
void arch_interrupt_set_priority(uint32_t int_number, uint32_t int_priority);

/* ISP_MI interrupt priority while the 3DNR pipeline runs (smaller is more
 * urgent) and the platform default it is restored to on stop. */
#define PT_DNR_ISP_MI_IRQ_PRIO_BOOST   5
#define PT_DNR_ISP_MI_IRQ_PRIO_DEFAULT 6

typedef struct {
	uint8_t  started;
	uint16_t width;
	uint16_t height;
	uint32_t frame_size;
	uint32_t ring_y_addr;
	uint32_t ring_uv_addr;
	uint8_t  ring_seg_cnt;
	uint8_t  blocks_per_frame;

	/* HSRAM staging: history of the segment being blended / being prefetched. */
	uint8_t *slot_buf[PT_DNR_SLOT_CNT];
	uint8_t *slot[PT_DNR_SLOT_CNT];
	volatile uint8_t slot_index;

	/* Single PSRAM history frame, updated in place segment by segment. */
	uint8_t *history;
	/* Set when the ISP dropped a frame: its lines are known-corrupt and were
	 * blended in place, so the next frame runs near-passthrough to flush the
	 * polluted reference out of history. */
	volatile uint8_t hist_flush;

	volatile uint8_t worker_run;
	volatile uint8_t frame_corrupt;
	volatile uint8_t corrupt_reason;
	volatile uint8_t enc_active;
	/* Set by the frame-end ISR, consumed by the worker running the abort. */
	volatile uint8_t pending_abort;
	/* Set between the frame-end ISR and the next frame's first line: the only
	 * window where the next encode may be kicked early. */
	volatile uint8_t frame_closed;

	uint32_t published;
	uint32_t drop_busy;
	uint32_t drop_isp_err;
	uint32_t line_short;
	uint32_t drop_iframe;

	/*
	 * want_on is written by the per-frame policy eval on the worker thread;
	 * blend_on/blend_alpha are latched from it in the frame-end ISR so a frame
	 * is either fully blended or fully passed through - never half and half.
	 */
	volatile uint8_t want_on;
	volatile uint8_t blend_on;
	volatile uint32_t blend_alpha;

	isp_control_t *isp_control;
	bk_isp_camera_ctlr_handle_t cam_handle;
	uint8_t channel_acquired;

	/* Copied by value: the caller's struct usually lives on its stack. */
	pt_frame_dnr_ops_t ops;

	beken_semaphore_t frame_sem;
	beken_semaphore_t worker_sem;
	beken_thread_t worker;
} pt_frame_dnr_ctx_t;

static pt_frame_dnr_ctx_t s_dnr_ctx;

/*
 * Fixed-point IIR weight of the current frame, [1,255]. MANUAL mode sets it
 * directly; AUTO overwrites it every frame from the decision tree below.
 */
static uint32_t s_dnr_alpha = 100;
static pt_frame_dnr_mode_t s_dnr_mode = PT_FRAME_DNR_MODE_AUTO;

/*
 * AUTO-mode alpha decision tree, synced from isp_h264_tuning_3dnr
 * (BK7259SW-3884). Two inputs: ISO (noise proxy, from the AE exposure info)
 * and intra_cu8_num (motion proxy, the previous encoded frame's intra 8x8 CU
 * count). Higher ISO picks stronger denoising (lower alpha), higher motion
 * picks weaker so the history never smears a moving object. The leaf alphas
 * are runtime-tunable via the CLI; the ISO / intra thresholds are compile-time
 * constants.
 *
 *   a-d: ISO >= HIGH (2400), by descending motion
 *   e-h: ISO >= MID  (1600)
 *   i-l: ISO >= LOW  (300)
 *   m-o: ISO <  LOW
 */
#define PT_DNR_ALPHA_PARAM_CNT 15U

#define PT_DNR_ISO_HIGH 2400U
#define PT_DNR_ISO_MID  1600U
#define PT_DNR_ISO_LOW   300U

static uint32_t s_dnr_alpha_param[PT_DNR_ALPHA_PARAM_CNT] = {
	140U, 110U, 80U, 50U,    /* a b c d */
	190U, 190U, 110U, 80U,   /* e f g h */
	230U, 200U, 160U, 110U,  /* i j k l */
	230U, 200U, 140U,        /* m n o   */
};

/* Most recent AUTO evaluation, published for status / trace. */
static volatile uint32_t s_eval_iso;
static volatile uint32_t s_eval_intra;
static volatile uint32_t s_eval_alpha;
static volatile char s_eval_leaf = '-';
static volatile uint8_t s_trace_on;

void pt_frame_dnr_alpha_set(uint32_t alpha)
{
	alpha = (alpha == 0U) ? 1U : (alpha > PT_FRAME_DNR_ALPHA_MAX ? PT_FRAME_DNR_ALPHA_MAX : alpha);
	__atomic_store_n(&s_dnr_alpha, alpha, __ATOMIC_RELEASE);
	/* AUTO overwrites the alpha every frame from the decision tree, so a
	 * manual value only sticks in manual-on mode. */
	pt_frame_dnr_mode_set(PT_FRAME_DNR_MODE_MANUAL_ON);
}

uint32_t pt_frame_dnr_alpha_get(void)
{
	return __atomic_load_n(&s_dnr_alpha, __ATOMIC_ACQUIRE);
}

static int pt_dnr_alpha_param_index(char name)
{
	if (name >= 'A' && name <= 'O') {
		name = (char)(name - 'A' + 'a');
	}
	if (name < 'a' || name > 'o') {
		return -1;
	}
	return (int)(name - 'a');
}

bk_err_t pt_frame_dnr_alpha_param_get(char name, uint32_t *value)
{
	int idx = pt_dnr_alpha_param_index(name);

	if (idx < 0 || value == NULL) {
		return BK_ERR_PARAM;
	}
	*value = s_dnr_alpha_param[idx];
	return BK_OK;
}

bk_err_t pt_frame_dnr_alpha_param_set(char name, uint32_t value)
{
	int idx = pt_dnr_alpha_param_index(name);

	if (idx < 0) {
		return BK_ERR_PARAM;
	}
	value = (value == 0U) ? 1U : (value > PT_FRAME_DNR_ALPHA_MAX ? PT_FRAME_DNR_ALPHA_MAX : value);
	s_dnr_alpha_param[idx] = value;
	return BK_OK;
}

void pt_frame_dnr_alpha_param_dump(void)
{
	const uint32_t *p = s_dnr_alpha_param;

	LOGI("dnr alpha tbl: a=%u b=%u c=%u d=%u e=%u f=%u g=%u h=%u\r\n",
	     p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7]);
	LOGI("               i=%u j=%u k=%u l=%u m=%u n=%u o=%u\r\n",
	     p[8], p[9], p[10], p[11], p[12], p[13], p[14]);
}

void pt_frame_dnr_trace_set(uint8_t on)
{
	s_trace_on = on ? 1U : 0U;
}

uint8_t pt_frame_dnr_trace_get(void)
{
	return s_trace_on;
}

void pt_frame_dnr_last_eval_get(uint32_t *iso, uint32_t *intra, char *leaf, uint32_t *alpha)
{
	if (iso != NULL) {
		*iso = s_eval_iso;
	}
	if (intra != NULL) {
		*intra = s_eval_intra;
	}
	if (leaf != NULL) {
		*leaf = s_eval_leaf;
	}
	if (alpha != NULL) {
		*alpha = s_eval_alpha;
	}
}

/*
 * Returns the decision-tree leaf index for (iso, intra): leaf 'a' + index.
 * Threshold values are synced from the reference project.
 */
static int pt_dnr_alpha_decide_index(uint32_t iso, uint32_t intra)
{
	if (iso >= PT_DNR_ISO_HIGH) {
		if (intra >= 800U) {
			return 0; /* a */
		}
		if (intra >= 600U) {
			return 1; /* b */
		}
		if (intra >= 400U) {
			return 2; /* c */
		}
		return 3;     /* d */
	}
	if (iso >= PT_DNR_ISO_MID) {
		if (intra >= 600U) {
			return 4; /* e */
		}
		if (intra >= 400U) {
			return 5; /* f */
		}
		if (intra >= 250U) {
			return 6; /* g */
		}
		return 7;     /* h */
	}
	if (iso >= PT_DNR_ISO_LOW) {
		if (intra >= 400U) {
			return 8; /* i */
		}
		if (intra >= 250U) {
			return 9; /* j */
		}
		if (intra >= 150U) {
			return 10; /* k */
		}
		return 11;    /* l */
	}
	if (intra >= 200U) {
		return 12; /* m */
	}
	if (intra >= 100U) {
		return 13; /* n */
	}
	return 14;    /* o */
}

void pt_frame_dnr_mode_set(pt_frame_dnr_mode_t mode)
{
	if (mode > PT_FRAME_DNR_MODE_MANUAL_ON) {
		return;
	}
	__atomic_store_n(&s_dnr_mode, mode, __ATOMIC_RELEASE);

	/*
	 * Apply a manual mode here instead of waiting for the next published
	 * frame's auto eval, so that a status read issued right after the CLI
	 * command does not report the previous gate state. Racing the worker is
	 * harmless: for a manual mode it writes the same value.
	 */
	if (mode == PT_FRAME_DNR_MODE_MANUAL_ON) {
		s_dnr_ctx.want_on = 1;
	} else if (mode == PT_FRAME_DNR_MODE_MANUAL_OFF) {
		s_dnr_ctx.want_on = 0;
	}
}

pt_frame_dnr_mode_t pt_frame_dnr_mode_get(void)
{
	return __atomic_load_n(&s_dnr_mode, __ATOMIC_ACQUIRE);
}

uint8_t pt_frame_dnr_is_active(void)
{
	return s_dnr_ctx.blend_on;
}

uint8_t pt_frame_dnr_is_requested(void)
{
	return s_dnr_ctx.want_on;
}

void pt_frame_dnr_stats_get(pt_frame_dnr_stats_t *stats)
{
	if (stats == NULL) {
		return;
	}
	stats->published = s_dnr_ctx.published;
	stats->drop_busy = s_dnr_ctx.drop_busy;
	stats->drop_isp_err = s_dnr_ctx.drop_isp_err;
	stats->line_short = s_dnr_ctx.line_short;
	stats->drop_iframe = s_dnr_ctx.drop_iframe;
}

/*
 * out = rmulh(src, alpha) + rmulh(his, 256 - alpha), saturating, 64 bytes per
 * iteration. alpha is splatted with vdup.8 so it must stay <= 255; 256 would
 * truncate to 0 and blank the frame, which is why the bypass path below skips
 * the blend instead of using alpha == 256.
 */
__attribute__((section(".itcm")))
static void pt_dnr_blend(uint8_t *dst, const uint8_t *src, const uint8_t *his,
			 uint32_t size, uint32_t alpha)
{
	uint32_t blocks = size >> 6;
	uint32_t inv_alpha = PT_DNR_BLEND_UNITY - alpha;
	uint32_t tail = size & 63U;

	__asm volatile(
		"vdup.8      q0, %[alpha]             \n"
		"vdup.8      q1, %[inv_alpha]         \n"
		"cbz         %[blocks], 2f            \n"
		"1:                                   \n"
		"vldrb.8     q2, [%[src]], #16        \n"
		"vldrb.8     q3, [%[his]], #16        \n"
		"vrmulh.u8   q2, q2, q0               \n"
		"vrmulh.u8   q3, q3, q1               \n"
		"vqadd.u8    q2, q2, q3               \n"
		"vstrb.8     q2, [%[dst]], #16        \n"
		"vldrb.8     q2, [%[src]], #16        \n"
		"vldrb.8     q3, [%[his]], #16        \n"
		"vrmulh.u8   q2, q2, q0               \n"
		"vrmulh.u8   q3, q3, q1               \n"
		"vqadd.u8    q2, q2, q3               \n"
		"vstrb.8     q2, [%[dst]], #16        \n"
		"vldrb.8     q2, [%[src]], #16        \n"
		"vldrb.8     q3, [%[his]], #16        \n"
		"vrmulh.u8   q2, q2, q0               \n"
		"vrmulh.u8   q3, q3, q1               \n"
		"vqadd.u8    q2, q2, q3               \n"
		"vstrb.8     q2, [%[dst]], #16        \n"
		"vldrb.8     q2, [%[src]], #16        \n"
		"vldrb.8     q3, [%[his]], #16        \n"
		"vrmulh.u8   q2, q2, q0               \n"
		"vrmulh.u8   q3, q3, q1               \n"
		"vqadd.u8    q2, q2, q3               \n"
		"vstrb.8     q2, [%[dst]], #16        \n"
		"subs        %[blocks], %[blocks], #1 \n"
		"bne         1b                       \n"
		"2:                                   \n"
		: [dst] "+r"(dst),
		  [src] "+r"(src),
		  [his] "+r"(his),
		  [blocks] "+r"(blocks)
		: [alpha] "r"(alpha),
		  [inv_alpha] "r"(inv_alpha)
		: "q0", "q1", "q2", "q3", "memory", "cc");

	/*
	 * The MVE loop only covers whole 64-byte blocks. With a 16-pixel-aligned
	 * width every segment is a multiple of 64 and this never runs, but leaving
	 * the tail unwritten would silently keep stale pixels if the resolution
	 * changes, so finish it in scalar code.
	 */
	while (tail--) {
		uint32_t blended = ((uint32_t)*src++ * alpha + (uint32_t)*his++ * inv_alpha) >> 8;
		*dst++ = (uint8_t)(blended > 255U ? 255U : blended);
	}
}

static uint32_t pt_dnr_query_iso(pt_frame_dnr_ctx_t *ctx)
{
	ISP_EXPOSURE_INFO_S exp_info = {0};

	if (ctx->isp_control == NULL) {
		return 0;
	}

	ISP_PORT isp_port = {
		.devId = ctx->isp_control->port.devId,
		.portId = ctx->isp_control->chn[ISP_MP_CHN_ID].channel.portId,
	};
	if (VSI_MPI_ISP_QueryExposureInfo(isp_port, &exp_info) != VSI_SUCCESS) {
		return 0;
	}
	return exp_info.iso;
}

static uint32_t pt_dnr_query_intra_cu8(pt_frame_dnr_ctx_t *ctx)
{
	if (ctx->ops.intra_cu8 == NULL) {
		return 0;
	}
	return ctx->ops.intra_cu8(ctx->ops.user_data);
}

/*
 * AWB block statistics taken from the MP frame.
 *
 * VSI_ISP_AwbRun() consumes a 32x18 grid of block means, the same grid the
 * SP channel used to provide. The MP frame is 1920x1080, so one block is
 * 60x60 pixels. Sampling every 12th pixel in both directions gives 5x5 = 25
 * samples per block (a 160x90 MP sample grid) while touching only 1/144 of
 * the frame. The samples are accumulated across the 16-line segments and
 * published once, when the last segment of an intact frame has been
 * processed.
 */
#define PT_DNR_AWB_STAT_WIDTH      (1920U)
#define PT_DNR_AWB_STAT_HEIGHT     (1080U)
#define PT_DNR_AWB_STAT_BLOCK_PX_X (PT_DNR_AWB_STAT_WIDTH / VSI_AWB_SP_STAT_BLOCKS_X)
#define PT_DNR_AWB_STAT_BLOCK_PX_Y (PT_DNR_AWB_STAT_HEIGHT / VSI_AWB_SP_STAT_BLOCKS_Y)
#define PT_DNR_AWB_STAT_STEP_X     (PT_DNR_AWB_STAT_BLOCK_PX_X / VSI_AWB_SP_STAT_BLOCK_W)
#define PT_DNR_AWB_STAT_STEP_Y     (PT_DNR_AWB_STAT_BLOCK_PX_Y / VSI_AWB_SP_STAT_BLOCK_H)
#define PT_DNR_AWB_STAT_SAMPLES    (VSI_AWB_SP_STAT_BLOCK_W * VSI_AWB_SP_STAT_BLOCK_H)

static uint16_t s_awb_sum[VSI_AWB_SP_STAT_BLOCK_CNT][3];
static uint8_t s_awb_mean[VSI_AWB_SP_STAT_BLOCK_CNT][3];
static uint32_t s_awb_frame_id;

static void pt_dnr_awb_stat_accumulate(const uint8_t *y, const uint8_t *uv,
				       uint32_t iwidth, uint32_t row0, uint32_t rows)
{
	for (uint32_t r = 0; r < rows; r++) {
		uint32_t y_abs = row0 + r;
		uint32_t by;
		const uint8_t *yline;
		const uint8_t *uvline;

		if ((y_abs % PT_DNR_AWB_STAT_STEP_Y) != 0U) {
			continue;
		}

		by = y_abs / PT_DNR_AWB_STAT_BLOCK_PX_Y;
		if (by >= VSI_AWB_SP_STAT_BLOCKS_Y) {
			continue;
		}

		yline = y + r * iwidth;
		/*
		 * NV12: luma row y_abs even samples the UV row y_abs / 2, and
		 * this segment's UV plane starts at row0 / 2.
		 */
		uvline = uv + (r / 2U) * iwidth;

		for (uint32_t x = 0; x < iwidth; x += PT_DNR_AWB_STAT_STEP_X) {
			uint32_t bx = x / PT_DNR_AWB_STAT_BLOCK_PX_X;
			uint32_t blk = (by * VSI_AWB_SP_STAT_BLOCKS_X) + bx;

			if (bx >= VSI_AWB_SP_STAT_BLOCKS_X) {
				break;
			}

			s_awb_sum[blk][VSI_AWB_SP_STAT_MEAN_Y] += yline[x];
			/* One interleaved UV pair covers the 2x2 pixel group. */
			s_awb_sum[blk][VSI_AWB_SP_STAT_MEAN_CB] += uvline[x];
			s_awb_sum[blk][VSI_AWB_SP_STAT_MEAN_CR] += uvline[x + 1U];
		}
	}
}

static void pt_dnr_awb_stat_publish(void)
{
	for (uint32_t i = 0; i < VSI_AWB_SP_STAT_BLOCK_CNT; i++) {
		s_awb_mean[i][VSI_AWB_SP_STAT_MEAN_Y] =
			(uint8_t)(s_awb_sum[i][VSI_AWB_SP_STAT_MEAN_Y] / PT_DNR_AWB_STAT_SAMPLES);
		s_awb_mean[i][VSI_AWB_SP_STAT_MEAN_CB] =
			(uint8_t)(s_awb_sum[i][VSI_AWB_SP_STAT_MEAN_CB] / PT_DNR_AWB_STAT_SAMPLES);
		s_awb_mean[i][VSI_AWB_SP_STAT_MEAN_CR] =
			(uint8_t)(s_awb_sum[i][VSI_AWB_SP_STAT_MEAN_CR] / PT_DNR_AWB_STAT_SAMPLES);
	}

	s_awb_frame_id++;
	VSI_ISP_AwbSpStatUpdate((const uint8_t (*)[3])s_awb_mean, s_awb_frame_id);
}

/*
 * Runs in the ISP MI interrupt. The ring holds ring_seg_cnt segments and the MI
 * restarts at segment 0 on every frame, so segment (line - 1) % ring_seg_cnt is
 * the one that just completed. Doing the work here rather than on a thread is
 * what keeps us inside the ring wrap deadline.
 */
static void pt_frame_dnr_line_isr(uint32_t sequence, uint32_t line, uint8_t chnl,
				  uint8_t ok, void *param)
{
	pt_frame_dnr_ctx_t *ctx = (pt_frame_dnr_ctx_t *)param;
	uint32_t iwidth = ctx->width;
	uint32_t iheight = ctx->height;
	uint32_t row0, rows, seg;
	uint32_t next_row0, next_rows;
	uint32_t alpha;
	uint8_t *ring_y, *ring_uv;
	uint8_t *slot_y, *slot_uv;
	uint8_t *pref_y, *pref_uv;
	uint32_t slot_idx;

	if (chnl != ISP_MP_CHN_ID || line == 0) {
		return;
	}

	ctx->frame_closed = 0;
	if (!ok) {
		return;
	}

	row0 = (line - 1) * PT_DNR_SEG_LUMA_LINES;
	if (row0 >= iheight) {
		if (!ctx->frame_corrupt) {
			ctx->corrupt_reason = PT_DNR_DROP_RANGE;
			ctx->frame_corrupt = 1;
		}
		return;
	}

	rows = iheight - row0;
	if (rows > PT_DNR_SEG_LUMA_LINES) {
		rows = PT_DNR_SEG_LUMA_LINES;
	}
	seg = (line - 1) % ctx->ring_seg_cnt;

	ring_y = (uint8_t *)(uintptr_t)(ctx->ring_y_addr + seg * iwidth * PT_DNR_SEG_LUMA_LINES);
	ring_uv = (uint8_t *)(uintptr_t)(ctx->ring_uv_addr + seg * iwidth * PT_DNR_SEG_CHROMA_LINES);

	slot_idx = ctx->slot_index;
	slot_y = ctx->slot[slot_idx];
	slot_uv = slot_y + iwidth * PT_DNR_SEG_LUMA_LINES;
	pref_y = ctx->slot[slot_idx ^ 1U];
	pref_uv = pref_y + iwidth * PT_DNR_SEG_LUMA_LINES;

	/*
	 * AWB block statistics: reset on the first segment, accumulate on every
	 * segment, publish when an intact frame is complete. Kept ahead of both
	 * paths below so the AWB keeps its statistics with 3DNR gated off too.
	 */
	if (iwidth == PT_DNR_AWB_STAT_WIDTH && iheight == PT_DNR_AWB_STAT_HEIGHT) {
		if (row0 == 0U) {
			os_memset(s_awb_sum, 0, sizeof(s_awb_sum));
		}
		pt_dnr_awb_stat_accumulate(ring_y, ring_uv, iwidth, row0, rows);
		if (row0 + PT_DNR_SEG_LUMA_LINES >= iheight && !ctx->frame_corrupt) {
			pt_dnr_awb_stat_publish();
		}
	}

	/* Prefetch the next history segment into the spare slot. */
	next_row0 = row0 + PT_DNR_SEG_LUMA_LINES;
	next_rows = 0;
	if (next_row0 < iheight) {
		next_rows = iheight - next_row0;
		if (next_rows > PT_DNR_SEG_LUMA_LINES) {
			next_rows = PT_DNR_SEG_LUMA_LINES;
		}
	}

	if (next_rows != 0U) {
		uint8_t *next_his_y = ctx->history + next_row0 * iwidth;
		uint8_t *next_his_uv = ctx->history + (uint32_t)iwidth * iheight +
				       next_row0 * iwidth / 2U;
		/* Y and UV chained into one linked list: a single kick, the engine
		 * walks both nodes back to back. */
		pt_dma_seg_t segs[PT_DMA_COPY_SEG_CNT] = {
			{ (uint32_t)(uintptr_t)next_his_y, (uint32_t)(uintptr_t)pref_y,
			  next_rows * iwidth },
			{ (uint32_t)(uintptr_t)next_his_uv, (uint32_t)(uintptr_t)pref_uv,
			  next_rows * iwidth / 2U },
		};

		pt_dma_copy_chain(PT_DMA_COPY_RDMA_IDX, segs, PT_DMA_COPY_CHECK_IDLE);
	}

	alpha = ctx->hist_flush ? PT_DNR_BLEND_ALPHA_PASSTHROUGH : ctx->blend_alpha;
	if (ctx->blend_on) {
		pt_dnr_blend(ring_y, ring_y, slot_y, rows * iwidth, alpha);
	}
	bk_dcache_clean_for_producer(ring_y, rows * iwidth);

	/*
	 * Publish the block to the encoder. A consumer that has fallen more than
	 * ring_seg_cnt blocks behind would read a segment the ISP is about to
	 * overwrite, so the frame is abandoned instead.
	 */
	if (ctx->enc_active) {
		uint32_t enc_line = (ctx->ops.lines_read != NULL) ?
				    ctx->ops.lines_read(ctx->ops.user_data) : 0U;

		if (!ctx->frame_corrupt && line <= enc_line + ctx->ring_seg_cnt) {
			ctx->ops.lines_ready(line, ctx->ops.user_data);
		} else if (!ctx->frame_corrupt) {
			ctx->corrupt_reason = PT_DNR_DROP_BUSY;
			ctx->frame_corrupt = 1;
		}
	}

	if (ctx->blend_on) {
		pt_dnr_blend(ring_uv, ring_uv, slot_uv, rows * iwidth / 2U, alpha);
	}
	bk_dcache_clean_for_producer(ring_uv, rows * iwidth / 2U);

	ctx->slot_index = slot_idx ^ 1U;

	/*
	 * First usable block of a frame: start the encoder and publish this block.
	 * The atomic claim keeps pt_frame_dnr_line_on_encode_done() from kicking a
	 * second encode for the same frame.
	 */
	if (!ctx->frame_corrupt &&
	    __atomic_load_n(&ctx->pending_abort, __ATOMIC_ACQUIRE) == 0U &&
	    __atomic_exchange_n(&ctx->enc_active, 1U, __ATOMIC_ACQ_REL) == 0U) {
		if (ctx->ops.frame_start(sequence, ctx->ops.user_data) == 0) {
			ctx->ops.lines_ready(line, ctx->ops.user_data);
		} else {
			__atomic_store_n(&ctx->enc_active, 0U, __ATOMIC_RELEASE);
		}
	}

	/*
	 * Serialise history access: the prefetch of the next segment has retired
	 * before the write-back of this one starts, so the single history frame is
	 * never read and written at the same time.
	 */
	pt_dma_copy_wait(PT_DMA_COPY_RDMA_IDX);
	pt_dma_copy_wait(PT_DMA_COPY_WDMA_IDX);

	uint8_t *his_y = ctx->history + row0 * iwidth;
	uint8_t *his_uv = ctx->history + (uint32_t)iwidth * iheight + row0 * iwidth / 2U;
	pt_dma_seg_t segs[PT_DMA_COPY_SEG_CNT] = {
		{ (uint32_t)(uintptr_t)ring_y, (uint32_t)(uintptr_t)his_y, rows * iwidth },
		{ (uint32_t)(uintptr_t)ring_uv, (uint32_t)(uintptr_t)his_uv,
		  rows * iwidth / 2U },
	};

	/* Y and UV chained into one linked list: a single kick. */
	pt_dma_copy_chain(PT_DMA_COPY_WDMA_IDX, segs, PT_DMA_COPY_CHECK_IDLE);
}

static void pt_frame_dnr_end_isr(uint32_t sequence, uint32_t line, uint8_t chnl,
				 uint8_t ok, void *param)
{
	pt_frame_dnr_ctx_t *ctx = (pt_frame_dnr_ctx_t *)param;
	uint32_t rows0;
	uint8_t dropped;

	if (chnl != ISP_MP_CHN_ID) {
		return;
	}

	if (!ok && !ctx->frame_corrupt) {
		uint32_t enc_line = (ctx->ops.lines_read != NULL) ?
				    ctx->ops.lines_read(ctx->ops.user_data) : 0U;
		uint32_t shortfall = (line < ctx->blocks_per_frame) ?
				     (ctx->blocks_per_frame - line) : 0U;

		/*
		 * The ISP marks the frame invalid at frame end (isp_core.c:
		 * ok = !force_drop && line == total_line). With only 1~2 missing
		 * 16-line interrupts the pixels are still intact, the segment ISRs
		 * were merely merged or lost, and the frame-end publish covers the
		 * tail with blocks_per_frame, so the encoder still produces a good
		 * frame: do not drop it and do not stop the encoder. Only a larger
		 * shortfall (e.g. a startup truncation) or an ISP forced drop
		 * (line == total_line) abandons the whole frame.
		 */
		if (shortfall != 0U && shortfall <= PT_DNR_LINE_SHORT_TOL &&
		    ctx->enc_active && (enc_line + ctx->ring_seg_cnt) >= line) {
			ctx->line_short++;
			if ((ctx->line_short % 32U) == 1U) {
				LOGW("frame short %u blk: seq=%u line=%u total=%u enc_line=%u n=%u\r\n",
				     shortfall, sequence, line, ctx->blocks_per_frame,
				     enc_line, ctx->line_short);
			}
		} else {
			LOGW("frame not ok: seq=%u line=%u total=%u enc_line=%u\r\n",
			     sequence, line, ctx->blocks_per_frame, enc_line);
			ctx->corrupt_reason = PT_DNR_DROP_ISP_ERR;
			ctx->frame_corrupt = 1;
		}
	}

	if (ctx->frame_corrupt) {
		if (ctx->corrupt_reason == PT_DNR_DROP_BUSY) {
			ctx->drop_busy++;
		} else {
			ctx->drop_isp_err++;
		}
		if (ctx->enc_active) {
			/* The encoder is mid-frame on corrupt input: let the worker
			 * stop it and force an IDR rather than publishing garbage. */
			__atomic_store_n(&ctx->pending_abort, 1U, __ATOMIC_RELEASE);
		}
	} else if (!ctx->enc_active) {
		ctx->drop_busy++;
	} else {
		/* Cover the trailing block shorter than 16 lines. */
		ctx->ops.lines_ready(ctx->blocks_per_frame, ctx->ops.user_data);
		ctx->published++;
	}

	/* Whether this frame was really abandoned (as opposed to an ok==0 frame
	 * whose only defect was a couple of merged 16-line interrupts and that was
	 * published normally). Only a real drop leaves a polluted reference in
	 * history, so only a real drop asks the next frame to flush it. */
	dropped = ctx->frame_corrupt;
	ctx->frame_corrupt = 0;
	ctx->corrupt_reason = PT_DNR_DROP_NONE;
	ctx->enc_active = 0;
	ctx->frame_closed = 1;

	/* Latch the gate for the frame that starts next, so it stays consistent
	 * across all of that frame's segments. */
	ctx->blend_on = ctx->want_on;
	ctx->blend_alpha = __atomic_load_n(&s_dnr_alpha, __ATOMIC_RELAXED);

	/* The write-back of the last segment must retire before history is read
	 * again for the next frame. */
	pt_dma_copy_wait(PT_DMA_COPY_WDMA_IDX);
	ctx->hist_flush = dropped;

	/*
	 * Prefetch segment 0 of the history the next frame will blend against.
	 * Done on the drop path too, otherwise the first segment of the next frame
	 * would blend against whatever the previous frame left in the slot.
	 */
	rows0 = (ctx->height < PT_DNR_SEG_LUMA_LINES) ? ctx->height : PT_DNR_SEG_LUMA_LINES;
	if (rows0 != 0U) {
		uint8_t *slot_y = ctx->slot[ctx->slot_index];
		uint8_t *slot_uv = slot_y + ctx->width * PT_DNR_SEG_LUMA_LINES;
		/* Y and UV chained into one linked list: a single kick. */
		pt_dma_seg_t segs[PT_DMA_COPY_SEG_CNT] = {
			{ (uint32_t)(uintptr_t)ctx->history, (uint32_t)(uintptr_t)slot_y,
			  rows0 * ctx->width },
			{ (uint32_t)(uintptr_t)(ctx->history +
						(uint32_t)ctx->width * ctx->height),
			  (uint32_t)(uintptr_t)slot_uv, rows0 * ctx->width / 2U },
		};

		pt_dma_copy_chain(PT_DMA_COPY_RDMA_IDX, segs, PT_DMA_COPY_CHECK_IDLE);
	}

	rtos_set_semaphore(&ctx->frame_sem);
}

/*
 * Per-frame alpha decision, on the worker: the ISO and intra-CU queries are far
 * too heavy for the line ISR. AUTO blends every frame and the tree owns the
 * strength. Results take effect from the frame after next: the frame-end ISR
 * latches want_on and the alpha so every frame blends at one consistent
 * strength.
 */
static void pt_dnr_auto_eval(pt_frame_dnr_ctx_t *ctx)
{
	pt_frame_dnr_mode_t mode = pt_frame_dnr_mode_get();
	uint8_t want = 0;

	if (mode == PT_FRAME_DNR_MODE_MANUAL_ON) {
		want = 1;
	} else if (mode == PT_FRAME_DNR_MODE_MANUAL_OFF) {
		want = 0;
	} else {
		uint32_t iso = pt_dnr_query_iso(ctx);
		uint32_t intra = pt_dnr_query_intra_cu8(ctx);
		uint32_t alpha;
		char leaf = '-';

		want = 1U;

		/*
		 * Skip the tree until the encoder has produced statistics
		 * (intra == 0, e.g. right after attach) and keep the previous
		 * alpha, like the reference project.
		 */
		if (intra != 0U) {
			int idx = pt_dnr_alpha_decide_index(iso, intra);

			leaf = (char)('a' + idx);
			alpha = s_dnr_alpha_param[idx];
			__atomic_store_n(&s_dnr_alpha, alpha, __ATOMIC_RELEASE);
		} else {
			alpha = pt_frame_dnr_alpha_get();
		}

		s_eval_iso = iso;
		s_eval_intra = intra;
		s_eval_leaf = leaf;
		s_eval_alpha = alpha;

		if (s_trace_on) {
			LOGI("auto eval: iso=%u intra=%u leaf=%c alpha=%u want=%u\r\n",
			     iso, intra, leaf, alpha, want);
		}
	}

	ctx->want_on = want;
}

static void pt_frame_dnr_worker(beken_thread_arg_t arg)
{
	pt_frame_dnr_ctx_t *ctx = (pt_frame_dnr_ctx_t *)arg;

	rtos_set_semaphore(&ctx->worker_sem);

	while (ctx->worker_run) {
		if (rtos_get_semaphore(&ctx->frame_sem, PT_DNR_WORKER_POLL_MS) != BK_OK) {
			continue;
		}
		if (!ctx->worker_run) {
			break;
		}

		if (__atomic_exchange_n(&ctx->pending_abort, 0U, __ATOMIC_ACQ_REL) != 0U) {
			if (ctx->ops.abort != NULL) {
				ctx->ops.abort(ctx->ops.user_data);
			}
		}

		pt_dnr_auto_eval(ctx);
	}

	ctx->worker = NULL;
	rtos_set_semaphore(&ctx->worker_sem);
	rtos_delete_thread(NULL);
}

void pt_frame_dnr_line_on_encode_done(void)
{
	pt_frame_dnr_ctx_t *ctx = &s_dnr_ctx;

	if (!ctx->started || !ctx->frame_closed || ctx->frame_corrupt ||
	    ctx->ops.frame_start == NULL) {
		return;
	}
	if (__atomic_load_n(&ctx->pending_abort, __ATOMIC_ACQUIRE) != 0U) {
		return;
	}
	if (__atomic_exchange_n(&ctx->enc_active, 1U, __ATOMIC_ACQ_REL) != 0U) {
		return;
	}

	if (ctx->ops.frame_start(0, ctx->ops.user_data) != 0) {
		__atomic_store_n(&ctx->enc_active, 0U, __ATOMIC_RELEASE);
	}
}

static void pt_frame_dnr_buffers_free(pt_frame_dnr_ctx_t *ctx)
{
	if (ctx->history != NULL) {
		bk_frame_buffer_free(ctx->history);
		ctx->history = NULL;
	}

	for (uint8_t i = 0; i < PT_DNR_SLOT_CNT; i++) {
		if (ctx->slot_buf[i] != NULL) {
			hsram_free(ctx->slot_buf[i]);
			ctx->slot_buf[i] = NULL;
			ctx->slot[i] = NULL;
		}
	}
}

static bk_err_t pt_frame_dnr_buffers_alloc(pt_frame_dnr_ctx_t *ctx)
{
	uint32_t luma_size = (uint32_t)ctx->width * ctx->height;
	uint32_t slot_size = (uint32_t)ctx->width * PT_DNR_SEG_LUMA_LINES * 3U / 2U + 32U;

	ctx->history = (uint8_t *)bk_frame_buffer_malloc(MEM_SLAB_HEAP_UNCODED,
							 ctx->frame_size);
	if (ctx->history == NULL) {
		LOGE("alloc history buffer failed, size %u\r\n", ctx->frame_size);
		return BK_ERR_NO_MEM;
	}

	/* Neutral black, so the very first blend cannot pick up stale PSRAM. */
	os_memset(ctx->history, 0x10, luma_size);
	os_memset(ctx->history + luma_size, 0x80, ctx->frame_size - luma_size);

	for (uint8_t i = 0; i < PT_DNR_SLOT_CNT; i++) {
		ctx->slot_buf[i] = (uint8_t *)hsram_malloc(slot_size);
		if (ctx->slot_buf[i] == NULL) {
			LOGE("alloc dma staging slot %u failed\r\n", i);
			pt_frame_dnr_buffers_free(ctx);
			return BK_ERR_NO_MEM;
		}
		ctx->slot[i] = (uint8_t *)(((uint32_t)(uintptr_t)ctx->slot_buf[i] + 31) & ~31U);
	}

	return BK_OK;
}

static avdk_err_t pt_frame_dnr_channel_control(pt_frame_dnr_ctx_t *ctx,
					       bk_cam_interface_ioctl_t command)
{
	uint8_t channel = ISP_MP_CHN_ID;

	return bk_isp_camera_ctlr_ioctl(ctx->cam_handle, command, &channel);
}

bk_err_t pt_frame_dnr_line_start(void *isp_handle, void *camera,
				 const pt_frame_dnr_ops_t *ops)
{
	pt_frame_dnr_ctx_t *ctx = &s_dnr_ctx;
	isp_control_t *isp_control = (isp_control_t *)isp_handle;
	isp_channel_config_t *chn;
	bk_err_t ret;

	if (isp_handle == NULL || camera == NULL || ops == NULL ||
	    ops->frame_start == NULL || ops->lines_ready == NULL) {
		return BK_ERR_PARAM;
	}
	if (ctx->started) {
		return BK_OK;
	}

	chn = &isp_control->chn[ISP_MP_CHN_ID];
	if (!chn->enable_flexa || chn->y_addr == 0 || chn->u_addr <= chn->y_addr ||
	    chn->buf_cnt == 0) {
		LOGE("ISP MP channel is not in flexa mode\r\n");
		return BK_ERR_STATE;
	}

	os_memset(ctx, 0, sizeof(*ctx));
	ctx->isp_control = isp_control;
	ctx->cam_handle = (bk_isp_camera_ctlr_handle_t)camera;
	ctx->width = chn->chn_attr.chnFormat.width;
	ctx->height = chn->chn_attr.chnFormat.height;
	ctx->frame_size = (uint32_t)ctx->width * ctx->height * 3U / 2U;
	ctx->ring_y_addr = chn->y_addr;
	ctx->ring_uv_addr = chn->u_addr;
	ctx->ring_seg_cnt = chn->buf_cnt;
	ctx->blocks_per_frame = (uint8_t)((ctx->height + PT_DNR_SEG_LUMA_LINES - 1U) /
					  PT_DNR_SEG_LUMA_LINES);
	ctx->ops = *ops;
	/* First frame has no usable history yet: pass it through. */
	ctx->want_on = 0;
	ctx->blend_on = 0;
	ctx->blend_alpha = pt_frame_dnr_alpha_get();

	ret = pt_frame_dnr_buffers_alloc(ctx);
	if (ret != BK_OK) {
		return ret;
	}

	ret = rtos_init_semaphore(&ctx->frame_sem, 1);
	if (ret != BK_OK) {
		LOGE("init frame sem failed: %d\r\n", ret);
		goto fail_buffers;
	}
	ret = rtos_init_semaphore(&ctx->worker_sem, 1);
	if (ret != BK_OK) {
		LOGE("init worker sem failed: %d\r\n", ret);
		goto fail_frame_sem;
	}

	ret = pt_dma_copy_open();
	if (ret != BK_OK) {
		goto fail_worker_sem;
	}

	ctx->worker_run = 1;
	ret = rtos_create_hsram_thread(&ctx->worker, BEKEN_DEFAULT_WORKER_PRIORITY - 5,
				       "pt_dnr_line",
				       (beken_thread_function_t)pt_frame_dnr_worker,
				       PT_DNR_WORKER_STACK, ctx);
	if (ret != BK_OK) {
		LOGE("create worker thread failed: %d\r\n", ret);
		ctx->worker_run = 0;
		goto fail_dma_copy;
	}
	rtos_get_semaphore(&ctx->worker_sem, BEKEN_WAIT_FOREVER);

	/*
	 * Take the MP channel away from the stock camera reader. In flexa mode the
	 * reader cannot consume the channel at all and logs an error every second;
	 * marking the channel as externally owned makes it idle quietly instead.
	 */
	if (pt_frame_dnr_channel_control(ctx, BK_CAM_IOCTL_CHANNEL_ACQUIRE) == AVDK_ERR_OK) {
		ctx->channel_acquired = 1;
	} else {
		LOGW("MP channel acquire failed, camera reader will log flexa errors\r\n");
	}

	/*
	 * The line ISR has to retire within (buf_cnt - 1) segment periods. At the
	 * default priority a single long peer ISR can push it past that, so raise
	 * ISP_MI above the other peripherals. The stop path restores the platform
	 * default (6) so later stock sessions are unaffected.
	 */
	arch_interrupt_set_priority(INT_SRC_ISP_MI, PT_DNR_ISP_MI_IRQ_PRIO_BOOST);

	ret = bk_isp_camera_register_isr_callback(ctx->cam_handle, ISR_TYPE_16LINE_DONE,
						  pt_frame_dnr_line_isr, ctx);
	if (ret != AVDK_ERR_OK) {
		LOGE("register line ISR failed: %d\r\n", ret);
		goto fail_channel;
	}

	ret = bk_isp_camera_register_isr_callback(ctx->cam_handle, ISR_TYPE_FRAME_COMPLETE,
						  pt_frame_dnr_end_isr, ctx);
	if (ret != AVDK_ERR_OK) {
		LOGE("register frame end ISR failed: %d\r\n", ret);
		(void)bk_isp_camera_deregister_isr_callback(ctx->cam_handle,
							    ISR_TYPE_16LINE_DONE, ctx);
		goto fail_channel;
	}

	ctx->started = 1;
	LOGI("pipeline started %ux%u frame=%u ring_seg=%u blocks=%u\r\n",
	     ctx->width, ctx->height, ctx->frame_size, ctx->ring_seg_cnt,
	     ctx->blocks_per_frame);
	return BK_OK;

fail_channel:
	/* Undo the boost applied above; stop() will not run for a failed start. */
	arch_interrupt_set_priority(INT_SRC_ISP_MI, PT_DNR_ISP_MI_IRQ_PRIO_DEFAULT);
	if (ctx->channel_acquired) {
		(void)pt_frame_dnr_channel_control(ctx, BK_CAM_IOCTL_CHANNEL_RELEASE);
		ctx->channel_acquired = 0;
	}
	ctx->worker_run = 0;
	rtos_set_semaphore(&ctx->frame_sem);
	rtos_get_semaphore(&ctx->worker_sem, BEKEN_WAIT_FOREVER);
fail_dma_copy:
	pt_dma_copy_close();
fail_worker_sem:
	rtos_deinit_semaphore(&ctx->worker_sem);
fail_frame_sem:
	rtos_deinit_semaphore(&ctx->frame_sem);
fail_buffers:
	pt_frame_dnr_buffers_free(ctx);

	return ret;
}

bk_err_t pt_frame_dnr_line_stop(void)
{
	pt_frame_dnr_ctx_t *ctx = &s_dnr_ctx;

	if (!ctx->started) {
		return BK_OK;
	}

	(void)bk_isp_camera_deregister_isr_callback(ctx->cam_handle, ISR_TYPE_16LINE_DONE, ctx);
	(void)bk_isp_camera_deregister_isr_callback(ctx->cam_handle, ISR_TYPE_FRAME_COMPLETE, ctx);

	/* Restore the platform-default ISP_MI priority (6) raised at start, so a
	 * following stock (non-3DNR) session runs with the same interrupt
	 * priorities as before the 3DNR session. */
	arch_interrupt_set_priority(INT_SRC_ISP_MI, PT_DNR_ISP_MI_IRQ_PRIO_DEFAULT);

	if (ctx->channel_acquired) {
		(void)pt_frame_dnr_channel_control(ctx, BK_CAM_IOCTL_CHANNEL_RELEASE);
		ctx->channel_acquired = 0;
	}

	ctx->worker_run = 0;
	rtos_set_semaphore(&ctx->frame_sem);
	rtos_get_semaphore(&ctx->worker_sem, BEKEN_WAIT_FOREVER);

	/* A prefetch or write-back may still be in flight; let both retire before
	 * the source and destination are handed back to the heaps. */
	pt_dma_copy_close();

	rtos_deinit_semaphore(&ctx->worker_sem);
	rtos_deinit_semaphore(&ctx->frame_sem);

	pt_frame_dnr_buffers_free(ctx);

	LOGI("pipeline stopped, published=%u drop busy=%u isp_err=%u short=%u iframe=%u\r\n",
        ctx->published, ctx->drop_busy, ctx->drop_isp_err, ctx->line_short, ctx->drop_iframe);

	ctx->started = 0;
	ctx->enc_active = 0;
	ctx->pending_abort = 0;
	ctx->frame_closed = 0;
	os_memset(&ctx->ops, 0, sizeof(ctx->ops));
	ctx->cam_handle = NULL;
	ctx->isp_control = NULL;
	return BK_OK;
}
