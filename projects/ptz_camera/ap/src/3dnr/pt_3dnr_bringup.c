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
 * Software-flexa H264 bring-up for the merged ptz_camera (3DNR framework).
 *
 * The stock flexa bond lets the encoder consume the ISP ring slice by slice
 * with no denoise. When 3DNR mode is enabled (see pt_3dnr_mode_set) the ISP
 * ring is blended in place by pt_frame_dnr_line.c in the 16-line interrupt and
 * each blend segment is published straight to a software-flexa encoder, which
 * reads the same ring. No whole frame is assembled in PSRAM. Everything
 * downstream of the encoder (encoded-data manager, doorbell transfer, OSD) is
 * identical for both modes.
 *
 * Mode selection is session-level: doorbell_camera_turn_on() and
 * smart_ipc_h264_attach() read pt_3dnr_mode_enabled() once per camera
 * session and latch it, so the pipeline built for a session is also the
 * one torn down for it. In this project the live build path is
 * smart_ipc_h264_attach() (state-machine start_monitoring);
 * doorbell_video_transfer_turn_on() detects a pending selection change
 * and rebuilds the pipeline before the first transfer reader opens, so
 * toggling the flag then opening the preview applies the new mode. The
 * flag is RAM-only (like every other APK setting in this project) and
 * resets to disabled (stock flexa path) on reboot.
 *
 * Day/night and IR-cut control are not handled here: pt_light_service does
 * that.
 */

#include <os/os.h>
#include <os/mem.h>
#include <os/str.h>
#include <components/log.h>
#include <common/bk_err.h>
#include "cli.h"

#include "driver/isp.h"
#include "driver/isp_base.h"
#include "components/bk_frame_buffer.h"
#include "components/bk_encode/bk_h264_encode_ctlr.h"
#include "app_camera.h"
#include "mds_img_manager.h"
#include "pt_frame_dnr_line.h"
#include "pt_3dnr_bringup.h"
#include "device_cloud.h"
#include "doorbell_devices.h"
#if CONFIG_NTWK_H264_DROP_POLICY
#include "h264_backpressure_drop.h"
#endif

#define TAG "ptz-frame"

#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

/*
 * RAM-only 3DNR mode flag (session-level pipeline selection).
 *
 * false (default): doorbell_camera_turn_on() builds the stock flexa encoder +
 *                  ISP->H264 bond, exactly like ptz_camera before the merge.
 * true:            it calls pt_camera_frame_codec_bond_start() instead, which
 *                  runs the line-interrupt temporal 3DNR assembler in front of
 *                  a frame-mode encoder.
 *
 * The flag is read once per camera turn-on and latched for the whole session
 * (see doorbell_devices.c s_session_3dnr), so changing it during a live
 * preview takes effect at the next session. Its value comes from the
 * registration config persisted in env (see pt_3dnr_load_from_env), which is
 * reloaded before every camera session.
 */
static bool s_3dnr_mode_enabled = false;

bool pt_3dnr_mode_enabled(void)
{
    return s_3dnr_mode_enabled;
}

void pt_3dnr_mode_set(bool enabled)
{
    s_3dnr_mode_enabled = enabled;
    LOGI("3DNR mode %s (effective at next camera session)\r\n",
         enabled ? "enabled" : "disabled");
}

void pt_3dnr_load_from_env(void)
{
    int enabled = 0;

    if (device_cloud_get_video_3dnr(&enabled) != BK_OK) {
        LOGW("no persisted 3dnr setting, fallback to stock\r\n");
        enabled = 0;
    }

    pt_3dnr_mode_set(enabled != 0);
}

/*
 * Reuse the stock output-buffer request callback from multimedia_device_service's
 * app_codec.c (non-static global). It wraps the encoded-data manager exactly as
 * the flexa path does, so the network/session plumbing is unchanged.
 *
 * The completion callback, however, is project-local: the stock
 * encoder_buffer_complete() re-targets the drop-policy force-IDR at
 * app_codec_enc_handler, which stays NULL in the frame path (this project owns a
 * private encoder s_frame_enc instead). Routing the force-IDR to app_codec's NULL
 * handle silently swallows it, so after a network-congestion frame drop the
 * decoder never gets an IDR to resync and moving areas stay mosaicked until the
 * next natural GOP boundary. We mirror the stock plumbing but drive force-IDR on
 * s_frame_enc so recovery actually happens.
 */
extern void *encoder_buffer_request(uint32_t buffer_len, void *args);

/* Same GOP the stock flexa encoder uses in app_codec.c's app_h264e_turn_on(). */
#define PTZ_FRAME_GOP_FRAME_COUNT 40

static bk_h264_encode_ctlr_handle_t s_frame_enc = NULL;
static volatile uint8_t s_frame_enc_ready = 0;
static uint8_t s_dnr_line_started = 0;
static uint32_t s_frame_width = 0;
static uint32_t s_frame_height = 0;

/* Blocks the encoder has consumed, refreshed from the vcenc slice-done ISR.
 * The DNR pipeline reads it from the line ISR for its lag guard. */
static volatile uint32_t s_3dnr_rd_blocks;

static uint32_t pt_3dnr_encoder_buffer_complete(bk_h264_encode_outbuf_info_t *info)
{
	if (info == NULL || info->outbuf == NULL) {
		return BK_FAIL;
	}

	uint32_t frame_size = ((sizeof(frame_buffer_t) + 63) >> 6) << 6;
	frame_buffer_t *buffer = (frame_buffer_t *)((uint8_t *)info->outbuf - frame_size);
	if (info->status == BK_OK) {
		buffer->length = info->length;
		buffer->h264_type = info->type;
		buffer->fmt = PIXEL_FMT_H264;
		buffer->sequence = info->sequence;
		buffer->width = s_frame_width;
		buffer->height = s_frame_height;
		bk_encoded_data_complete_request((uint8_t *)buffer);
#if CONFIG_NTWK_H264_DROP_POLICY
		if (ntwk_h264_backpressure_drop_consume_force_idr() && s_frame_enc != NULL) {
			bk_h264_encode_force_idr(s_frame_enc);
		}
#endif
	} else {
		bk_encoded_data_free_request((uint8_t *)buffer);
	}

	/*
	 * The engine is free again: let the DNR pipeline hand it the next frame
	 * right away instead of waiting for that frame's first 16-line interrupt,
	 * which is too late for a three-segment ring.
	 */
	pt_frame_dnr_line_on_encode_done();

	return BK_OK;
}

/* Slice-done: vcenc reports how many 16-line blocks it has consumed. */
static void pt_3dnr_flexa_done(uint32_t rd_blocks, void *arg)
{
	(void)arg;
	s_3dnr_rd_blocks = rd_blocks;
}

/* Kick one frame. Runs in the ISP line ISR (or the encode-done callback). */
static int pt_3dnr_frame_start(uint32_t sequence, void *user_data)
{
	(void)sequence;
	(void)user_data;

	if (s_frame_enc == NULL || !s_frame_enc_ready) {
		return -1;
	}

	/* Fresh frame: the lag guard counts from zero again. */
	s_3dnr_rd_blocks = 0;
	if (bk_h264_encode_ioctl(s_frame_enc, BK_H264_ENCODE_IOCTL_SET_FRAME_READY,
				 NULL) != AVDK_ERR_OK) {
		return -1;
	}
	return 0;
}

static void pt_3dnr_lines_ready(uint32_t line, void *user_data)
{
	(void)user_data;

	if (s_frame_enc == NULL || !s_frame_enc_ready) {
		return;
	}
	(void)bk_h264_encode_ioctl(s_frame_enc, BK_H264_ENCODE_IOCTL_SET_FLEXA_LINES_READY,
				   (void *)(uintptr_t)line);
}

static uint32_t pt_3dnr_lines_read(void *user_data)
{
	(void)user_data;
	return s_3dnr_rd_blocks;
}

/* Motion proxy for the AUTO alpha decision: intra 8x8 CUs of the last frame. */
static uint32_t pt_3dnr_intra_cu8(void *user_data)
{
	bk_h264_encode_stream_info_t stream_info = {0};

	(void)user_data;

	if (s_frame_enc == NULL || !s_frame_enc_ready) {
		return 0;
	}
	if (bk_h264_encode_ioctl(s_frame_enc, BK_H264_ENCODE_IOCTL_GET_STREAM_INFO,
				 &stream_info) != AVDK_ERR_OK) {
		return 0;
	}
	return stream_info.intra_cu8_num;
}

/* Frame is unusable: stop the encoder and make the next frame an IDR. */
static void pt_3dnr_abort(void *user_data)
{
	(void)user_data;

	if (s_frame_enc == NULL) {
		return;
	}
	(void)bk_h264_encode_ioctl(s_frame_enc, BK_H264_ENCODE_IOCTL_STOP_ENCODE, NULL);
	(void)bk_h264_encode_force_idr(s_frame_enc);
}

static const pt_frame_dnr_ops_t s_3dnr_ops = {
	.frame_start = pt_3dnr_frame_start,
	.lines_ready = pt_3dnr_lines_ready,
	.lines_read = pt_3dnr_lines_read,
	.intra_cu8 = pt_3dnr_intra_cu8,
	.abort = pt_3dnr_abort,
	.user_data = NULL,
};

static const char *pt_3dnr_mode_name(pt_frame_dnr_mode_t mode)
{
	switch (mode) {
	case PT_FRAME_DNR_MODE_AUTO:
		return "auto";
	case PT_FRAME_DNR_MODE_MANUAL_OFF:
		return "manual-off";
	case PT_FRAME_DNR_MODE_MANUAL_ON:
		return "manual-on";
	default:
		return "unknown";
	}
}

static void pt_3dnr_print_status(void)
{
	pt_frame_dnr_stats_t stats = {0};
	uint32_t eval_iso = 0;
	uint32_t eval_intra = 0;
	uint32_t eval_alpha = 0;
	char eval_leaf = '-';

	pt_frame_dnr_stats_get(&stats);
	pt_frame_dnr_last_eval_get(&eval_iso, &eval_intra, &eval_leaf, &eval_alpha);
	LOGI("NDR mode=%s want=%u active=%u alpha=%u\r\n",
	     pt_3dnr_mode_name(pt_frame_dnr_mode_get()),
	     pt_frame_dnr_is_requested(),
	     pt_frame_dnr_is_active(),
	     pt_frame_dnr_alpha_get());
	LOGI("NDR eval: iso=%u intra=%u leaf=%c alpha=%u trace=%u\r\n",
	     eval_iso, eval_intra, eval_leaf, eval_alpha, pt_frame_dnr_trace_get());
	LOGI("NDR published=%u drop busy=%u isp_err=%u short=%u iframe=%u\r\n",
         stats.published, stats.drop_busy, stats.drop_isp_err, stats.line_short, stats.drop_iframe);
}

static uint8_t pt_3dnr_parse_u32(const char *text, uint32_t *value)
{
	char *end = NULL;
	unsigned long parsed;

	if (text == NULL || value == NULL || text[0] == '\0') {
		return 0;
	}
	parsed = os_strtoul(text, &end, 0);
	if (end == text || end == NULL || *end != '\0') {
		return 0;
	}
	*value = (uint32_t)parsed;
	return 1;
}

static void cli_ptz_dnr_cmd(char *pcWriteBuffer, int xWriteBufferLen,
			    int argc, char **argv)
{
	(void)pcWriteBuffer;
	(void)xWriteBufferLen;
	uint32_t value;

	if (argc == 2 && os_strcmp(argv[1], "auto") == 0) {
		pt_frame_dnr_mode_set(PT_FRAME_DNR_MODE_AUTO);
	} else if (argc == 2 && os_strcmp(argv[1], "on") == 0) {
		pt_frame_dnr_mode_set(PT_FRAME_DNR_MODE_MANUAL_ON);
	} else if (argc == 2 && os_strcmp(argv[1], "off") == 0) {
		pt_frame_dnr_mode_set(PT_FRAME_DNR_MODE_MANUAL_OFF);
	} else if (argc == 2 && os_strcmp(argv[1], "mode") == 0) {
		LOGI("3DNR mode=%s (pipeline selection, effective at next "
		     "camera session)\r\n",
		     pt_3dnr_mode_enabled() ? "on(frame)" : "off(stock)");
		return;
	} else if (argc == 3 && os_strcmp(argv[1], "mode") == 0 &&
		   (os_strcmp(argv[2], "on") == 0 ||
		    os_strcmp(argv[2], "off") == 0)) {
		pt_3dnr_mode_set(os_strcmp(argv[2], "on") == 0);
		return;
	} else if (argc == 3 && os_strcmp(argv[1], "alpha") == 0 &&
		   pt_3dnr_parse_u32(argv[2], &value) &&
		   value >= 1U && value <= PT_FRAME_DNR_ALPHA_MAX) {
		pt_frame_dnr_alpha_set(value);
	} else if (argc == 3 && os_strcmp(argv[1], "trace") == 0 &&
		   (os_strcmp(argv[2], "on") == 0 || os_strcmp(argv[2], "off") == 0)) {
		pt_frame_dnr_trace_set(os_strcmp(argv[2], "on") == 0);
	} else if (argc == 3 && os_strcmp(argv[1], "tbl") == 0 &&
		   os_strcmp(argv[2], "get") == 0) {
		pt_frame_dnr_alpha_param_dump();
		return;
	} else if (argc >= 5 && os_strcmp(argv[1], "tbl") == 0 &&
		   os_strcmp(argv[2], "set") == 0 && ((argc - 3) % 2 == 0)) {
		/* pt_dnr tbl set <a-o> <1-255> [<a-o> <1-255> ...] */
		for (int i = 3; i + 1 < argc; i += 2) {
			uint32_t leaf_value;

			if (argv[i][0] == '\0' || argv[i][1] != '\0' ||
			    !pt_3dnr_parse_u32(argv[i + 1], &leaf_value) ||
			    leaf_value < 1U || leaf_value > PT_FRAME_DNR_ALPHA_MAX ||
			    pt_frame_dnr_alpha_param_set(argv[i][0], leaf_value) != BK_OK) {
				LOGI("invalid leaf spec '%s %s' (use <a-o> <1-255>)\r\n",
				     argv[i], argv[i + 1]);
				return;
			}
			LOGI("set leaf %c=%u\r\n", argv[i][0], leaf_value);
		}
		pt_frame_dnr_alpha_param_dump();
		return;
	} else if (!(argc == 2 && os_strcmp(argv[1], "status") == 0)) {
		LOGI("usage: pt_dnr <auto|on|off|mode on|off|mode|status|"
		     "alpha 1..255|tbl get|"
		     "tbl set <a-o> <1..255> ...|trace on|off>\r\n");
		return;
	}

	pt_3dnr_print_status();
}

static const struct cli_command s_pt_3dnr_commands[] = {
	{"pt_dnr", "pt_dnr <auto|on|off|mode on|off|status|alpha|tbl|trace>", cli_ptz_dnr_cmd},
};

int pt_3dnr_cli_init(void)
{
	return cli_register_commands(s_pt_3dnr_commands,
				     sizeof(s_pt_3dnr_commands) /
				     sizeof(s_pt_3dnr_commands[0]));
}

/*
 * The frame-mode bond drives a PRIVATE encoder (s_frame_enc) that never passes
 * through the doorbell path, so it would otherwise run with the encoder's raw
 * defaults (no bitrate cap, very low QP) -> huge frames and bad motion mosaic.
 * Apply the SAME CONFIG_H264_QP_PRESET_* rate control the doorbell path uses
 * (doorbell_apply_h264_qp_preset, which is static in smart_ipc), so the two
 * projects produce comparable bitstreams.
 */
static bk_err_t pt_3dnr_apply_h264_qp_preset(bk_h264_encode_ctlr_handle_t enc)
{
	bk_h264_encode_rate_ctrl_t rate_ctrl = {0};
	const char *preset_name = NULL;

	if (enc == NULL) {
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
#else /* default / CONFIG_H264_QP_PRESET_BALANCED */
	preset_name = "balanced";
	rate_ctrl.bitrate = 1500000;
	rate_ctrl.qp_min_i = 26;
	rate_ctrl.qp_max_i = 43;
	rate_ctrl.qp_min_p = 34;
	rate_ctrl.qp_max_p = 43;
#endif

	avdk_err_t ret = bk_h264_encode_set_rate_ctrl(enc, &rate_ctrl);
	if (ret != AVDK_ERR_OK) {
		LOGE("apply h264 qp preset failed, ret=%d\r\n", ret);
		return BK_FAIL;
	}
	LOGI("h264 qp preset %s: bitrate=%u i=[%u,%u] p=[%u,%u]\r\n",
	     preset_name, rate_ctrl.bitrate, rate_ctrl.qp_min_i, rate_ctrl.qp_max_i,
	     rate_ctrl.qp_min_p, rate_ctrl.qp_max_p);
	return BK_OK;
}

int pt_camera_frame_codec_bond_start(void)
{
	bk_err_t ret;
	isp_channel_config_t *chn;
	bk_h264_encode_sw_flexa_config_t config;
	uint32_t ring_y_size;
	uint32_t input_size;

	if (s_frame_enc != NULL || s_dnr_line_started) {
		LOGW("already started\r\n");
		return BK_OK;
	}

	isp_control_t *isp_control = (isp_control_t *)app_isp_handle_get();
	if (isp_control == NULL) {
		LOGE("isp handle NULL\r\n");
		return BK_FAIL;
	}
	uint8_t chnl = ISP_MP_CHN_ID;
	chn = &isp_control->chn[chnl];

	/*
	 * The in-place blend and the software-flexa encoder both work directly on
	 * the ISP MP ring, so the channel must be in flexa (line) mode with a
	 * valid ring. This is exactly the geometry the stock flexa bond uses.
	 */
	if (!chn->enable_flexa || chn->buf_cnt < 2 || chn->y_addr == 0 ||
	    chn->u_addr <= chn->y_addr) {
		LOGE("ISP MP channel is not in flexa mode, cannot run 3DNR\r\n");
		return BK_FAIL;
	}

	uint32_t width = chn->chn_attr.chnFormat.width;
	uint32_t height = chn->chn_attr.chnFormat.height;
	uint32_t ring_buf_cnt = chn->buf_cnt;
	uint32_t ring_y_addr = chn->y_addr;

	/*
	 * The encoder loops the ring, so input_flexa_cnt must equal the ring
	 * segment count and input_size must describe the whole NV12 ring; vcenc
	 * derives its pending line count as input_size / (width * 3 / 2).
	 */
	ring_y_size = chn->u_addr - chn->y_addr;
	input_size = ring_y_size + ring_y_size / 2U;

	s_frame_width = width;
	s_frame_height = height;
	s_3dnr_rd_blocks = 0;

	bk_encoded_data_manager_init();

	os_memset(&config, 0, sizeof(config));
	config.width = width;
	config.height = height;
	config.input_format = BK_PIXEL_FORMAT_NV12;
	config.gop_frame_count = PTZ_FRAME_GOP_FRAME_COUNT;
	config.input_flexa_cnt = ring_buf_cnt;
	config.input_buf = ring_y_addr;
	config.input_size = input_size;
	config.outbuf_malloc = encoder_buffer_request;
	config.outbuf_malloc_args = NULL;
	config.outbuf_complete = pt_3dnr_encoder_buffer_complete;
	config.outbuf_complete_args = NULL;
	config.flexa_done = pt_3dnr_flexa_done;
	config.flexa_done_arg = NULL;

	ret = bk_h264_encode_sw_flexa_new(&s_frame_enc, &config);
	if (ret != BK_OK) {
		LOGE("sw-flexa encoder new failed: %d\r\n", ret);
		goto err_mgr;
	}
	ret = bk_h264_encode_init(s_frame_enc);
	if (ret != BK_OK) {
		LOGE("sw-flexa encoder init failed: %d\r\n", ret);
		goto err_enc_del;
	}
	ret = bk_h264_encode_open(s_frame_enc);
	if (ret != BK_OK) {
		LOGE("sw-flexa encoder open failed: %d\r\n", ret);
		goto err_enc_deinit;
	}

	/* Align rate control with the doorbell QP preset (see helper). */
	(void)pt_3dnr_apply_h264_qp_preset(s_frame_enc);

	/* Encoder debug stats every 2s (fps / frame-size counters). Useful for
	 * bring-up verification; remove for mass production to save the timer. */
	uint32_t debug_interval = 2000;
	bk_h264_encode_ioctl(s_frame_enc, BK_H264_ENCODE_IOCTL_DEBUG_START, &debug_interval);

	s_frame_enc_ready = 1;

	/*
	 * Start the pipeline last: it arms the line ISRs, and those need a live
	 * encoder handle to kick and to query the motion statistics.
	 */
	ret = pt_frame_dnr_line_start(isp_control, app_isp_camera_ctlr_handle_get(),
				      &s_3dnr_ops);
	if (ret != BK_OK) {
		LOGE("dnr line pipeline start failed: %d\r\n", ret);
		s_frame_enc_ready = 0;
		goto err_enc_close;
	}
	s_dnr_line_started = 1;

#if CONFIG_VIDEO_OSD
	/* Same deferred NTP retry as the flexa path. */
	doorbell_video_osd_start(s_frame_enc);
#endif

	LOGI("ptz sw-flexa codec+bond started %ux%u ring_seg=%u ring_bytes=%u\r\n",
	     width, height, ring_buf_cnt, input_size);
	return BK_OK;

err_enc_close:
	bk_h264_encode_close(s_frame_enc);
err_enc_deinit:
	bk_h264_encode_deinit(s_frame_enc);
err_enc_del:
	bk_h264_encode_delete(s_frame_enc);
	s_frame_enc = NULL;
err_mgr:
	bk_encoded_data_manager_deinit(1);
	return BK_FAIL;
}

int pt_camera_frame_codec_bond_stop(void)
{
#if CONFIG_VIDEO_OSD
	/* OSD and its NTP retry hold s_frame_enc; they must go before the encoder. */
	doorbell_video_osd_stop();
#endif

	/* Stop accepting kicks before the encoder (and its semaphores) goes away. */
	s_frame_enc_ready = 0;

	/* Disarm the ISRs and stop the worker before the encoder goes away: the
	 * line ISR kicks it and the worker may issue an abort against it. */
	if (s_dnr_line_started) {
		pt_frame_dnr_line_stop();
		s_dnr_line_started = 0;
	}

	if (s_frame_enc != NULL) {
		bk_h264_encode_ioctl(s_frame_enc, BK_H264_ENCODE_IOCTL_DEBUG_STOP, NULL);
		bk_h264_encode_close(s_frame_enc);
		bk_h264_encode_deinit(s_frame_enc);
		bk_h264_encode_delete(s_frame_enc);
		s_frame_enc = NULL;
	}

	bk_encoded_data_manager_deinit(1);
	return BK_OK;
}
