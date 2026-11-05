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
 * Frame-mode H264 bring-up for the merged ptz_camera (3DNR framework).
 *
 * The stock flexa bond lets the encoder consume the ISP ring slice by slice
 * with no denoise. When 3DNR mode is enabled (see pt_3dnr_mode_set) the ISP
 * ring is consumed by pt_frame_dnr_line.c instead, which blends it against the
 * previous frame in the 16-line interrupt and hands over whole frames; the
 * encoder therefore runs in frame mode. Everything downstream of the encoder
 * (encoded-data manager, doorbell transfer, OSD) is identical for both modes.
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
#include <time.h>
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
#if CONFIG_VIDEO_OSD
#include <driver/aon_rtc.h>
#include "video_osd.h"
#endif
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

/*
 * The encoder is kicked asynchronously (SET_FRAME_READY just posts to the HW
 * task), so at most one frame may be in flight. kick_pending tracks that; if the
 * encoder never reports completion we re-arm after this many assembled frames
 * rather than stalling the pipeline forever.
 */
#define PTZ_FRAME_KICK_STALL_FRAMES 10

#if CONFIG_VIDEO_OSD
#define PTZ_FRAME_OSD_MIN_NTP_EPOCH 1704067200L /* 2024-01-01 00:00:00 */
#endif

static bk_h264_encode_ctlr_handle_t s_frame_enc = NULL;
static uint8_t s_dnr_line_started = 0;
static uint32_t s_frame_width = 0;
static uint32_t s_frame_height = 0;
static volatile uint8_t s_kick_pending = 0;
static uint8_t s_kick_stall = 0;

static uint32_t pt_3dnr_encoder_buffer_complete(bk_h264_encode_outbuf_info_t *info)
{
	if (info == NULL || info->outbuf == NULL) {
		return BK_FAIL;
	}

	/* The encoder is done reading the assembled frame; hand it back before the
	 * bitstream is queued so the next ISP frame can be published immediately. */
	s_kick_pending = 0;
	pt_frame_dnr_line_release();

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

	return BK_OK;
}

/* Runs on the assembler worker thread once a full NV12 frame is ready. */
static void pt_3dnr_encode_kick(uint8_t *frame, uint32_t length,
				  uint32_t sequence, void *user_data)
{
	bk_h264_encode_input_t input;

	(void)sequence;
	(void)user_data;

	if (s_frame_enc == NULL) {
		pt_frame_dnr_line_release();
		return;
	}

	if (s_kick_pending) {
		if (++s_kick_stall < PTZ_FRAME_KICK_STALL_FRAMES) {
			pt_frame_dnr_line_release();
			return;
		}
		LOGW("encoder reported no completion for %u frames, re-arming\r\n", s_kick_stall);
		s_kick_pending = 0;
	}
	s_kick_stall = 0;

	input.input_buf = (uint32_t)(uintptr_t)frame;
	input.input_size = length;
	if (bk_h264_encode_ioctl(s_frame_enc, BK_H264_ENCODE_IOCTL_SET_INPUT_BUF,
				 &input) != AVDK_ERR_OK) {
		pt_frame_dnr_line_release();
		return;
	}

	s_kick_pending = 1;
	if (bk_h264_encode_ioctl(s_frame_enc, BK_H264_ENCODE_IOCTL_SET_FRAME_READY,
				 NULL) != AVDK_ERR_OK) {
		s_kick_pending = 0;
		pt_frame_dnr_line_release();
	}
}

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
	LOGI("NDR published=%u drop busy=%u isp_err=%u iframe=%u\r\n",
	     stats.published, stats.drop_busy, stats.drop_isp_err, stats.drop_iframe);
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

#if CONFIG_VIDEO_OSD
/*
 * doorbell_camera_turn_on() starts the timestamp OSD from info->encode_handle,
 * which the frame-mode branch leaves NULL because the encoder is private to this
 * file. Drive it from here instead so the 3DNR path keeps the stock OSD.
 */
static void pt_3dnr_video_osd_start(void)
{
	struct timeval tv = {0};
	struct tm tm_info = {0};
	time_t now;
	char datetime[32];

	if (bk_rtc_gettimeofday(&tv, NULL) != BK_OK ||
	    tv.tv_sec < PTZ_FRAME_OSD_MIN_NTP_EPOCH) {
		LOGW("skip time OSD: NTP time is not ready\r\n");
		return;
	}

	now = (time_t)tv.tv_sec;
	if (localtime_r(&now, &tm_info) == NULL) {
		LOGW("skip time OSD: invalid RTC time\r\n");
		return;
	}

	os_snprintf(datetime, sizeof(datetime), "%04d-%02d-%02d %02d:%02d:%02d",
		    tm_info.tm_year + 1900, tm_info.tm_mon + 1, tm_info.tm_mday,
		    tm_info.tm_hour, tm_info.tm_min, tm_info.tm_sec);

	if (video_osd_time_on(s_frame_enc, datetime) != AVDK_ERR_OK) {
		LOGE("start time OSD failed\r\n");
	}
}
#endif

int pt_camera_frame_codec_bond_start(void)
{
	bk_err_t ret;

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
	uint32_t width = isp_control->chn[chnl].chn_attr.chnFormat.width;
	uint32_t height = isp_control->chn[chnl].chn_attr.chnFormat.height;

	s_frame_width = width;
	s_frame_height = height;
	s_kick_pending = 0;
	s_kick_stall = 0;

	bk_encoded_data_manager_init();

	/*
	 * The assembler owns the frame buffers, so start it before the encoder:
	 * bk_h264_encode_frame_new() wants a valid input buffer up front even
	 * though every frame re-points it through SET_INPUT_BUF.
	 */
	ret = pt_frame_dnr_line_start(isp_control, app_isp_camera_ctlr_handle_get(),
				      NULL, pt_3dnr_encode_kick, NULL);
	if (ret != BK_OK) {
		LOGE("dnr line assembler start failed: %d\r\n", ret);
		goto err_mgr;
	}
	s_dnr_line_started = 1;

	bk_h264_encode_frame_config_t config = {
		.width = width,
		.height = height,
		.input_format = BK_PIXEL_FORMAT_NV12,
		.gop_frame_count = PTZ_FRAME_GOP_FRAME_COUNT,
		.input_flexa_cnt = 0, /* ISP runs in line mode; the encoder sees whole frames */
		.input_buf = (uint32_t)(uintptr_t)pt_frame_dnr_line_buffer(0), /* re-pointed per frame */
		.input_size = pt_frame_dnr_line_size(),
		.outbuf_malloc = encoder_buffer_request,
		.outbuf_malloc_args = NULL,
		.outbuf_complete = pt_3dnr_encoder_buffer_complete,
		.outbuf_complete_args = NULL,
	};

	ret = bk_h264_encode_frame_new(&s_frame_enc, &config);
	if (ret != BK_OK) {
		LOGE("frame encoder new failed: %d\r\n", ret);
		goto err_assembler;
	}
	ret = bk_h264_encode_init(s_frame_enc);
	if (ret != BK_OK) {
		LOGE("frame encoder init failed: %d\r\n", ret);
		goto err_enc_del;
	}
	ret = bk_h264_encode_open(s_frame_enc);
	if (ret != BK_OK) {
		LOGE("frame encoder open failed: %d\r\n", ret);
		goto err_enc_deinit;
	}

	/* Align rate control with the doorbell QP preset (see helper). */
	(void)pt_3dnr_apply_h264_qp_preset(s_frame_enc);

	/* Encoder debug stats every 2s (fps / frame-size counters). Useful for
	 * bring-up verification; remove for mass production to save the timer. */
	uint32_t debug_interval = 2000;
	bk_h264_encode_ioctl(s_frame_enc, BK_H264_ENCODE_IOCTL_DEBUG_START, &debug_interval);

	/* Only now can the assembler's motion gate and I-frame guard see the
	 * encoder they are meant to track. */
	pt_frame_dnr_line_encoder_set(s_frame_enc);

#if CONFIG_VIDEO_OSD
	pt_3dnr_video_osd_start();
#endif

	LOGI("ptz frame codec+bond started %ux%u\r\n", width, height);
	return BK_OK;

err_enc_deinit:
	bk_h264_encode_deinit(s_frame_enc);
err_enc_del:
	bk_h264_encode_delete(s_frame_enc);
	s_frame_enc = NULL;
err_assembler:
	pt_frame_dnr_line_stop();
	s_dnr_line_started = 0;
err_mgr:
	bk_encoded_data_manager_deinit(1);
	return BK_FAIL;
}

int pt_camera_frame_codec_bond_stop(void)
{
#if CONFIG_VIDEO_OSD
	/* The OSD timer holds s_frame_enc; it must go before the encoder does.
	 * doorbell_camera_turn_off() already does this, but the turn_on error
	 * path reaches us without it. */
	video_osd_time_off();
#endif

	/* Disarm the ISRs before the encoder goes away: the line ISR dereferences
	 * the encoder handle for the I-frame guard. */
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
