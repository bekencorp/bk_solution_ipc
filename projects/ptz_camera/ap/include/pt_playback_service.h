#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * SD 卡录像回放服务。
 *
 * 数据通路：读 MP4 → demux H264 ES（AVCC）→ 转 Annex-B → 组 frame_buffer_t
 * → ntwk_trans_video_send（VIDEO 通道）。回放不复用直播发送线程，也不接入
 * H264 Stream Hub。
 */

bk_err_t pt_playback_service_init(void);
bk_err_t pt_playback_service_deinit(void);

/*
 * 回放命令入口（分别注册到 ipc_device_control_ops_t 的 playback_* 回调）。
 * params / id 为 JSON-RPC 的 cJSON 句柄（void* 承载，避免在公共接口头引入
 * cJSON 依赖）。命令的应答与事件上报均在本模块内完成。
 */
void pt_playback_service_cmd_query_days(void *params, void *id);
void pt_playback_service_cmd_query_range(void *params, void *id);
void pt_playback_service_cmd_start(void *params, void *id);
void pt_playback_service_cmd_seek(void *params, void *id);
void pt_playback_service_cmd_set_speed(void *params, void *id);
void pt_playback_service_cmd_set_audio(void *params, void *id);
void pt_playback_service_cmd_pause(void *params, void *id);
void pt_playback_service_cmd_resume(void *params, void *id);
void pt_playback_service_cmd_stop(void *params, void *id);
void pt_playback_service_cmd_get_status(void *params, void *id);

/* 回放会话是否活跃（供 doorbell.preview.start 做直播互斥判定）。 */
bool pt_playback_service_is_active(void);

/* 格式化期间禁止新回放会话，避免停止后又被客户端重新打开。 */
void pt_playback_service_set_format_gate(bool enabled);
/* 停止回放并释放资源；等待线程退出超时返回错误，调用者不得继续操作 SD。 */
bk_err_t pt_playback_service_stop(void);

#ifdef __cplusplus
}
#endif
