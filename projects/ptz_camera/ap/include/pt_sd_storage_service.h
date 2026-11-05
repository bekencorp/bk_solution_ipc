#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PT_RECORD_ROOT_DIR "/sd0/record"
#define PT_RECORD_MAX_PATH 192U

typedef enum {
    PT_SD_STATUS_ABSENT = 0,
    PT_SD_STATUS_MOUNTING,
    PT_SD_STATUS_READY,
    PT_SD_STATUS_ERROR,
    PT_SD_STATUS_FORMATTING,
} pt_sd_status_t;

typedef enum {
    PT_SD_FORMAT_OK = 0,
    PT_SD_FORMAT_ERR_NO_CARD,
    PT_SD_FORMAT_ERR_BUSY,
    PT_SD_FORMAT_ERR_STATE,
    PT_SD_FORMAT_ERR_MKFS,
    PT_SD_FORMAT_ERR_MOUNT,
} pt_sd_format_result_t;

typedef enum {
    PT_RECORD_FILE_EVENT = 0,
    PT_RECORD_FILE_CONTINUOUS = 1,
} pt_record_file_mode_t;

typedef struct {
    pt_sd_status_t status;
    uint64_t total_kb;
    uint64_t used_kb;
    uint64_t free_kb;
    bool formatting;
    uint8_t progress;
} pt_sd_storage_info_t;

typedef void (*pt_sd_status_callback_t)(pt_sd_status_t status, void *user_data);
typedef void (*pt_sd_format_progress_cb_t)(uint8_t progress, void *user_data);

/* 回放查询返回的单段信息，duration 为内容时长（秒）。 */
typedef struct {
    uint32_t utc_start;
    uint32_t duration_s;
    pt_record_file_mode_t mode;
} pt_sd_seg_info_t;

bk_err_t pt_sd_storage_service_init(void);
bk_err_t pt_sd_storage_service_deinit(void);
pt_sd_status_t pt_sd_storage_get_status(void);
bool pt_sd_storage_is_ready(void);
bk_err_t pt_sd_storage_get_info(pt_sd_storage_info_t *info);
/* 同步等待存储任务完成格式化；调用线程不得持有录像或存储锁。 */
pt_sd_format_result_t pt_sd_storage_format_sync(
        pt_sd_format_progress_cb_t progress_cb, void *user_data);
void pt_sd_storage_register_callback(pt_sd_status_callback_t callback,
                                     void *user_data);

bk_err_t pt_sd_storage_make_record_path(pt_record_file_mode_t mode,
                                        char *part_path,
                                        size_t part_path_size,
                                        char *final_path,
                                        size_t final_path_size,
                                        uint64_t *utc_start);
bk_err_t pt_sd_storage_finalize_record(const char *part_path,
                                       const char *final_path,
                                       pt_record_file_mode_t mode,
                                       uint64_t utc_start,
                                       uint32_t duration_ms,
                                       uint32_t event_group_id);
void pt_sd_storage_abort_record(const char *part_path);
bk_err_t pt_sd_storage_ensure_record_space(void);

/* ---- SD 卡回放：索引查询与文件引用锁 ---- */

/*
 * 收集有录像的日期（YYYYMMDD 整数），升序去重。最多写入 max_days 个，
 * *out_count 返回实际写入个数（≤ max_days）；缓冲区不足被截断时返回
 * BK_ERR_NO_MEM，调用方可扩容重试。
 */
bk_err_t pt_sd_storage_query_days(uint32_t *days, size_t max_days,
                                  size_t *out_count);

/*
 * 收集与 [begin_utc, end_utc] 有交集的已 finalize 录像段 utc_start，升序。
 * 索引按天分片，只读取窗口覆盖到的日期（通常 1 天，最多 2 天）。
 * 写入 utc_list 最多 max_count 个，*out_count 返回实际写入个数；缓冲区
 * 不足被截断时返回 BK_ERR_NO_MEM，调用方可扩容重试。
 */
bk_err_t pt_sd_storage_query_utc_list(uint64_t begin_utc, uint64_t end_utc,
                                      uint32_t *utc_list, size_t max_count,
                                      size_t *out_count);

/*
 * 同 pt_sd_storage_query_utc_list，但同时返回每段内容时长与录像模式。
 * 用于回放时间轴一次性拿到 utc_start/duration/mode 三元组。
 */
bk_err_t pt_sd_storage_query_seg_list(uint64_t begin_utc, uint64_t end_utc,
                                      pt_sd_seg_info_t *list, size_t max_count,
                                      size_t *out_count);

/*
 * 按 utc_start 精确定位一个已 finalize 段，返回其完整路径与 mode。
 * 未找到返回 BK_ERR_NOT_FOUND。
 */
bk_err_t pt_sd_storage_find_segment(uint64_t utc_start,
                                    char *path, size_t path_size,
                                    pt_record_file_mode_t *mode);

/*
 * 文件引用锁：回放打开某段期间持有，避免其被空间回收（GC）删除。
 * 同一时刻仅支持一个被引用文件（回放为单会话）。
 */
void pt_sd_storage_acquire_file(const char *path);
void pt_sd_storage_release_file(const char *path);

#ifdef __cplusplus
}
#endif
