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

/* Finalized segment for playback queries; duration_s is content length. */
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
/* Non-blocking snapshot for state reads: capacity values are the last
 * successfully sampled ones, never waits on fs_lock (delete/format). */
bk_err_t pt_sd_storage_get_info_cached(pt_sd_storage_info_t *info);
/* Wait synchronously for the storage task to finish formatting; the calling
 * thread must not hold the record or storage lock. */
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

/*
 * Delete finalized segments of one day (YYYYMMDD) by utc_start. Only entries of
 * that day index are considered; unknown utc_start values are ignored, so the
 * call is idempotent. Clips held by playback are skipped. The index is rewritten
 * and the day disappears from query_days() once its last clip is gone. Recording
 * is not affected; an open .part is never touched.
 */
bk_err_t pt_sd_storage_delete_clips(uint32_t day, const uint32_t *utc_list,
                                    uint32_t count, uint32_t *out_deleted);

/*
 * Whether any of the requested clips is currently held open by playback.
 * A held clip cannot be removed; the caller should reject the request with
 * BUSY and let the APP stop playback first (pause keeps the file open).
 */
bool pt_sd_storage_clips_referenced(uint32_t day, const uint32_t *utc_list,
                                    uint32_t count);

/* ---- Playback: index queries and file references ---- */

/*
 * List days (YYYYMMDD) with recordings, ascending.
 * Returns BK_ERR_NO_MEM when the result is truncated by max_days.
 */
bk_err_t pt_sd_storage_query_days(uint32_t *days, size_t max_days,
                                  size_t *out_count);

/*
 * Collect utc_start of finalized segments overlapping [begin_utc, end_utc],
 * ascending. Reads only the day indexes covered by the window (1-2 days).
 * Returns BK_ERR_NO_MEM when the result is truncated by max_count.
 */
bk_err_t pt_sd_storage_query_utc_list(uint64_t begin_utc, uint64_t end_utc,
                                      uint32_t *utc_list, size_t max_count,
                                      size_t *out_count);

/* Same as query_utc_list, plus duration and record mode per segment. */
bk_err_t pt_sd_storage_query_seg_list(uint64_t begin_utc, uint64_t end_utc,
                                      pt_sd_seg_info_t *list, size_t max_count,
                                      size_t *out_count);

/* Find a finalized segment by utc_start. Returns BK_ERR_NOT_FOUND if absent. */
bk_err_t pt_sd_storage_find_segment(uint64_t utc_start,
                                    char *path, size_t path_size,
                                    pt_record_file_mode_t *mode);

/*
 * Playback file reference: keeps a segment from being deleted by GC while
 * playback holds it. Only one reference at a time (single playback session).
 */
void pt_sd_storage_acquire_file(const char *path);
void pt_sd_storage_release_file(const char *path);

#ifdef __cplusplus
}
#endif
