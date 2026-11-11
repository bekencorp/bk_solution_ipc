#include "pt_sd_storage_service.h"
#include "pt_state_store.h"

#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <components/log.h>
#include <driver/aon_rtc.h>
#include <driver/gpio.h>
#include <driver/sd_card.h>
#include <os/mem.h>
#include <os/os.h>

#include "bk_partition.h"
#include "bk_posix.h"

#if CONFIG_SDCARD_BUSWIDTH_4LINE
#error "GPIO5 card-detect conflicts with SDIO0 4-line DATA1"
#endif

#define TAG "pt_sd"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define PT_SD_CD_GPIO                    GPIO_5
#define PT_SD_DEBOUNCE_MS                50U
#define PT_SD_TASK_STACK                 6144U
#define PT_SD_MOUNT_RETRIES              3U
#define PT_SD_MOUNT_RETRY_MS             200U
#define PT_RTC_MIN_VALID_EPOCH           1704067200LL
#define PT_RECORD_INDEX_NAME             "index.dat"
#define PT_RECORD_INDEX_TMP_NAME         "index.tmp"
/* Index version header; a mismatch means corrupted and that day is rebuilt. */
#define PT_RECORD_INDEX_HEADER           "#ptrec1"
/* Max files per day index rebuild (limits PSRAM usage). */
#define PT_SD_DAY_FILE_MAX               1024U
/* Max affected days rewritten in one GC batch. */
#define PT_SD_GC_DAY_MAX                 8U
#define PT_RECORD_NAME_MAX               40U
#define PT_RECORD_SEGMENT_RESERVE_BYTES  (170ULL * 1024ULL * 1024ULL)

typedef struct {
    beken_semaphore_t done_sem;
    pt_sd_format_result_t result;
    pt_sd_format_progress_cb_t progress_cb;
    void *user_data;
} pt_sd_format_request_t;

typedef struct {
    bool initialized;
    volatile bool running;
    bool irq_registered;
    beken_thread_t thread;
    beken_semaphore_t event_sem;
    beken_semaphore_t exit_sem;
    beken_mutex_t lock;
    beken_mutex_t fs_lock;
    volatile pt_sd_status_t status;
    pt_sd_status_callback_t callback;
    void *callback_user_data;
    volatile bool format_busy;
    volatile uint8_t format_progress;
    pt_sd_format_request_t *format_request;
    /* Playback reference lock: path of the file opened by playback (protected
     * by fs_lock); GC must not delete it. */
    char ref_path[PT_RECORD_MAX_PATH];
    /* Day with a validated index (YYYYMMDD, 0 = unknown). */
    uint32_t index_valid_day;
} pt_sd_storage_ctx_t;

static pt_sd_storage_ctx_t s_storage;

static bool pt_sd_name_has_suffix(const char *name, const char *suffix)
{
    size_t name_len;
    size_t suffix_len;

    if (name == NULL || suffix == NULL) {
        return false;
    }
    name_len = strlen(name);
    suffix_len = strlen(suffix);
    return name_len >= suffix_len &&
           strcmp(name + name_len - suffix_len, suffix) == 0;
}

static uint8_t pt_sd_present_cb(void)
{
    return bk_gpio_get_input(PT_SD_CD_GPIO) ? 0U : 1U;
}

/*
 * Record file name: <YYYYMMDDHHMMSS>_<cont|evt>_<NNNNN>.mp4 (second precision).
 * The name time equals utc_start (wall clock, same as gmtime_r output).
 * Only locally named files are accepted; parse failure returns false.
 */
static bool pt_sd_parse_record_name(const char *name, uint64_t *utc_start,
                                    pt_record_file_mode_t *mode)
{
    static const int widths[6] = {4, 2, 2, 2, 2, 2};
    struct tm tm = {0};
    time_t sec;
    int field[6];
    int pos = 0;
    int k;
    int i;

    if (name == NULL || utc_start == NULL || mode == NULL) {
        return false;
    }
    for (k = 0; k < 6; k++) {
        int value = 0;

        for (i = 0; i < widths[k]; i++) {
            char c = name[pos + i];

            if (c < '0' || c > '9') {
                return false;
            }
            value = value * 10 + (c - '0');
        }
        field[k] = value;
        pos += widths[k];
    }
    if (name[pos] != '_') {
        return false;
    }
    pos++;
    if (strncmp(name + pos, "cont_", 5) == 0) {
        *mode = PT_RECORD_FILE_CONTINUOUS;
    } else if (strncmp(name + pos, "evt_", 4) == 0) {
        *mode = PT_RECORD_FILE_EVENT;
    } else {
        return false;
    }
    if (field[1] < 1 || field[1] > 12 || field[2] < 1 || field[2] > 31 ||
        field[3] > 23 || field[4] > 59 || field[5] > 60) {
        return false;
    }

    tm.tm_year = field[0] - 1900;
    tm.tm_mon = field[1] - 1;
    tm.tm_mday = field[2];
    tm.tm_hour = field[3];
    tm.tm_min = field[4];
    tm.tm_sec = field[5];
    tm.tm_isdst = 0;
    /* No TZ configured: mktime and gmtime_r are inverses (no offset). */
    sec = mktime(&tm);
    if (sec == (time_t)-1) {
        return false;
    }
    *utc_start = (uint64_t)sec;
    return true;
}

static uint32_t pt_sd_utc_to_day(uint64_t utc_start)
{
    time_t sec = (time_t)utc_start;
    struct tm tm = {0};

    if (gmtime_r(&sec, &tm) == NULL) {
        return 0U;
    }
    return (uint32_t)(tm.tm_year + 1900) * 10000U +
           (uint32_t)(tm.tm_mon + 1) * 100U + (uint32_t)tm.tm_mday;
}

static int pt_sd_u32_cmp(const void *a, const void *b)
{
    uint32_t x = *(const uint32_t *)a;
    uint32_t y = *(const uint32_t *)b;

    return (x < y) ? -1 : ((x > y) ? 1 : 0);
}

static int pt_sd_seg_cmp(const void *a, const void *b)
{
    const pt_sd_seg_info_t *x = (const pt_sd_seg_info_t *)a;
    const pt_sd_seg_info_t *y = (const pt_sd_seg_info_t *)b;

    return (x->utc_start < y->utc_start) ? -1 :
           ((x->utc_start > y->utc_start) ? 1 : 0);
}

typedef struct {
    int fd;
    char buf[512];
    size_t len;
    size_t pos;
} pt_sd_line_reader_t;

/* Read line by line; drop a trailing line without '\n' (partial append). */
static bool pt_sd_line_next(pt_sd_line_reader_t *r, char *out, size_t out_size)
{
    size_t o = 0U;

    if (out_size == 0U) {
        return false;
    }
    for (;;) {
        if (r->pos >= r->len) {
            int n = read(r->fd, r->buf, sizeof(r->buf));

            if (n <= 0) {
                return false;
            }
            r->len = (size_t)n;
            r->pos = 0U;
        }
        while (r->pos < r->len) {
            char c = r->buf[r->pos++];

            if (c == '\n') {
                out[o] = '\0';
                return true;
            }
            if (c == '\r') {
                continue;
            }
            if (o + 1U < out_size) {
                out[o++] = c;
            }
        }
    }
}

/* ---------------- Per-day index ---------------- */

/*
 * Index is split per day: <record>/<YYYYMMDD>/index.dat. The first line is the
 * version header, each following line is:
 *   utc_start,mode,duration_ms,event_group_id,file_size,basename
 * Only basenames are stored; full paths are built from the day directory.
 * A query reads only the covered day indexes (1-2 days), never the whole card.
 */
typedef struct {
    uint64_t utc_start;
    uint32_t mode;
    uint32_t duration_ms;
    uint32_t event_group_id;
    uint64_t file_size;
    char name[PT_RECORD_NAME_MAX];
} pt_sd_index_entry_t;

typedef bool (*pt_sd_index_entry_cb_t)(const pt_sd_index_entry_t *entry,
                                       void *user_data);

static bool pt_sd_day_is_valid(uint32_t day)
{
    return day >= 19700101U && day <= 99991231U;
}

static bool pt_sd_parse_day_name(const char *name, uint32_t *day)
{
    uint32_t value = 0U;
    int i;

    if (name == NULL || day == NULL || strlen(name) != 8U) {
        return false;
    }
    for (i = 0; i < 8; i++) {
        if (name[i] < '0' || name[i] > '9') {
            return false;
        }
        value = value * 10U + (uint32_t)(name[i] - '0');
    }
    if (!pt_sd_day_is_valid(value)) {
        return false;
    }
    *day = value;
    return true;
}

static bool pt_sd_day_dir_path(uint32_t day, char *buf, size_t size)
{
    int len;

    if (!pt_sd_day_is_valid(day)) {
        return false;
    }
    len = snprintf(buf, size, "%s/%08u", PT_RECORD_ROOT_DIR,
                   (unsigned int)day);
    return len > 0 && (size_t)len < size;
}

static bool pt_sd_day_file_path(uint32_t day, const char *file,
                                char *buf, size_t size)
{
    char dir[PT_RECORD_MAX_PATH];
    int len;

    if (file == NULL || !pt_sd_day_dir_path(day, dir, sizeof(dir))) {
        return false;
    }
    len = snprintf(buf, size, "%s/%s", dir, file);
    return len > 0 && (size_t)len < size;
}

/* Validate the version header only, for a quick per-day check. */
static bool pt_sd_index_header_ok(uint32_t day)
{
    pt_sd_line_reader_t r = {0};
    char path[PT_RECORD_MAX_PATH];
    char line[32];
    bool ok = false;

    if (!pt_sd_day_file_path(day, PT_RECORD_INDEX_NAME, path, sizeof(path))) {
        return false;
    }
    r.fd = open(path, O_RDONLY);
    if (r.fd < 0) {
        return false;
    }
    if (pt_sd_line_next(&r, line, sizeof(line)) &&
        strcmp(line, PT_RECORD_INDEX_HEADER) == 0) {
        ok = true;
    }
    close(r.fd);
    return ok;
}

/*
 * Walk one day index (caller holds fs_lock). Returns false if the index is
 * missing or the header mismatches; the caller should rebuild that day.
 */
static bool pt_sd_index_read_day(uint32_t day, pt_sd_index_entry_cb_t cb,
                                 void *user_data)
{
    pt_sd_line_reader_t r = {0};
    char path[PT_RECORD_MAX_PATH];
    char line[320];
    bool header_ok = false;

    if (!pt_sd_day_file_path(day, PT_RECORD_INDEX_NAME, path, sizeof(path))) {
        return false;
    }
    r.fd = open(path, O_RDONLY);
    if (r.fd < 0) {
        return false;
    }
    if (pt_sd_line_next(&r, line, sizeof(line)) &&
        strcmp(line, PT_RECORD_INDEX_HEADER) == 0) {
        header_ok = true;
    }
    while (header_ok && pt_sd_line_next(&r, line, sizeof(line))) {
        pt_sd_index_entry_t entry = {0};
        char *p = line;

        entry.utc_start = strtoull(p, &p, 10);
        if (*p != ',') {
            continue;
        }
        p++;
        entry.mode = (uint32_t)strtoul(p, &p, 10);
        if (*p != ',') {
            continue;
        }
        p++;
        entry.duration_ms = (uint32_t)strtoul(p, &p, 10);
        if (*p != ',') {
            continue;
        }
        p++;
        entry.event_group_id = (uint32_t)strtoul(p, &p, 10);
        if (*p != ',') {
            continue;
        }
        p++;
        entry.file_size = strtoull(p, &p, 10);
        if (*p != ',') {
            continue;
        }
        p++;
        if (p[0] == '\0' || strlen(p) >= sizeof(entry.name) ||
            strchr(p, '/') != NULL) {
            continue;
        }
        snprintf(entry.name, sizeof(entry.name), "%s", p);
        if (entry.utc_start == 0U ||
            pt_sd_utc_to_day(entry.utc_start) != day) {
            continue;
        }
        if (cb != NULL && !cb(&entry, user_data)) {
            break;
        }
    }
    close(r.fd);
    return header_ok;
}

static size_t pt_sd_entry_format(char *line, size_t size,
                                 const pt_sd_index_entry_t *entry)
{
    int len = snprintf(line, size, "%llu,%u,%u,%u,%llu,%s\n",
                       (unsigned long long)entry->utc_start,
                       (unsigned int)entry->mode,
                       (unsigned int)entry->duration_ms,
                       (unsigned int)entry->event_group_id,
                       (unsigned long long)entry->file_size,
                       entry->name);

    return (len > 0 && (size_t)len < size) ? (size_t)len : 0U;
}

typedef struct {
    uint32_t *list;
    size_t max;
    size_t stored;
    size_t total;
    uint64_t begin_ms;
    uint64_t end_ms;
} pt_sd_utc_ctx_t;

typedef struct {
    pt_sd_seg_info_t *list;
    size_t max;
    size_t stored;
    size_t total;
    uint64_t begin_ms;
    uint64_t end_ms;
} pt_sd_seg_ctx_t;

/* Overlap test: [utc, utc+duration) intersects [begin, end]. A zero duration
 * (unknown) is treated as a single point. */
static bool pt_sd_collect_utc_cb(const pt_sd_index_entry_t *entry,
                                 void *user_data)
{
    pt_sd_utc_ctx_t *ctx = (pt_sd_utc_ctx_t *)user_data;
    uint64_t seg_begin = entry->utc_start * 1000ULL;
    uint64_t seg_end = seg_begin + entry->duration_ms;

    if (seg_begin > ctx->end_ms || seg_end < ctx->begin_ms) {
        return true;
    }
    ctx->total++;
    if (ctx->stored < ctx->max) {
        ctx->list[ctx->stored++] = (uint32_t)entry->utc_start;
    }
    return true;
}

static bool pt_sd_collect_seg_cb(const pt_sd_index_entry_t *entry,
                                 void *user_data)
{
    pt_sd_seg_ctx_t *ctx = (pt_sd_seg_ctx_t *)user_data;
    uint64_t seg_begin = entry->utc_start * 1000ULL;
    uint64_t seg_end = seg_begin + entry->duration_ms;

    if (seg_begin > ctx->end_ms || seg_end < ctx->begin_ms) {
        return true;
    }
    ctx->total++;
    if (ctx->stored < ctx->max) {
        pt_sd_seg_info_t *out = &ctx->list[ctx->stored++];

        out->utc_start = (uint32_t)entry->utc_start;
        out->duration_s = (uint32_t)(entry->duration_ms / 1000U);
        out->mode = (pt_record_file_mode_t)entry->mode;
    }
    return true;
}

typedef struct {
    uint64_t target;
    pt_sd_index_entry_t entry;
    bool found;
} pt_sd_find_ctx_t;

static bool pt_sd_find_seg_cb(const pt_sd_index_entry_t *entry,
                              void *user_data)
{
    pt_sd_find_ctx_t *ctx = (pt_sd_find_ctx_t *)user_data;

    if (entry->utc_start != ctx->target) {
        return true;
    }
    ctx->entry = *entry;
    ctx->found = true;
    return false;
}


static void pt_sd_publish_status(pt_sd_status_t status)
{
    pt_sd_status_callback_t callback;
    void *user_data;

    if (rtos_lock_mutex(&s_storage.lock) != BK_OK) {
        s_storage.status = status;
        pt_state_store_notify_field("storage.status");
        return;
    }
    s_storage.status = status;
    callback = s_storage.callback;
    user_data = s_storage.callback_user_data;
    (void)rtos_unlock_mutex(&s_storage.lock);
    if (callback != NULL) {
        callback(status, user_data);
    }
    pt_state_store_notify_field("storage.status");
}

static void pt_sd_refresh_info_cache(void)
{
    pt_sd_storage_info_t info;

    (void)pt_sd_storage_get_info(&info);
}

static bk_err_t pt_sd_mkdir_if_needed(const char *path)
{
    struct stat st = {0};

    if (stat(path, &st) == BK_OK) {
        return S_ISDIR(st.st_mode) ? BK_OK : BK_FAIL;
    }
    return mkdir(path, 0) == BK_OK ? BK_OK : BK_FAIL;
}

static bk_err_t pt_sd_mount(void)
{
    struct bk_fatfs_partition partition = {0};
    uint32_t attempt;
    bk_err_t ret;

    partition.part_type = FATFS_DEVICE;
    partition.part_dev.device_name = FATFS_DEV_SDCARD;
    partition.mount_path = VFS_SD_0_PATITION_0;

    for (attempt = 0U; attempt < PT_SD_MOUNT_RETRIES; attempt++) {
        if (!pt_sd_present_cb()) {
            LOGW("mount: card removed before attempt %u\n",
                 (unsigned int)attempt);
            return BK_ERR_NOT_FOUND;
        }
        ret = mount("SOURCE_NONE", partition.mount_path,
                    FS_TYPE_FATFS, 0, &partition);
        if (ret == BK_OK) {
            ret = pt_sd_mkdir_if_needed(PT_RECORD_ROOT_DIR);
            if (ret == BK_OK) {
                LOGI("mount ok: %s attempt=%u\n", partition.mount_path,
                     (unsigned int)attempt);
                return BK_OK;
            }
            LOGE("mount ok but mkdir %s failed ret=%d\n",
                 PT_RECORD_ROOT_DIR, (int)ret);
            return BK_FAIL;
        }
        LOGE("mount attempt %u failed ret=%d\n",
             (unsigned int)attempt, (int)ret);
        rtos_delay_milliseconds(PT_SD_MOUNT_RETRY_MS);
    }
    LOGE("mount failed after %u attempts\n", (unsigned int)PT_SD_MOUNT_RETRIES);
    return BK_FAIL;
}

static void pt_sd_arm_next_edge(void)
{
    bool present = pt_sd_present_cb() != 0U;

    (void)bk_gpio_disable_interrupt(PT_SD_CD_GPIO);
    (void)bk_gpio_clear_interrupt(PT_SD_CD_GPIO);
    (void)bk_gpio_set_interrupt_type(
        PT_SD_CD_GPIO,
        present ? GPIO_INT_TYPE_RISING_EDGE : GPIO_INT_TYPE_FALLING_EDGE);
    (void)bk_gpio_enable_interrupt(PT_SD_CD_GPIO);
}

static void pt_sd_gpio_isr(gpio_id_t gpio_id)
{
    (void)gpio_id;
    (void)bk_gpio_disable_interrupt(PT_SD_CD_GPIO);
    (void)bk_gpio_clear_interrupt(PT_SD_CD_GPIO);
    if (s_storage.running && s_storage.event_sem != NULL) {
        (void)rtos_set_semaphore(&s_storage.event_sem);
    }
}

static bk_err_t pt_sd_write_all(int fd, const void *data, size_t size)
{
    const uint8_t *bytes = (const uint8_t *)data;
    size_t written = 0U;

    while (written < size) {
        int ret = write(fd, bytes + written, size - written);
        if (ret <= 0) {
            return BK_FAIL;
        }
        written += (size_t)ret;
    }
    return BK_OK;
}

/*
 * Lock for file/index operations: serializes the record thread and the storage
 * task (index updates, dir scans, GC, mount/unmount).
 */
static void pt_sd_fs_lock(void)
{
    (void)rtos_lock_mutex(&s_storage.fs_lock);
}

static void pt_sd_fs_unlock(void)
{
    (void)rtos_unlock_mutex(&s_storage.fs_lock);
}

/*
 * Append one index entry. Write the header first if the index file is missing.
 * Caller must hold fs_lock.
 */
static bk_err_t pt_sd_index_append(uint32_t day,
                                   const pt_sd_index_entry_t *entry)
{
    char path[PT_RECORD_MAX_PATH];
    char line[320];
    struct stat st = {0};
    bool need_header;
    size_t len;
    int fd;

    if (entry == NULL ||
        !pt_sd_day_file_path(day, PT_RECORD_INDEX_NAME, path, sizeof(path))) {
        return BK_ERR_PARAM;
    }
    need_header = (stat(path, &st) != BK_OK || st.st_size == 0);
    fd = open(path, O_WRONLY | O_CREAT | O_APPEND);
    if (fd < 0) {
        LOGE("index append: open %s failed fd=%d\n", path, fd);
        return BK_FAIL;
    }
    if (need_header) {
        len = (size_t)snprintf(line, sizeof(line), "%s\n",
                               PT_RECORD_INDEX_HEADER);
        if (pt_sd_write_all(fd, line, len) != BK_OK) {
            close(fd);
            return BK_FAIL;
        }
    }
    len = pt_sd_entry_format(line, sizeof(line), entry);
    if (len == 0U || pt_sd_write_all(fd, line, len) != BK_OK) {
        LOGE("index append: write entry failed\n");
        close(fd);
        return BK_FAIL;
    }
    (void)fsync(fd);
    close(fd);
    LOGI("index append ok: day=%u utc=%llu dur=%u name=%s\n",
         (unsigned int)day, (unsigned long long)entry->utc_start,
         (unsigned int)entry->duration_ms, entry->name);
    return BK_OK;
}

/* Remove only .part/.tmp under one day directory, no full scan. */
static void pt_sd_cleanup_day_parts(uint32_t day)
{
    char dir_path[PT_RECORD_MAX_PATH];
    struct dirent *entry;
    DIR *dir;
    char path[PT_RECORD_MAX_PATH];
    struct stat st;

    if (!pt_sd_day_dir_path(day, dir_path, sizeof(dir_path))) {
        return;
    }
    dir = opendir(dir_path);
    if (dir == NULL) {
        return;
    }
    while ((entry = readdir(dir)) != NULL) {
        if (!pt_sd_name_has_suffix(entry->d_name, ".part") &&
            !pt_sd_name_has_suffix(entry->d_name, ".tmp")) {
            continue;
        }
        if (snprintf(path, sizeof(path), "%s/%s", dir_path, entry->d_name) >=
                (int)sizeof(path) ||
            stat(path, &st) != BK_OK || S_ISDIR(st.st_mode)) {
            continue;
        }
        (void)unlink(path);
    }
    closedir(dir);
}

typedef struct {
    char name[PT_RECORD_NAME_MAX];
    uint64_t utc_start;
    uint64_t file_size;
    uint32_t mode;
    bool kept;
} pt_sd_day_file_t;

typedef struct {
    int fd;
    pt_sd_day_file_t *files;
    size_t count;
    size_t written;
    bool write_error;
} pt_sd_rebuild_ctx_t;

static int pt_sd_day_file_cmp(const void *a, const void *b)
{
    const pt_sd_day_file_t *x = (const pt_sd_day_file_t *)a;
    const pt_sd_day_file_t *y = (const pt_sd_day_file_t *)b;

    if (x->utc_start != y->utc_start) {
        return (x->utc_start < y->utc_start) ? -1 : 1;
    }
    return strcmp(x->name, y->name);
}

/* Merge the old index: keep entries whose file still exists, with metadata. */
static bool pt_sd_rebuild_merge_cb(const pt_sd_index_entry_t *entry,
                                   void *user_data)
{
    pt_sd_rebuild_ctx_t *ctx = (pt_sd_rebuild_ctx_t *)user_data;
    pt_sd_index_entry_t out;
    char line[320];
    size_t len;
    size_t i;

    for (i = 0U; i < ctx->count; i++) {
        pt_sd_day_file_t *file = &ctx->files[i];

        if (strcmp(file->name, entry->name) != 0) {
            continue;
        }
        if (file->kept) {
            return true;            /* Drop duplicate entries. */
        }
        file->kept = true;
        out = *entry;
        out.file_size = file->file_size;
        len = pt_sd_entry_format(line, sizeof(line), &out);
        if (len == 0U || pt_sd_write_all(ctx->fd, line, len) != BK_OK) {
            ctx->write_error = true;
            return false;
        }
        ctx->written++;
        return true;
    }
    return true;                    /* File gone: drop this entry. */
}

/*
 * Rebuild one day index: keep metadata of surviving entries and add files not
 * yet indexed (unknown duration recorded as 0). Caller must hold fs_lock.
 * skip_name is excluded; the caller (finalize) appends it afterwards.
 */
static bk_err_t pt_sd_rebuild_day(uint32_t day, const char *skip_name)
{
    char day_dir[PT_RECORD_MAX_PATH];
    char tmp_path[PT_RECORD_MAX_PATH];
    char index_path[PT_RECORD_MAX_PATH];
    pt_sd_rebuild_ctx_t ctx = {0};
    pt_sd_day_file_t *files;
    struct dirent *entry;
    DIR *dir;
    char line[320];
    size_t len;
    int fd = -1;
    size_t i;

    if (!pt_sd_day_dir_path(day, day_dir, sizeof(day_dir)) ||
        !pt_sd_day_file_path(day, PT_RECORD_INDEX_TMP_NAME, tmp_path,
                             sizeof(tmp_path)) ||
        !pt_sd_day_file_path(day, PT_RECORD_INDEX_NAME, index_path,
                             sizeof(index_path))) {
        return BK_ERR_PARAM;
    }
    dir = opendir(day_dir);
    if (dir == NULL) {
        return BK_ERR_NOT_FOUND;
    }
    files = (pt_sd_day_file_t *)psram_malloc(PT_SD_DAY_FILE_MAX *
                                             sizeof(*files));
    if (files == NULL) {
        closedir(dir);
        LOGE("rebuild day %u: no mem\n", (unsigned int)day);
        return BK_ERR_NO_MEM;
    }
    os_memset(files, 0, PT_SD_DAY_FILE_MAX * sizeof(*files));
    while ((entry = readdir(dir)) != NULL &&
           ctx.count < PT_SD_DAY_FILE_MAX) {
        pt_sd_day_file_t *file;
        struct stat st;
        char path[PT_RECORD_MAX_PATH];
        uint64_t utc_start;
        pt_record_file_mode_t mode;

        if (!pt_sd_name_has_suffix(entry->d_name, ".mp4") ||
            !pt_sd_parse_record_name(entry->d_name, &utc_start, &mode)) {
            continue;
        }
        if (snprintf(path, sizeof(path), "%s/%s", day_dir, entry->d_name) >=
                (int)sizeof(path) ||
            stat(path, &st) != BK_OK) {
            continue;
        }
        file = &files[ctx.count++];
        snprintf(file->name, sizeof(file->name), "%s", entry->d_name);
        file->utc_start = utc_start;
        file->file_size = (uint64_t)st.st_size;
        file->mode = (uint32_t)mode;
        file->kept = (skip_name != NULL &&
                      strcmp(skip_name, entry->d_name) == 0);
    }
    closedir(dir);
    if (ctx.count > 1U) {
        qsort(files, ctx.count, sizeof(*files), pt_sd_day_file_cmp);
    }

    fd = open(tmp_path, O_WRONLY | O_CREAT | O_TRUNC);
    if (fd < 0) {
        psram_free(files);
        return BK_FAIL;
    }
    len = (size_t)snprintf(line, sizeof(line), "%s\n",
                           PT_RECORD_INDEX_HEADER);
    if (pt_sd_write_all(fd, line, len) != BK_OK) {
        goto fail;
    }
    ctx.fd = fd;
    ctx.files = files;
    (void)pt_sd_index_read_day(day, pt_sd_rebuild_merge_cb, &ctx);
    if (ctx.write_error) {
        goto fail;
    }
    for (i = 0U; i < ctx.count; i++) {
        pt_sd_index_entry_t out = {0};

        if (files[i].kept) {
            continue;
        }
        out.utc_start = files[i].utc_start;
        out.mode = files[i].mode;
        out.file_size = files[i].file_size;
        snprintf(out.name, sizeof(out.name), "%s", files[i].name);
        len = pt_sd_entry_format(line, sizeof(line), &out);
        if (len == 0U || pt_sd_write_all(fd, line, len) != BK_OK) {
            goto fail;
        }
        ctx.written++;
    }
    (void)fsync(fd);
    close(fd);
    fd = -1;
    /* FatFS rename cannot overwrite here: remove the old index first. */
    (void)unlink(index_path);
    if (ctx.written == 0U) {
        (void)unlink(tmp_path);
    } else if (rename(tmp_path, index_path) != BK_OK) {
        LOGE("rebuild day %u: rename failed\n", (unsigned int)day);
        (void)unlink(tmp_path);
        psram_free(files);
        return BK_FAIL;
    }
    if (s_storage.index_valid_day == day) {
        s_storage.index_valid_day = 0U;     /* Revalidate on next finalize. */
    }
    LOGI("rebuild day %u: %u entries\n", (unsigned int)day,
         (unsigned int)ctx.written);
    psram_free(files);
    return BK_OK;

fail:
    if (fd >= 0) {
        close(fd);
    }
    (void)unlink(tmp_path);
    psram_free(files);
    LOGW("rebuild day %u failed\n", (unsigned int)day);
    return BK_FAIL;
}

/*
 * Ensure one day index is usable: rebuild that day only if missing or the
 * header mismatches. See pt_sd_rebuild_day for skip_name.
 */
static bool pt_sd_index_ensure_day(uint32_t day, const char *skip_name)
{
    if (day == 0U) {
        return false;
    }
    if (pt_sd_index_header_ok(day)) {
        return true;
    }
    if (pt_sd_rebuild_day(day, skip_name) != BK_OK) {
        return false;
    }
    return pt_sd_index_header_ok(day);
}

static bool pt_sd_find_oldest_mp4(char *oldest, size_t oldest_size,
                                  uint32_t *oldest_day)
{
    DIR *root = opendir(PT_RECORD_ROOT_DIR);
    struct dirent *day;
    char day_path[PT_RECORD_MAX_PATH];
    char file_path[PT_RECORD_MAX_PATH];
    bool found = false;

    if (root == NULL) {
        return false;
    }
    while ((day = readdir(root)) != NULL) {
        DIR *dir;
        struct dirent *entry;
        struct stat st;
        uint32_t day_id;

        if (!pt_sd_parse_day_name(day->d_name, &day_id)) {
            continue;
        }
        if (snprintf(day_path, sizeof(day_path), "%s/%s",
                     PT_RECORD_ROOT_DIR, day->d_name) >=
            (int)sizeof(day_path) ||
            stat(day_path, &st) != BK_OK || !S_ISDIR(st.st_mode)) {
            continue;
        }
        dir = opendir(day_path);
        if (dir == NULL) {
            continue;
        }
        while ((entry = readdir(dir)) != NULL) {
            if (!pt_sd_name_has_suffix(entry->d_name, ".mp4") ||
                snprintf(file_path, sizeof(file_path), "%s/%s",
                         day_path, entry->d_name) >=
                    (int)sizeof(file_path)) {
                continue;
            }
            /* Skip files referenced by playback (file reference lock). */
            if (s_storage.ref_path[0] != '\0' &&
                strcmp(file_path, s_storage.ref_path) == 0) {
                continue;
            }
            if (!found || strcmp(file_path, oldest) < 0) {
                snprintf(oldest, oldest_size, "%s", file_path);
                if (oldest_day != NULL) {
                    *oldest_day = day_id;
                }
                found = true;
            }
        }
        closedir(dir);
    }
    closedir(root);
    return found;
}

/* Max event segments per day; oldest are pruned first. Continuous mode is not counted. */
#define PT_SD_EVENT_MAX_PER_DAY   500U

typedef struct {
    char name[PT_RECORD_NAME_MAX];
    uint32_t utc_start;
} pt_sd_prune_entry_t;

typedef struct {
    pt_sd_prune_entry_t *list;
    size_t cap;
    size_t count;
} pt_sd_prune_ctx_t;

static bool pt_sd_prune_count_cb(const pt_sd_index_entry_t *entry,
                                 void *user_data)
{
    size_t *total = (size_t *)user_data;

    if (entry->mode == (uint32_t)PT_RECORD_FILE_EVENT) {
        (*total)++;
    }
    return true;
}

static bool pt_sd_prune_collect_cb(const pt_sd_index_entry_t *entry,
                                   void *user_data)
{
    pt_sd_prune_ctx_t *ctx = (pt_sd_prune_ctx_t *)user_data;

    if (entry->mode != (uint32_t)PT_RECORD_FILE_EVENT) {
        return true;
    }
    if (ctx->count < ctx->cap) {
        pt_sd_prune_entry_t *out = &ctx->list[ctx->count++];

        out->utc_start = (uint32_t)entry->utc_start;
        snprintf(out->name, sizeof(out->name), "%s", entry->name);
    }
    return true;
}

static int pt_sd_prune_cmp(const void *a, const void *b)
{
    const pt_sd_prune_entry_t *x = (const pt_sd_prune_entry_t *)a;
    const pt_sd_prune_entry_t *y = (const pt_sd_prune_entry_t *)b;

    return (x->utc_start < y->utc_start) ? -1 :
           ((x->utc_start > y->utc_start) ? 1 : 0);
}

/* Prune the oldest event segments when a day exceeds the limit, then rewrite
 * that day index. Caller must hold fs_lock. */
static void pt_sd_prune_events_locked(uint32_t day)
{
    pt_sd_prune_ctx_t ctx = {0};
    char path[PT_RECORD_MAX_PATH];
    size_t total = 0U;
    size_t excess;
    size_t i;

    (void)pt_sd_index_read_day(day, pt_sd_prune_count_cb, &total);
    if (total <= PT_SD_EVENT_MAX_PER_DAY) {
        return;
    }
    ctx.cap = total;
    ctx.list = (pt_sd_prune_entry_t *)psram_malloc(total * sizeof(*ctx.list));
    if (ctx.list == NULL) {
        LOGE("prune day %u: no mem (%u segs)\n",
             (unsigned int)day, (unsigned int)total);
        return;
    }
    (void)pt_sd_index_read_day(day, pt_sd_prune_collect_cb, &ctx);
    if (ctx.count == 0U) {
        psram_free(ctx.list);
        return;
    }
    qsort(ctx.list, ctx.count, sizeof(*ctx.list), pt_sd_prune_cmp);
    excess = total - PT_SD_EVENT_MAX_PER_DAY;
    if (excess > ctx.count) {
        excess = ctx.count;
    }
    LOGI("prune day %u: %u event segs, drop %u oldest\n",
         (unsigned int)day, (unsigned int)total, (unsigned int)excess);
    for (i = 0U; i < excess; i++) {
        if (!pt_sd_day_file_path(day, ctx.list[i].name, path, sizeof(path))) {
            continue;
        }
        (void)unlink(path);
    }
    psram_free(ctx.list);
    (void)pt_sd_rebuild_day(day, NULL);
}

/* Rewrite indexes of affected days in one batch instead of per file. */
static void pt_sd_gc_flush_days(uint32_t *days, size_t *count)
{
    size_t i;

    for (i = 0U; i < *count; i++) {
        (void)pt_sd_rebuild_day(days[i], NULL);
    }
    *count = 0U;
}

bk_err_t pt_sd_storage_ensure_record_space(void)
{
    struct statfs fs = {0};
    uint64_t total;
    uint64_t available;
    uint64_t required;
    char oldest[PT_RECORD_MAX_PATH];
    uint32_t affected[PT_SD_GC_DAY_MAX];
    size_t affected_count = 0U;
    bk_err_t ret = BK_OK;

    if (!pt_sd_storage_is_ready()) {
        return BK_ERR_STATE;
    }
    pt_sd_fs_lock();
    for (;;) {
        uint32_t day_id = 0U;
        size_t i;

        if (statfs(VFS_SD_0_PATITION_0, &fs) != BK_OK) {
            ret = BK_FAIL;
            break;
        }
        total = (uint64_t)fs.f_blocks * fs.f_bsize;
        available = (uint64_t)fs.f_bavail * fs.f_bsize;
        required = total / 10ULL + PT_RECORD_SEGMENT_RESERVE_BYTES;
        if (available >= required) {
            break;
        }
        os_memset(oldest, 0, sizeof(oldest));
        if (!pt_sd_find_oldest_mp4(oldest, sizeof(oldest), &day_id)) {
            LOGE("insufficient space and no finalized file to delete\n");
            ret = BK_ERR_NO_MEM;
            break;
        }
        LOGW("remove oldest record: %s\n", oldest);
        if (unlink(oldest) != BK_OK) {
            ret = BK_FAIL;
            break;
        }
        for (i = 0U; i < affected_count; i++) {
            if (affected[i] == day_id) {
                break;
            }
        }
        if (i == affected_count && day_id != 0U) {
            if (affected_count == PT_SD_GC_DAY_MAX) {
                pt_sd_gc_flush_days(affected, &affected_count);
            }
            affected[affected_count++] = day_id;
        }
    }
    pt_sd_gc_flush_days(affected, &affected_count);
    pt_sd_fs_unlock();
    return ret;
}

static uint32_t pt_sd_next_sequence(const char *day_dir,
                                    const char *mode_name)
{
    DIR *dir = opendir(day_dir);
    struct dirent *entry;
    uint32_t max_sequence = 0U;

    if (dir == NULL) {
        return 1U;
    }
    while ((entry = readdir(dir)) != NULL) {
        const char *last;
        uint32_t value;

        if (strstr(entry->d_name, mode_name) == NULL ||
            (!pt_sd_name_has_suffix(entry->d_name, ".mp4") &&
             !pt_sd_name_has_suffix(entry->d_name, ".part"))) {
            continue;
        }
        last = strrchr(entry->d_name, '_');
        if (last == NULL) {
            continue;
        }
        value = (uint32_t)strtoul(last + 1, NULL, 10);
        if (value > max_sequence) {
            max_sequence = value;
        }
    }
    closedir(dir);
    return max_sequence + 1U;
}

bk_err_t pt_sd_storage_make_record_path(pt_record_file_mode_t mode,
                                        char *part_path,
                                        size_t part_path_size,
                                        char *final_path,
                                        size_t final_path_size,
                                        uint64_t *utc_start)
{
    struct timeval tv = {0};
    struct tm local_tm = {0};
    char day[9];
    char timestamp[17];
    char day_dir[PT_RECORD_MAX_PATH];
    const char *mode_name =
        mode == PT_RECORD_FILE_CONTINUOUS ? "cont" : "evt";
    uint32_t sequence;
    int len;

    if (part_path == NULL || final_path == NULL || utc_start == NULL ||
        !pt_sd_storage_is_ready()) {
        return BK_ERR_PARAM;
    }
    if (bk_rtc_gettimeofday(&tv, NULL) != BK_OK) {
        return BK_ERR_STATE;
    }
    /* RTC holds wall clock; gmtime_r formats it directly. */
    if ((int64_t)tv.tv_sec < PT_RTC_MIN_VALID_EPOCH ||
        gmtime_r(&tv.tv_sec, &local_tm) == NULL) {
        return BK_ERR_STATE;
    }
    snprintf(day, sizeof(day), "%04d%02d%02d",
             local_tm.tm_year + 1900, local_tm.tm_mon + 1, local_tm.tm_mday);
    snprintf(timestamp, sizeof(timestamp), "%04d%02d%02d%02d%02d%02d",
             local_tm.tm_year + 1900, local_tm.tm_mon + 1, local_tm.tm_mday,
             local_tm.tm_hour, local_tm.tm_min, local_tm.tm_sec);
    if (snprintf(day_dir, sizeof(day_dir), "%s/%s",
                 PT_RECORD_ROOT_DIR, day) >= (int)sizeof(day_dir)) {
        return BK_FAIL;
    }
    pt_sd_fs_lock();
    if (pt_sd_mkdir_if_needed(day_dir) != BK_OK) {
        pt_sd_fs_unlock();
        return BK_FAIL;
    }
    sequence = pt_sd_next_sequence(day_dir, mode_name);
    pt_sd_fs_unlock();
    len = snprintf(final_path, final_path_size, "%s/%s_%s_%05u.mp4",
                   day_dir, timestamp, mode_name, (unsigned int)sequence);
    if (len <= 0 || (size_t)len >= final_path_size) {
        return BK_ERR_NO_MEM;
    }
    len = snprintf(part_path, part_path_size, "%s.part", final_path);
    if (len <= 0 || (size_t)len >= part_path_size) {
        return BK_ERR_NO_MEM;
    }
    *utc_start = (uint64_t)tv.tv_sec;   /* Wall clock seconds, matching file name. */
    return BK_OK;
}

bk_err_t pt_sd_storage_finalize_record(const char *part_path,
                                       const char *final_path,
                                       pt_record_file_mode_t mode,
                                       uint64_t utc_start,
                                       uint32_t duration_ms,
                                       uint32_t event_group_id)
{
    pt_sd_index_entry_t entry = {0};
    const char *name;
    const char *slash;
    uint32_t day;
    bk_err_t ret = BK_OK;

    if (part_path == NULL || final_path == NULL ||
        !pt_sd_storage_is_ready()) {
        LOGE("finalize: invalid args (part=%p final=%p ready=%u)\n",
             part_path, final_path, pt_sd_storage_is_ready());
        return BK_ERR_PARAM;
    }
    day = pt_sd_utc_to_day(utc_start);
    slash = strrchr(final_path, '/');
    name = (slash != NULL) ? slash + 1 : final_path;
    pt_sd_fs_lock();
    if (rename(part_path, final_path) != BK_OK) {
        LOGE("rename %s -> %s failed\n", part_path, final_path);
        pt_sd_fs_unlock();
        return BK_FAIL;
    }
    LOGI("finalize: renamed %s -> %s\n", part_path, final_path);
    if (day == 0U) {
        LOGE("finalize: invalid utc=%llu\n", (unsigned long long)utc_start);
        pt_sd_fs_unlock();
        return BK_FAIL;
    }
    /* Rebuild the day index if missing/corrupted (exclude this file). */
    if (s_storage.index_valid_day != day) {
        if (!pt_sd_index_ensure_day(day, name)) {
            LOGE("finalize: ensure index failed day=%u\n", (unsigned int)day);
        }
        s_storage.index_valid_day = day;
    }
    entry.utc_start = utc_start;
    entry.mode = (uint32_t)mode;
    entry.duration_ms = duration_ms;
    entry.event_group_id = event_group_id;
    {
        struct stat st = {0};

        if (stat(final_path, &st) == BK_OK) {
            entry.file_size = (uint64_t)st.st_size;
        }
    }
    snprintf(entry.name, sizeof(entry.name), "%s", name);
    ret = pt_sd_index_append(day, &entry);
    if (ret != BK_OK) {
        LOGE("finalize: index append failed ret=%d path=%s\n",
             (int)ret, final_path);
        s_storage.index_valid_day = 0U;
    } else if (mode == PT_RECORD_FILE_EVENT) {
        /* Prune oldest event segments when the daily limit is exceeded. */
        pt_sd_prune_events_locked(day);
    }
    pt_sd_fs_unlock();
    return ret;
}

void pt_sd_storage_abort_record(const char *part_path)
{
    if (part_path != NULL && part_path[0] != '\0') {
        pt_sd_fs_lock();
        (void)unlink(part_path);
        pt_sd_fs_unlock();
    }
}

/* Playback holds one path at a time; compare it against a resolved clip path. */
static bool pt_sd_path_is_referenced_locked(const char *path)
{
    return s_storage.ref_path[0] != '\0' &&
           strcmp(s_storage.ref_path, path) == 0;
}

typedef struct {
    uint32_t day;
    const uint32_t *utc;
    uint32_t count;
    bool found;
} pt_sd_ref_ctx_t;

/* Stop at the first requested clip that playback currently holds open. */
static bool pt_sd_ref_clip_cb(const pt_sd_index_entry_t *entry, void *user_data)
{
    pt_sd_ref_ctx_t *ctx = (pt_sd_ref_ctx_t *)user_data;
    char path[PT_RECORD_MAX_PATH];
    uint32_t i;

    for (i = 0U; i < ctx->count; i++) {
        if (ctx->utc[i] != (uint32_t)entry->utc_start) {
            continue;
        }
        if (pt_sd_day_file_path(ctx->day, entry->name, path, sizeof(path)) &&
            pt_sd_path_is_referenced_locked(path)) {
            ctx->found = true;
            return false;
        }
    }
    return true;
}

bool pt_sd_storage_clips_referenced(uint32_t day, const uint32_t *utc_list,
                                    uint32_t count)
{
    pt_sd_ref_ctx_t ctx = {0};

    if (utc_list == NULL || count == 0U || !pt_sd_storage_is_ready()) {
        return false;
    }
    ctx.day = day;
    ctx.utc = utc_list;
    ctx.count = count;
    pt_sd_fs_lock();
    (void)pt_sd_index_read_day(day, pt_sd_ref_clip_cb, &ctx);
    pt_sd_fs_unlock();
    return ctx.found;
}

typedef struct {
    uint32_t day;
    const uint32_t *utc;
    uint32_t count;
    uint32_t deleted;
    uint32_t kept;
    int fd;
    bool write_error;
} pt_sd_delete_ctx_t;

/*
 * Copy one index entry unless it is a delete target that was removed. Targets
 * are unlinked while the replacement index is written; a clip held by playback
 * or a failed unlink keeps its entry, so the old index remains authoritative.
 */
static bool pt_sd_delete_clip_cb(const pt_sd_index_entry_t *entry,
                                 void *user_data)
{
    pt_sd_delete_ctx_t *ctx = (pt_sd_delete_ctx_t *)user_data;
    char path[PT_RECORD_MAX_PATH];
    char line[320];
    size_t len;
    bool drop = false;
    uint32_t i;

    for (i = 0U; i < ctx->count; i++) {
        if (ctx->utc[i] == (uint32_t)entry->utc_start) {
            drop = true;
            break;
        }
    }
    if (drop) {
        if (!pt_sd_day_file_path(ctx->day, entry->name, path, sizeof(path)) ||
            pt_sd_path_is_referenced_locked(path) ||
            unlink(path) != BK_OK) {
            drop = false;
        } else {
            ctx->deleted++;
        }
    }
    if (drop) {
        return true;
    }
    len = pt_sd_entry_format(line, sizeof(line), entry);
    if (len == 0U || pt_sd_write_all(ctx->fd, line, len) != BK_OK) {
        ctx->write_error = true;
        return false;
    }
    ctx->kept++;
    return true;
}

/*
 * Delete finalized clips of one day by utc_start.
 * The index is rewritten into index.tmp while target files are unlinked, then
 * the index is replaced. A clip held by playback or a failed unlink keeps its
 * entry, so the rewritten index stays consistent with the files on disk. Once
 * the last clip of the day is gone the index (and the empty day directory) is
 * removed, so query_days() stops reporting that day.
 */
bk_err_t pt_sd_storage_delete_clips(uint32_t day, const uint32_t *utc_list,
                                    uint32_t count, uint32_t *out_deleted)
{
    char day_dir[PT_RECORD_MAX_PATH];
    char tmp_path[PT_RECORD_MAX_PATH];
    char index_path[PT_RECORD_MAX_PATH];
    pt_sd_delete_ctx_t ctx = {0};
    char line[320];
    size_t len;
    int fd;
    bool header_ok;

    if (out_deleted != NULL) {
        *out_deleted = 0U;
    }
    if (utc_list == NULL || count == 0U) {
        return BK_ERR_PARAM;
    }
    if (!pt_sd_day_dir_path(day, day_dir, sizeof(day_dir)) ||
        !pt_sd_day_file_path(day, PT_RECORD_INDEX_TMP_NAME, tmp_path,
                             sizeof(tmp_path)) ||
        !pt_sd_day_file_path(day, PT_RECORD_INDEX_NAME, index_path,
                             sizeof(index_path))) {
        return BK_ERR_PARAM;
    }
    if (!pt_sd_storage_is_ready()) {
        return BK_ERR_STATE;
    }

    pt_sd_fs_lock();
    fd = open(tmp_path, O_WRONLY | O_CREAT | O_TRUNC);
    if (fd < 0) {
        pt_sd_fs_unlock();
        return BK_FAIL;
    }
    len = (size_t)snprintf(line, sizeof(line), "%s\n", PT_RECORD_INDEX_HEADER);
    if (pt_sd_write_all(fd, line, len) != BK_OK) {
        close(fd);
        (void)unlink(tmp_path);
        pt_sd_fs_unlock();
        return BK_FAIL;
    }
    ctx.day = day;
    ctx.utc = utc_list;
    ctx.count = count;
    ctx.fd = fd;
    header_ok = pt_sd_index_read_day(day, pt_sd_delete_clip_cb, &ctx);
    if (!header_ok || ctx.write_error) {
        close(fd);
        (void)unlink(tmp_path);
        pt_sd_fs_unlock();
        return header_ok ? BK_FAIL : BK_ERR_NOT_FOUND;
    }
    (void)fsync(fd);
    close(fd);

    if (ctx.deleted == 0U) {
        /* Nothing matched: keep the index untouched. */
        (void)unlink(tmp_path);
        pt_sd_fs_unlock();
        return BK_OK;
    }
    /* FatFS rename cannot overwrite here: remove the old index first. */
    (void)unlink(index_path);
    if (ctx.kept == 0U) {
        /* Last clip of the day: drop the index so query_days() hides the day.
         * rmdir fails harmlessly while a .part is still being written. */
        (void)unlink(tmp_path);
        (void)rmdir(day_dir);
    } else if (rename(tmp_path, index_path) != BK_OK) {
        LOGE("delete clips day %u: rename failed\n", (unsigned int)day);
        (void)unlink(tmp_path);
        if (s_storage.index_valid_day == day) {
            s_storage.index_valid_day = 0U;
        }
        pt_sd_fs_unlock();
        return BK_FAIL;
    }
    if (s_storage.index_valid_day == day) {
        s_storage.index_valid_day = 0U;     /* Revalidate on next finalize. */
    }
    pt_sd_fs_unlock();

    if (out_deleted != NULL) {
        *out_deleted = ctx.deleted;
    }
    LOGI("delete clips day %u: %u/%u removed\n", (unsigned int)day,
         (unsigned int)ctx.deleted, (unsigned int)count);
    return BK_OK;
}

/*
 * After mount: clean today's/yesterday's leftover .part/.tmp and ensure the day
 * index exists. No full scan; old data is dropped by GC over time.
 */
static void pt_sd_on_mount_index_locked(void)
{
    struct timeval tv = {0};
    uint64_t utc;
    uint32_t day;
    uint32_t prev_day;

    s_storage.index_valid_day = 0U;
    if (bk_rtc_gettimeofday(&tv, NULL) != BK_OK ||
        (int64_t)tv.tv_sec < PT_RTC_MIN_VALID_EPOCH) {
        return;
    }
    utc = (uint64_t)tv.tv_sec;
    day = pt_sd_utc_to_day(utc);
    if (day == 0U) {
        return;
    }
    pt_sd_cleanup_day_parts(day);
    prev_day = pt_sd_utc_to_day(utc - 86400ULL);
    if (prev_day != 0U && prev_day != day) {
        pt_sd_cleanup_day_parts(prev_day);
    }
    if (pt_sd_index_ensure_day(day, NULL)) {
        s_storage.index_valid_day = day;
    }
}

/* Clear card insert/remove events accumulated during formatting; a new change
 * after that still has to be re-injected once. */
static void pt_sd_format_resync_events(bool present)
{
    pt_sd_arm_next_edge();
    while (rtos_get_semaphore(&s_storage.event_sem, 0) == BK_OK) {
    }
    /* If the ISR disabled the interrupt while events were cleared, re-enable
     * it here according to the current level. */
    pt_sd_arm_next_edge();
    if ((pt_sd_present_cb() != 0U) != present) {
        (void)rtos_set_semaphore(&s_storage.event_sem);
    }
}

static void pt_sd_format_report_progress(pt_sd_format_progress_cb_t progress_cb,
                                         void *user_data, uint8_t progress)
{
    s_storage.format_progress = progress;
    if (progress_cb != NULL) {
        progress_cb(progress, user_data);
    }
}

/* Runs only in the storage task; the caller must not hold fs_lock. */
static pt_sd_format_result_t pt_sd_format_card(
        pt_sd_format_progress_cb_t progress_cb, void *user_data)
{
    struct bk_fatfs_partition partition = {0};
    pt_sd_format_result_t result = PT_SD_FORMAT_OK;
    bool mounted = false;
    bool present;

    s_storage.format_progress = 0U;
    if (!pt_sd_present_cb()) {
        return PT_SD_FORMAT_ERR_NO_CARD;
    }

    /* The status callback may stop recording and acquire fs_lock, so publish
     * the state before taking the lock. */
    pt_sd_publish_status(PT_SD_STATUS_FORMATTING);
    pt_sd_format_report_progress(progress_cb, user_data, 10U);

    partition.part_type = FATFS_DEVICE;
    partition.part_dev.device_name = FATFS_DEV_SDCARD;
    partition.mount_path = VFS_SD_0_PATITION_0;

    pt_sd_fs_lock();
    (void)umount(VFS_SD_0_PATITION_0);
    s_storage.index_valid_day = 0U;
    s_storage.ref_path[0] = '\0';
    s_storage.format_progress = 30U;

    if (mkfs("SOURCE_NONE", "fatfs", &partition) != 0) {
        result = PT_SD_FORMAT_ERR_MKFS;
        LOGE("format mkfs failed\n");
    }

    /* Try to remount even if mkfs fails; on success the card stays usable. */
    if (pt_sd_present_cb() && pt_sd_mount() == BK_OK) {
        pt_sd_on_mount_index_locked();
        mounted = true;
    } else {
        (void)umount(VFS_SD_0_PATITION_0);
        if (result == PT_SD_FORMAT_OK) {
            result = PT_SD_FORMAT_ERR_MOUNT;
        }
    }
    if (!pt_sd_present_cb()) {
        (void)umount(VFS_SD_0_PATITION_0);
        s_storage.index_valid_day = 0U;
    }
    s_storage.format_progress = 80U;
    pt_sd_fs_unlock();
    pt_sd_format_report_progress(progress_cb, user_data, 80U);

    present = pt_sd_present_cb() != 0U;
    if (!present) {
        result = PT_SD_FORMAT_ERR_NO_CARD;
        pt_sd_publish_status(PT_SD_STATUS_ABSENT);
    } else if (mounted) {
        if (result == PT_SD_FORMAT_OK) {
            s_storage.format_progress = 100U;
        }
        pt_sd_publish_status(PT_SD_STATUS_READY);
        pt_sd_refresh_info_cache();
    } else {
        pt_sd_publish_status(PT_SD_STATUS_ERROR);
    }
    pt_sd_format_resync_events(present);
    LOGI("format result=%d mounted=%u present=%u\n",
         result, mounted ? 1U : 0U, present ? 1U : 0U);
    return result;
}

static pt_sd_format_request_t *pt_sd_take_format_request(void)
{
    pt_sd_format_request_t *request = NULL;

    if (rtos_lock_mutex(&s_storage.lock) == BK_OK) {
        request = s_storage.format_request;
        s_storage.format_request = NULL;
        (void)rtos_unlock_mutex(&s_storage.lock);
    }
    return request;
}

pt_sd_format_result_t pt_sd_storage_format_sync(
        pt_sd_format_progress_cb_t progress_cb, void *user_data)
{
    pt_sd_format_request_t request;
    pt_sd_format_result_t result;

    if (!s_storage.initialized || !s_storage.running ||
        s_storage.lock == NULL || s_storage.event_sem == NULL) {
        return PT_SD_FORMAT_ERR_STATE;
    }
    os_memset(&request, 0, sizeof(request));
    request.progress_cb = progress_cb;
    request.user_data = user_data;
    if (rtos_init_semaphore(&request.done_sem, 1) != BK_OK) {
        return PT_SD_FORMAT_ERR_STATE;
    }
    if (rtos_lock_mutex(&s_storage.lock) != BK_OK) {
        (void)rtos_deinit_semaphore(&request.done_sem);
        return PT_SD_FORMAT_ERR_STATE;
    }
    if (s_storage.format_busy) {
        (void)rtos_unlock_mutex(&s_storage.lock);
        (void)rtos_deinit_semaphore(&request.done_sem);
        return PT_SD_FORMAT_ERR_BUSY;
    }
    s_storage.format_busy = true;
    s_storage.format_request = &request;
    (void)rtos_unlock_mutex(&s_storage.lock);

    (void)rtos_set_semaphore(&s_storage.event_sem);
    /* The request lives on the stack; wait until the storage task writes the
     * result before returning, never release it early on a wait error. */
    while (rtos_get_semaphore(&request.done_sem, BEKEN_WAIT_FOREVER) != BK_OK) {
    }
    result = request.result;

    if (rtos_lock_mutex(&s_storage.lock) == BK_OK) {
        s_storage.format_busy = false;
        (void)rtos_unlock_mutex(&s_storage.lock);
    } else {
        s_storage.format_busy = false;
    }
    (void)rtos_deinit_semaphore(&request.done_sem);
    return result;
}

static void pt_sd_storage_task(void *arg)
{
    (void)arg;

    while (s_storage.running) {
        pt_sd_format_request_t *format_request;
        bool present;

        if (rtos_get_semaphore(&s_storage.event_sem,
                               BEKEN_WAIT_FOREVER) != BK_OK) {
            continue;
        }
        if (!s_storage.running) {
            break;
        }
        format_request = pt_sd_take_format_request();
        if (format_request != NULL) {
            format_request->result = pt_sd_format_card(
                    format_request->progress_cb, format_request->user_data);
            (void)rtos_set_semaphore(&format_request->done_sem);
            continue;
        }
        rtos_delay_milliseconds(PT_SD_DEBOUNCE_MS);
        present = pt_sd_present_cb() != 0U;
        if (present) {
            pt_sd_publish_status(PT_SD_STATUS_MOUNTING);
            pt_sd_fs_lock();
            if (pt_sd_mount() == BK_OK) {
                pt_sd_on_mount_index_locked();
                pt_sd_fs_unlock();
                pt_sd_publish_status(PT_SD_STATUS_READY);
                pt_sd_refresh_info_cache();
            } else {
                pt_sd_fs_unlock();
                pt_sd_publish_status(PT_SD_STATUS_ERROR);
            }
        } else {
            pt_sd_publish_status(PT_SD_STATUS_ABSENT);
            pt_sd_fs_lock();
            (void)umount(VFS_SD_0_PATITION_0);
            s_storage.index_valid_day = 0U;
            pt_sd_fs_unlock();
        }
        pt_sd_arm_next_edge();
        if ((pt_sd_present_cb() != 0U) != present) {
            (void)rtos_set_semaphore(&s_storage.event_sem);
        }
    }
    s_storage.thread = NULL;
    (void)rtos_set_semaphore(&s_storage.exit_sem);
    rtos_delete_thread(NULL);
}

bk_err_t pt_sd_storage_service_init(void)
{
    bk_err_t ret;

    if (s_storage.initialized) {
        return BK_OK;
    }
    os_memset(&s_storage, 0, sizeof(s_storage));
    s_storage.initialized = true;
    s_storage.status = PT_SD_STATUS_ABSENT;
    if (rtos_init_mutex(&s_storage.lock) != BK_OK ||
        rtos_init_mutex(&s_storage.fs_lock) != BK_OK ||
        rtos_init_semaphore(&s_storage.event_sem, 1) != BK_OK ||
        rtos_init_semaphore(&s_storage.exit_sem, 1) != BK_OK) {
        goto fail;
    }
    ret = bk_gpio_enable_input(PT_SD_CD_GPIO);
    if (ret != BK_OK) {
        goto fail;
    }
    ret = bk_sd_card_set_present_cb(pt_sd_present_cb);
    if (ret != BK_OK) {
        goto fail;
    }
    s_storage.running = true;
    ret = rtos_create_thread(&s_storage.thread,
                             BEKEN_DEFAULT_WORKER_PRIORITY,
                             "pt_sd",
                             pt_sd_storage_task,
                             PT_SD_TASK_STACK,
                             NULL);
    if (ret != BK_OK) {
        s_storage.running = false;
        goto fail;
    }
    ret = bk_gpio_register_isr(PT_SD_CD_GPIO, pt_sd_gpio_isr);
    if (ret != BK_OK) {
        goto fail;
    }
    s_storage.irq_registered = true;
    pt_sd_arm_next_edge();
    (void)rtos_set_semaphore(&s_storage.event_sem);
    return BK_OK;

fail:
    (void)pt_sd_storage_service_deinit();
    return BK_FAIL;
}

bk_err_t pt_sd_storage_service_deinit(void)
{
    if (!s_storage.initialized && s_storage.thread == NULL) {
        return BK_OK;
    }
    s_storage.running = false;
    (void)bk_gpio_disable_interrupt(PT_SD_CD_GPIO);
    if (s_storage.irq_registered) {
        (void)bk_gpio_unregister_isr(PT_SD_CD_GPIO);
    }
    (void)bk_sd_card_set_present_cb(NULL);
    if (s_storage.event_sem != NULL) {
        (void)rtos_set_semaphore(&s_storage.event_sem);
    }
    if (s_storage.thread != NULL && s_storage.exit_sem != NULL) {
        (void)rtos_get_semaphore(&s_storage.exit_sem,
                                 BEKEN_NEVER_TIMEOUT);
    }
    if (s_storage.status == PT_SD_STATUS_READY) {
        pt_sd_fs_lock();
        (void)umount(VFS_SD_0_PATITION_0);
        pt_sd_fs_unlock();
    }
    if (s_storage.exit_sem != NULL) {
        (void)rtos_deinit_semaphore(&s_storage.exit_sem);
    }
    if (s_storage.event_sem != NULL) {
        (void)rtos_deinit_semaphore(&s_storage.event_sem);
    }
    if (s_storage.lock != NULL) {
        (void)rtos_deinit_mutex(&s_storage.lock);
    }
    if (s_storage.fs_lock != NULL) {
        (void)rtos_deinit_mutex(&s_storage.fs_lock);
    }
    os_memset(&s_storage, 0, sizeof(s_storage));
    return BK_OK;
}

pt_sd_status_t pt_sd_storage_get_status(void)
{
    return s_storage.status;
}

bool pt_sd_storage_is_ready(void)
{
    return s_storage.status == PT_SD_STATUS_READY;
}

static pt_sd_storage_info_t s_info_cache;
static bool s_info_cache_valid;

bk_err_t pt_sd_storage_get_info(pt_sd_storage_info_t *info)
{
    struct statfs fs_info;
    uint64_t total_bytes;
    uint64_t free_bytes;
    int ret;

    if (info == NULL) {
        return BK_ERR_PARAM;
    }
    os_memset(info, 0, sizeof(*info));
    info->status = s_storage.status;
    info->formatting = s_storage.status == PT_SD_STATUS_FORMATTING;
    info->progress = s_storage.format_progress;
    if (info->status != PT_SD_STATUS_READY) {
        return BK_OK;
    }

    pt_sd_fs_lock();
    ret = statfs(VFS_SD_0_PATITION_0, &fs_info);
    pt_sd_fs_unlock();
    if (ret != 0 || fs_info.f_bsize == 0) {
        return BK_FAIL;
    }
    total_bytes = (uint64_t)fs_info.f_blocks * (uint64_t)fs_info.f_bsize;
    free_bytes = (uint64_t)fs_info.f_bfree * (uint64_t)fs_info.f_bsize;
    info->total_kb = total_bytes / 1024ULL;
    info->free_kb = free_bytes / 1024ULL;
    info->used_kb = info->total_kb >= info->free_kb ?
                    info->total_kb - info->free_kb : 0U;
    s_info_cache = *info;
    s_info_cache_valid = true;
    return BK_OK;
}

bk_err_t pt_sd_storage_get_info_cached(pt_sd_storage_info_t *info)
{
    if (info == NULL) {
        return BK_ERR_PARAM;
    }
    if (s_info_cache_valid) {
        *info = s_info_cache;
    } else {
        os_memset(info, 0, sizeof(*info));
    }
    info->status = s_storage.status;
    info->formatting = s_storage.status == PT_SD_STATUS_FORMATTING;
    info->progress = s_storage.format_progress;
    if (info->status != PT_SD_STATUS_READY) {
        info->total_kb = 0U;
        info->used_kb = 0U;
        info->free_kb = 0U;
    }
    return BK_OK;
}

void pt_sd_storage_register_callback(pt_sd_status_callback_t callback,
                                     void *user_data)
{
    if (s_storage.lock != NULL &&
        rtos_lock_mutex(&s_storage.lock) == BK_OK) {
        s_storage.callback = callback;
        s_storage.callback_user_data = user_data;
        (void)rtos_unlock_mutex(&s_storage.lock);
    }
}

/* ---- Playback: index queries and file references ---- */

/* Enumerate day indexes to list days with recordings, ascending. */
bk_err_t pt_sd_storage_query_days(uint32_t *days, size_t max_days,
                                  size_t *out_count)
{
    struct dirent *entry;
    DIR *root;
    size_t stored = 0U;
    size_t total = 0U;

    if (days == NULL || out_count == NULL || max_days == 0U) {
        return BK_ERR_PARAM;
    }
    if (!pt_sd_storage_is_ready()) {
        return BK_ERR_STATE;
    }
    pt_sd_fs_lock();
    root = opendir(PT_RECORD_ROOT_DIR);
    if (root != NULL) {
        while ((entry = readdir(root)) != NULL) {
            uint32_t day;

            if (!pt_sd_parse_day_name(entry->d_name, &day) ||
                !pt_sd_index_header_ok(day)) {
                continue;
            }
            total++;
            if (stored < max_days) {
                days[stored++] = day;
            }
        }
        closedir(root);
    }
    pt_sd_fs_unlock();
    if (stored > 1U) {
        qsort(days, stored, sizeof(uint32_t), pt_sd_u32_cmp);
    }
    *out_count = stored;
    return (total > stored) ? BK_ERR_NO_MEM : BK_OK;
}

/*
 * Collect utc_start of finalized segments overlapping [begin_utc, end_utc],
 * ascending. Reads only the day indexes covered by the window (max 2 days).
 */
bk_err_t pt_sd_storage_query_utc_list(uint64_t begin_utc, uint64_t end_utc,
                                      uint32_t *utc_list, size_t max_count,
                                      size_t *out_count)
{
    pt_sd_utc_ctx_t ctx = {0};
    uint64_t day_start;
    uint32_t guard;

    if (utc_list == NULL || out_count == NULL || max_count == 0U ||
        begin_utc > end_utc) {
        return BK_ERR_PARAM;
    }
    if (!pt_sd_storage_is_ready()) {
        return BK_ERR_STATE;
    }
    ctx.list = utc_list;
    ctx.max = max_count;
    ctx.begin_ms = begin_utc * 1000ULL;
    ctx.end_ms = end_utc * 1000ULL;
    day_start = (begin_utc / 86400ULL) * 86400ULL;
    pt_sd_fs_lock();
    for (guard = 0U; guard < 4U && day_start <= end_utc; guard++) {
        uint32_t day = pt_sd_utc_to_day(day_start);

        if (day != 0U) {
            (void)pt_sd_index_read_day(day, pt_sd_collect_utc_cb, &ctx);
        }
        day_start += 86400ULL;
    }
    pt_sd_fs_unlock();
    if (ctx.stored > 1U) {
        qsort(utc_list, ctx.stored, sizeof(uint32_t), pt_sd_u32_cmp);
    }
    *out_count = ctx.stored;
    return (ctx.total > ctx.stored) ? BK_ERR_NO_MEM : BK_OK;
}

/*
 * Same as pt_sd_storage_query_utc_list, plus duration and mode per segment.
 * Reads only the covered day indexes (at most 4 day boundaries).
 */
bk_err_t pt_sd_storage_query_seg_list(uint64_t begin_utc, uint64_t end_utc,
                                      pt_sd_seg_info_t *list, size_t max_count,
                                      size_t *out_count)
{
    pt_sd_seg_ctx_t ctx = {0};
    uint64_t day_start;
    uint32_t guard;

    if (list == NULL || out_count == NULL || max_count == 0U ||
        begin_utc > end_utc) {
        return BK_ERR_PARAM;
    }
    if (!pt_sd_storage_is_ready()) {
        return BK_ERR_STATE;
    }
    ctx.list = list;
    ctx.max = max_count;
    ctx.begin_ms = begin_utc * 1000ULL;
    ctx.end_ms = end_utc * 1000ULL;
    day_start = (begin_utc / 86400ULL) * 86400ULL;
    pt_sd_fs_lock();
    for (guard = 0U; guard < 4U && day_start <= end_utc; guard++) {
        uint32_t day = pt_sd_utc_to_day(day_start);

        if (day != 0U) {
            (void)pt_sd_index_read_day(day, pt_sd_collect_seg_cb, &ctx);
        }
        day_start += 86400ULL;
    }
    pt_sd_fs_unlock();
    if (ctx.stored > 1U) {
        qsort(list, ctx.stored, sizeof(pt_sd_seg_info_t), pt_sd_seg_cmp);
    }
    *out_count = ctx.stored;
    return (ctx.total > ctx.stored) ? BK_ERR_NO_MEM : BK_OK;
}

bk_err_t pt_sd_storage_find_segment(uint64_t utc_start,
                                    char *path, size_t path_size,
                                    pt_record_file_mode_t *mode)
{
    pt_sd_find_ctx_t ctx = {0};
    struct stat st = {0};
    uint32_t day;

    if (path == NULL || path_size == 0U) {
        return BK_ERR_PARAM;
    }
    if (!pt_sd_storage_is_ready()) {
        return BK_ERR_STATE;
    }
    path[0] = '\0';
    day = pt_sd_utc_to_day(utc_start);
    if (day == 0U) {
        return BK_ERR_NOT_FOUND;
    }
    ctx.target = utc_start;
    pt_sd_fs_lock();
    (void)pt_sd_index_read_day(day, pt_sd_find_seg_cb, &ctx);
    if (ctx.found &&
        pt_sd_day_file_path(day, ctx.entry.name, path, path_size) &&
        stat(path, &st) == BK_OK) {
        if (mode != NULL) {
            *mode = (ctx.entry.mode == (uint32_t)PT_RECORD_FILE_CONTINUOUS) ?
                        PT_RECORD_FILE_CONTINUOUS : PT_RECORD_FILE_EVENT;
        }
    } else {
        ctx.found = false;
        path[0] = '\0';
    }
    pt_sd_fs_unlock();
    return ctx.found ? BK_OK : BK_ERR_NOT_FOUND;
}

void pt_sd_storage_acquire_file(const char *path)
{
    if (path == NULL || path[0] == '\0') {
        return;
    }
    pt_sd_fs_lock();
    snprintf(s_storage.ref_path, sizeof(s_storage.ref_path), "%s", path);
    pt_sd_fs_unlock();
}

void pt_sd_storage_release_file(const char *path)
{
    pt_sd_fs_lock();
    if (path == NULL || path[0] == '\0' ||
        strcmp(s_storage.ref_path, path) == 0) {
        s_storage.ref_path[0] = '\0';
    }
    pt_sd_fs_unlock();
}
