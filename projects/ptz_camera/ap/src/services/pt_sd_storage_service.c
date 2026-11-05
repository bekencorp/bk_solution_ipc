#include "pt_sd_storage_service.h"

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
#define PT_SD_TASK_STACK                 3072U
#define PT_SD_MOUNT_RETRIES              3U
#define PT_SD_MOUNT_RETRY_MS             200U
#define PT_RTC_MIN_VALID_EPOCH           1704067200LL
#define PT_RECORD_INDEX_PATH             PT_RECORD_ROOT_DIR "/index.dat"
#define PT_RECORD_SEGMENT_RESERVE_BYTES  (170ULL * 1024ULL * 1024ULL)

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
    /* 回放引用锁：被回放打开的文件路径（fs_lock 保护），GC 不删除它。 */
    char ref_path[PT_RECORD_MAX_PATH];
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
 * 录像文件名格式：<YYYYMMDDHHMMSS>_<cont|evt>_<NNNNN>.mp4（14 位到秒）。
 * 文件名时间 == utc_start（本地墙钟秒，与现有 gmtime_r 格式化语义一致）。
 * 仅接受本机命名规则的文件；解析失败返回 false（外部拷入文件直接跳过，
 * 不写 utc=0）。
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
    /* 本工程未配置 TZ，mktime 与 gmtime_r 互为逆运算（均不加时区偏移）。 */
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

typedef struct {
    int fd;
    char buf[512];
    size_t len;
    size_t pos;
} pt_sd_line_reader_t;

/* 逐行读取；文件末尾无 '\n' 的半行（可能被并发追加截断）直接丢弃。 */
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

typedef bool (*pt_sd_index_line_cb_t)(uint64_t utc_start, uint32_t mode,
                                      const char *path, void *user_data);

/* 遍历 index.dat（调用者须持有 fs_lock）。 */
static void pt_sd_index_foreach(pt_sd_index_line_cb_t cb, void *user_data)
{
    pt_sd_line_reader_t r = {0};
    char line[320];

    r.fd = open(PT_RECORD_INDEX_PATH, O_RDONLY);
    if (r.fd < 0) {
        return;
    }
    while (pt_sd_line_next(&r, line, sizeof(line))) {
        char *p = line;
        uint64_t utc;
        uint32_t mode;

        utc = strtoull(p, &p, 10);
        if (*p != ',') {
            continue;
        }
        p++;
        mode = (uint32_t)strtoul(p, &p, 10);
        if (*p != ',') {
            continue;
        }
        p++;
        (void)strtoul(p, &p, 10);       /* duration_ms：回放不依赖 */
        if (*p != ',') {
            continue;
        }
        p++;
        (void)strtoul(p, &p, 10);       /* event_group_id：不需要 */
        if (*p != ',') {
            continue;
        }
        p++;
        (void)strtoll(p, &p, 10);       /* file_size */
        if (*p != ',') {
            continue;
        }
        p++;
        if (p[0] == '\0') {
            continue;
        }
        if (!cb(utc, mode, p, user_data)) {
            break;
        }
    }
    close(r.fd);
}

typedef struct {
    uint32_t *days;
    size_t max_days;
    size_t stored;
    size_t total;
} pt_sd_days_ctx_t;

static bool pt_sd_collect_days_cb(uint64_t utc, uint32_t mode,
                                  const char *path, void *user_data)
{
    pt_sd_days_ctx_t *ctx = (pt_sd_days_ctx_t *)user_data;
    uint32_t day = pt_sd_utc_to_day(utc);
    size_t i;

    (void)mode;
    (void)path;
    if (day == 0U) {
        return true;
    }
    for (i = 0U; i < ctx->stored; i++) {
        if (ctx->days[i] == day) {
            return true;
        }
    }
    ctx->total++;
    if (ctx->stored < ctx->max_days) {
        ctx->days[ctx->stored++] = day;
    }
    return true;
}

typedef struct {
    uint32_t *list;
    size_t max;
    size_t stored;
    size_t total;
    uint64_t begin;
    uint64_t end;
} pt_sd_utc_ctx_t;

static bool pt_sd_collect_utc_cb(uint64_t utc, uint32_t mode,
                                 const char *path, void *user_data)
{
    pt_sd_utc_ctx_t *ctx = (pt_sd_utc_ctx_t *)user_data;

    (void)mode;
    (void)path;
    if (utc < ctx->begin || utc > ctx->end) {
        return true;
    }
    ctx->total++;
    if (ctx->stored < ctx->max) {
        ctx->list[ctx->stored++] = (uint32_t)utc;
    }
    return true;
}

typedef struct {
    uint64_t target;
    char *path;
    size_t path_size;
    pt_record_file_mode_t *mode;
    bool found;
} pt_sd_find_ctx_t;

static bool pt_sd_find_seg_cb(uint64_t utc, uint32_t mode,
                              const char *path, void *user_data)
{
    pt_sd_find_ctx_t *ctx = (pt_sd_find_ctx_t *)user_data;

    if (utc != ctx->target) {
        return true;
    }
    snprintf(ctx->path, ctx->path_size, "%s", path);
    if (ctx->mode != NULL) {
        *ctx->mode = (mode == (uint32_t)PT_RECORD_FILE_CONTINUOUS) ?
                         PT_RECORD_FILE_CONTINUOUS : PT_RECORD_FILE_EVENT;
    }
    ctx->found = true;
    return false;
}


static void pt_sd_publish_status(pt_sd_status_t status)
{
    pt_sd_status_callback_t callback;
    void *user_data;

    if (rtos_lock_mutex(&s_storage.lock) != BK_OK) {
        s_storage.status = status;
        return;
    }
    s_storage.status = status;
    callback = s_storage.callback;
    user_data = s_storage.callback_user_data;
    (void)rtos_unlock_mutex(&s_storage.lock);
    if (callback != NULL) {
        callback(status, user_data);
    }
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
 * 文件/索引操作的专用锁：串行化录像线程与存储任务对同一批文件的
 * 操作（索引更新、目录扫描、GC、mount/unmount），避免交叉破坏。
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
 * 索引是只追加的日志文件：就地 O_APPEND 追加一行即可，无需临时文件 + 改名
 * （本平台 FatFS 的 rename 不支持覆盖已存在的目标）。调用者需持有 fs_lock。
 */
static bk_err_t pt_sd_index_append(const char *path,
                                   pt_record_file_mode_t mode,
                                   uint64_t utc_start,
                                   uint32_t duration_ms,
                                   uint32_t event_group_id)
{
    char line[320];
    struct stat st = {0};
    int fd;
    int len;

    fd = open(PT_RECORD_INDEX_PATH, O_WRONLY | O_CREAT | O_APPEND);
    if (fd < 0) {
        LOGE("index append: open %s failed fd=%d\n",
             PT_RECORD_INDEX_PATH, fd);
        return BK_FAIL;
    }
    (void)stat(path, &st);
    len = snprintf(line, sizeof(line), "%llu,%u,%u,%u,%lld,%s\n",
                   (unsigned long long)utc_start,
                   (unsigned int)mode,
                   (unsigned int)duration_ms,
                   (unsigned int)event_group_id,
                   (long long)st.st_size,
                   path);
    if (len <= 0 || (size_t)len >= sizeof(line) ||
        pt_sd_write_all(fd, line, (size_t)len) != BK_OK) {
        LOGE("index append: write entry failed len=%d\n", len);
        close(fd);
        return BK_FAIL;
    }
    (void)fsync(fd);
    close(fd);
    LOGI("index append ok: size=%lld path=%s\n", (long long)st.st_size, path);
    return BK_OK;
}

static void pt_sd_cleanup_parts_in_dir(const char *dir_path)
{
    DIR *dir = opendir(dir_path);
    struct dirent *entry;
    char path[PT_RECORD_MAX_PATH];
    struct stat st;

    if (dir == NULL) {
        return;
    }
    while ((entry = readdir(dir)) != NULL) {
        if (strcmp(entry->d_name, ".") == 0 ||
            strcmp(entry->d_name, "..") == 0) {
            continue;
        }
        if (snprintf(path, sizeof(path), "%s/%s",
                     dir_path, entry->d_name) >= (int)sizeof(path)) {
            continue;
        }
        if (stat(path, &st) != BK_OK) {
            continue;
        }
        if (S_ISDIR(st.st_mode)) {
            pt_sd_cleanup_parts_in_dir(path);
        } else if (pt_sd_name_has_suffix(entry->d_name, ".part") ||
                   pt_sd_name_has_suffix(entry->d_name, ".tmp")) {
            (void)unlink(path);
        }
    }
    closedir(dir);
}

static void pt_sd_index_scan_dir(const char *dir_path, int fd)
{
    DIR *dir = opendir(dir_path);
    struct dirent *entry;
    char path[PT_RECORD_MAX_PATH];
    char line[320];
    struct stat st;

    if (dir == NULL) {
        return;
    }
    while ((entry = readdir(dir)) != NULL) {
        uint64_t utc_start;
        pt_record_file_mode_t mode;
        int len;

        if (strcmp(entry->d_name, ".") == 0 ||
            strcmp(entry->d_name, "..") == 0) {
            continue;
        }
        if (snprintf(path, sizeof(path), "%s/%s",
                     dir_path, entry->d_name) >= (int)sizeof(path) ||
            stat(path, &st) != BK_OK) {
            continue;
        }
        if (S_ISDIR(st.st_mode)) {
            pt_sd_index_scan_dir(path, fd);
            continue;
        }
        if (!pt_sd_name_has_suffix(entry->d_name, ".mp4")) {
            continue;
        }
        /* utc_start/mode 从文件名解析回填；不符合本机命名规则的文件
         * （如外部拷入）直接跳过，避免写入 utc=0 的脏条目。 */
        if (!pt_sd_parse_record_name(entry->d_name, &utc_start, &mode)) {
            continue;
        }
        len = snprintf(line, sizeof(line), "%llu,%u,0,0,%lld,%s\n",
                       (unsigned long long)utc_start, (unsigned int)mode,
                       (long long)st.st_size, path);
        if (len > 0 && (size_t)len < sizeof(line)) {
            (void)pt_sd_write_all(fd, line, (size_t)len);
        }
    }
    closedir(dir);
}

static bk_err_t pt_sd_rebuild_index(void)
{
    int fd;

    fd = open(PT_RECORD_INDEX_PATH, O_WRONLY | O_CREAT | O_TRUNC);
    if (fd < 0) {
        LOGE("rebuild index: open %s failed fd=%d\n",
             PT_RECORD_INDEX_PATH, fd);
        return BK_FAIL;
    }
    pt_sd_index_scan_dir(PT_RECORD_ROOT_DIR, fd);
    (void)fsync(fd);
    close(fd);
    LOGI("rebuild index ok: %s\n", PT_RECORD_INDEX_PATH);
    return BK_OK;
}

static bool pt_sd_find_oldest_mp4(char *oldest, size_t oldest_size)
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

        if (day->d_name[0] == '.') {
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
            /* 正在被回放引用的文件不参与回收（文件引用锁）。 */
            if (s_storage.ref_path[0] != '\0' &&
                strcmp(file_path, s_storage.ref_path) == 0) {
                continue;
            }
            if (!found || strcmp(file_path, oldest) < 0) {
                snprintf(oldest, oldest_size, "%s", file_path);
                found = true;
            }
        }
        closedir(dir);
    }
    closedir(root);
    return found;
}

bk_err_t pt_sd_storage_ensure_record_space(void)
{
    struct statfs fs = {0};
    uint64_t total;
    uint64_t available;
    uint64_t required;
    char oldest[PT_RECORD_MAX_PATH];
    bk_err_t ret = BK_OK;

    if (!pt_sd_storage_is_ready()) {
        return BK_ERR_STATE;
    }
    pt_sd_fs_lock();
    for (;;) {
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
        if (!pt_sd_find_oldest_mp4(oldest, sizeof(oldest))) {
            LOGE("insufficient space and no finalized file to delete\n");
            ret = BK_ERR_NO_MEM;
            break;
        }
        LOGW("remove oldest record: %s\n", oldest);
        if (unlink(oldest) != BK_OK) {
            ret = BK_FAIL;
            break;
        }
        (void)pt_sd_rebuild_index();
    }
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
    /* RTC 存的是本地墙钟，gmtime_r 直接格式化即为本地时间 */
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
    *utc_start = (uint64_t)tv.tv_sec;   /* 本地墙钟秒，与文件名一致 */
    return BK_OK;
}

bk_err_t pt_sd_storage_finalize_record(const char *part_path,
                                       const char *final_path,
                                       pt_record_file_mode_t mode,
                                       uint64_t utc_start,
                                       uint32_t duration_ms,
                                       uint32_t event_group_id)
{
    bk_err_t ret;

    if (part_path == NULL || final_path == NULL ||
        !pt_sd_storage_is_ready()) {
        LOGE("finalize: invalid args (part=%p final=%p ready=%u)\n",
             part_path, final_path, pt_sd_storage_is_ready());
        return BK_ERR_PARAM;
    }
    pt_sd_fs_lock();
    if (rename(part_path, final_path) != BK_OK) {
        LOGE("rename %s -> %s failed\n", part_path, final_path);
        pt_sd_fs_unlock();
        return BK_FAIL;
    }
    LOGI("finalize: renamed %s -> %s\n", part_path, final_path);
    ret = pt_sd_index_append(final_path, mode, utc_start,
                             duration_ms, event_group_id);
    if (ret != BK_OK) {
        LOGE("finalize: index append failed ret=%d path=%s\n",
             (int)ret, final_path);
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

static void pt_sd_storage_task(void *arg)
{
    (void)arg;

    while (s_storage.running) {
        bool present;

        if (rtos_get_semaphore(&s_storage.event_sem,
                               BEKEN_WAIT_FOREVER) != BK_OK) {
            continue;
        }
        if (!s_storage.running) {
            break;
        }
        rtos_delay_milliseconds(PT_SD_DEBOUNCE_MS);
        present = pt_sd_present_cb() != 0U;
        if (present) {
            pt_sd_publish_status(PT_SD_STATUS_MOUNTING);
            pt_sd_fs_lock();
            if (pt_sd_mount() == BK_OK) {
                pt_sd_cleanup_parts_in_dir(PT_RECORD_ROOT_DIR);
                (void)pt_sd_rebuild_index();
                pt_sd_fs_unlock();
                pt_sd_publish_status(PT_SD_STATUS_READY);
            } else {
                pt_sd_fs_unlock();
                pt_sd_publish_status(PT_SD_STATUS_ERROR);
            }
        } else {
            pt_sd_publish_status(PT_SD_STATUS_ABSENT);
            pt_sd_fs_lock();
            (void)umount(VFS_SD_0_PATITION_0);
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

/* ---- SD 卡回放：索引查询与文件引用锁 ---- */

bk_err_t pt_sd_storage_query_days(uint32_t *days, size_t max_days,
                                  size_t *out_count)
{
    pt_sd_days_ctx_t ctx = {0};

    if (days == NULL || out_count == NULL || max_days == 0U) {
        return BK_ERR_PARAM;
    }
    if (!pt_sd_storage_is_ready()) {
        return BK_ERR_STATE;
    }
    ctx.days = days;
    ctx.max_days = max_days;
    pt_sd_fs_lock();
    pt_sd_index_foreach(pt_sd_collect_days_cb, &ctx);
    pt_sd_fs_unlock();
    if (ctx.stored > 1U) {
        qsort(days, ctx.stored, sizeof(uint32_t), pt_sd_u32_cmp);
    }
    *out_count = ctx.stored;
    return (ctx.total > ctx.stored) ? BK_ERR_NO_MEM : BK_OK;
}

bk_err_t pt_sd_storage_query_utc_list(uint64_t begin_utc, uint64_t end_utc,
                                      uint32_t *utc_list, size_t max_count,
                                      size_t *out_count)
{
    pt_sd_utc_ctx_t ctx = {0};

    if (utc_list == NULL || out_count == NULL || max_count == 0U ||
        begin_utc > end_utc) {
        return BK_ERR_PARAM;
    }
    if (!pt_sd_storage_is_ready()) {
        return BK_ERR_STATE;
    }
    ctx.list = utc_list;
    ctx.max = max_count;
    ctx.begin = begin_utc;
    ctx.end = end_utc;
    pt_sd_fs_lock();
    pt_sd_index_foreach(pt_sd_collect_utc_cb, &ctx);
    pt_sd_fs_unlock();
    if (ctx.stored > 1U) {
        qsort(utc_list, ctx.stored, sizeof(uint32_t), pt_sd_u32_cmp);
    }
    *out_count = ctx.stored;
    return (ctx.total > ctx.stored) ? BK_ERR_NO_MEM : BK_OK;
}

bk_err_t pt_sd_storage_find_segment(uint64_t utc_start,
                                    char *path, size_t path_size,
                                    pt_record_file_mode_t *mode)
{
    pt_sd_find_ctx_t ctx = {0};

    if (path == NULL || path_size == 0U) {
        return BK_ERR_PARAM;
    }
    if (!pt_sd_storage_is_ready()) {
        return BK_ERR_STATE;
    }
    path[0] = '\0';
    ctx.target = utc_start;
    ctx.path = path;
    ctx.path_size = path_size;
    ctx.mode = mode;
    pt_sd_fs_lock();
    pt_sd_index_foreach(pt_sd_find_seg_cb, &ctx);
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
