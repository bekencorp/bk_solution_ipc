#include "pt_settings.h"

#include <stddef.h>

#include <components/log.h>
#include <os/mem.h>
#include <os/os.h>

#include "bk_ef.h"

#define TAG "pt_cfg"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define PT_CFG_KEY              "pt_cfg"
#define PT_PRESET_KEY           "ptx_preset"
#define PT_CRUISE_KEY           "ptx_cruise"

#define PT_CFG_BLOB_MAGIC       0x5043u   /* 'P','C' */
#define PT_PRESET_BLOB_MAGIC    0x5052u   /* 'P','R' */
#define PT_CRUISE_BLOB_MAGIC    0x504Bu   /* 'P','K' */

/*
 * The read buffer must be larger than the compile-time size of all blobs.
 * bk_get_env_enhance() returns min(buffer length, stored length),
 * so the return value equals the real stored length only if the buffer is large enough;
 * once the return value equals the buffer length, the stored data is abnormal and treated as invalid.
 */
#define PT_ENV_RAW_MAX          128

#define PT_SETTINGS_DEBOUNCE_MS 500
#define PT_SETTINGS_RETRY_MS    1000
#define PT_SETTINGS_TASK_STACK  3072

#define PT_DIRTY_CFG            (1u << 0)
#define PT_DIRTY_PRESET         (1u << 1)
#define PT_DIRTY_CRUISE         (1u << 2)

typedef struct {
    uint16_t magic;
    uint16_t size;
    uint32_t valid_mask;
    uint8_t  slot[PT_CFG_SLOT_NUM];
} __attribute__((packed)) pt_cfg_blob_t;

typedef struct {
    uint16_t magic;
    pt_preset_t preset[PT_PRESET_NUM];
} __attribute__((packed)) pt_preset_blob_t;

typedef struct {
    uint16_t magic;
    uint16_t win[PT_CRUISE_WIN_NUM][2];
} __attribute__((packed)) pt_cruise_blob_t;

typedef struct {
    bool initialized;
    volatile bool running;
    beken_mutex_t lock;
    beken_semaphore_t wake_sem;
    beken_thread_t thread;

    uint8_t slots[PT_CFG_SLOT_NUM];
    pt_preset_t presets[PT_PRESET_NUM];
    pt_cruise_t cruise;

    uint32_t dirty;
    uint32_t last_change_ms;
} pt_settings_ctx_t;

static pt_settings_ctx_t s_settings;

/* Default value table: the index is the slot number; unallocated slots can be filled with 0 (they will never be written to storage) */
static const uint8_t s_slot_defaults[PT_CFG_SLOT_NUM] = {
    [PT_SLOT_RECORD_ENABLE]  = 1,
    [PT_SLOT_RECORD_CLIP_DUR] = 20,
    [PT_SLOT_RECORD_MODE]    = 0,
    [PT_SLOT_OSD_ENABLE]     = 1,
    [PT_SLOT_NIGHT_VISION]   = PT_NIGHT_VISION_AUTO,
    [PT_SLOT_FLIP_ENABLE]    = 0,
    [PT_SLOT_ANTI_FLICKER]   = PT_ANTI_FLICKER_OFF,
    [PT_SLOT_PRIVACY_ENABLE] = 0,
    [PT_SLOT_MOTION_ENABLE]  = 1,
    [PT_SLOT_MOTION_SENS]    = 1,
    [PT_SLOT_SOUND_ENABLE]   = 0,
    [PT_SLOT_SOUND_SENS]     = 0,
    [PT_SLOT_LIGHT_MODE]     = PT_CFG_LIGHT_MODE_AUTO,
    [PT_SLOT_SMART_LIGHT]    = 0,
    [PT_SLOT_SPEAKER_VOLUME] = 80,
    [PT_SLOT_FOLLOW_ENABLE]  = 0,
    [PT_SLOT_ALARM_SOUND]    = 0,
    [PT_SLOT_CRUISE_ENABLE]  = 0,
    [PT_SLOT_CRUISE_MODE]    = 0,
    [PT_SLOT_SIREN_DURATION] = 15,
};

/* Reads a key and returns the real stored length; -1 if absent or abnormal */
static int pt_settings_env_read(const char *key, uint8_t *raw, size_t raw_len)
{
    int got;

    if (raw_len > (size_t)PT_ENV_RAW_MAX) {
        raw_len = (size_t)PT_ENV_RAW_MAX;
    }

    os_memset(raw, 0, raw_len);
    got = bk_get_env_enhance(key, raw, (int)raw_len);
    if (got <= 0) {
        return -1;
    }
    if (got > (int)raw_len) {
        /* Should not happen: the returned length cannot exceed the buffer */
        return -1;
    }

    return got;
}

static void pt_settings_load_cfg(void)
{
    uint8_t raw[PT_ENV_RAW_MAX];
    pt_cfg_blob_t blob;
    int got;
    uint8_t i;

    got = pt_settings_env_read(PT_CFG_KEY, raw, sizeof(raw));
    if (got < 0) {
        LOGI("no saved cfg, use defaults\r\n");
        return;
    }
    if ((size_t)got != sizeof(pt_cfg_blob_t)) {
        LOGW("cfg size mismatch, got=%d expect=%u, use defaults\r\n",
             got, (unsigned int)sizeof(pt_cfg_blob_t));
        return;
    }

    os_memcpy(&blob, raw, sizeof(blob));
    if (blob.magic != PT_CFG_BLOB_MAGIC || blob.size != (uint16_t)got) {
        LOGW("cfg header invalid, magic=0x%04x size=%u\r\n",
             (unsigned int)blob.magic, (unsigned int)blob.size);
        return;
    }

    for (i = 0; i < PT_CFG_SLOT_NUM; i++) {
        if (blob.valid_mask & (1UL << i)) {
            s_settings.slots[i] = blob.slot[i];
        }
    }

    LOGI("cfg loaded, mask=0x%08x\r\n", (unsigned int)blob.valid_mask);
}

static void pt_settings_load_preset(void)
{
    uint8_t raw[PT_ENV_RAW_MAX];
    pt_preset_blob_t blob;
    int got;

    got = pt_settings_env_read(PT_PRESET_KEY, raw, sizeof(raw));
    if (got < 0) {
        return;
    }
    if ((size_t)got != sizeof(pt_preset_blob_t)) {
        LOGW("preset size mismatch, got=%d expect=%u\r\n",
             got, (unsigned int)sizeof(pt_preset_blob_t));
        return;
    }

    os_memcpy(&blob, raw, sizeof(blob));
    if (blob.magic != PT_PRESET_BLOB_MAGIC) {
        LOGW("preset header invalid, magic=0x%04x\r\n",
             (unsigned int)blob.magic);
        return;
    }

    os_memcpy(s_settings.presets, blob.preset, sizeof(s_settings.presets));
}

static void pt_settings_load_cruise(void)
{
    uint8_t raw[PT_ENV_RAW_MAX];
    pt_cruise_blob_t blob;
    int got;

    got = pt_settings_env_read(PT_CRUISE_KEY, raw, sizeof(raw));
    if (got < 0) {
        return;
    }
    if ((size_t)got != sizeof(pt_cruise_blob_t)) {
        LOGW("cruise size mismatch, got=%d expect=%u\r\n",
             got, (unsigned int)sizeof(pt_cruise_blob_t));
        return;
    }

    os_memcpy(&blob, raw, sizeof(blob));
    if (blob.magic != PT_CRUISE_BLOB_MAGIC) {
        LOGW("cruise header invalid, magic=0x%04x\r\n",
             (unsigned int)blob.magic);
        return;
    }

    os_memcpy(s_settings.cruise.win, blob.win, sizeof(s_settings.cruise.win));
}

static void pt_settings_load_all(void)
{
    uint8_t i;

    for (i = 0; i < PT_CFG_SLOT_NUM; i++) {
        s_settings.slots[i] = s_slot_defaults[i];
    }
    os_memset(s_settings.presets, 0, sizeof(s_settings.presets));
    os_memset(&s_settings.cruise, 0, sizeof(s_settings.cruise));

    pt_settings_load_cfg();
    pt_settings_load_preset();
    pt_settings_load_cruise();
}

static bk_err_t pt_settings_write_cfg(const uint8_t *slots)
{
    pt_cfg_blob_t blob;
    int ret;

    os_memset(&blob, 0, sizeof(blob));
    blob.magic = PT_CFG_BLOB_MAGIC;
    blob.size = (uint16_t)sizeof(pt_cfg_blob_t);
    /*
     * Only set bits for allocated slots: free slots must remain 0,
     * otherwise after they are assigned semantics later, old devices would be fixed to 0 instead of the new default.
     */
    blob.valid_mask = (uint32_t)((1ULL << PT_SLOT_ALLOCATED) - 1ULL);
    os_memcpy(blob.slot, slots, PT_CFG_SLOT_NUM);

    ret = bk_set_env_enhance(PT_CFG_KEY, &blob, (int)sizeof(blob));
    if (ret != 0) {
        LOGE("save %s failed: %d\r\n", PT_CFG_KEY, ret);
        return BK_FAIL;
    }

    return BK_OK;
}

static bk_err_t pt_settings_write_preset(const pt_preset_t *presets)
{
    pt_preset_blob_t blob;
    int ret;

    os_memset(&blob, 0, sizeof(blob));
    blob.magic = PT_PRESET_BLOB_MAGIC;
    os_memcpy(blob.preset, presets, sizeof(blob.preset));

    ret = bk_set_env_enhance(PT_PRESET_KEY, &blob, (int)sizeof(blob));
    if (ret != 0) {
        LOGE("save %s failed: %d\r\n", PT_PRESET_KEY, ret);
        return BK_FAIL;
    }

    return BK_OK;
}

static bk_err_t pt_settings_write_cruise(const pt_cruise_t *cruise)
{
    pt_cruise_blob_t blob;
    int ret;

    os_memset(&blob, 0, sizeof(blob));
    blob.magic = PT_CRUISE_BLOB_MAGIC;
    os_memcpy(blob.win, cruise->win, sizeof(blob.win));

    ret = bk_set_env_enhance(PT_CRUISE_KEY, &blob, (int)sizeof(blob));
    if (ret != 0) {
        LOGE("save %s failed: %d\r\n", PT_CRUISE_KEY, ret);
        return BK_FAIL;
    }

    return BK_OK;
}

static bk_err_t pt_settings_flush(void);

static void pt_settings_task(void *arg)
{
    (void)arg;

    while (s_settings.running) {
        /* Idle until a setter actually changes something. */
        (void)rtos_get_semaphore(&s_settings.wake_sem, BEKEN_WAIT_FOREVER);
        if (!s_settings.running) {
            break;
        }

        for (;;) {
            uint32_t dirty;
            int32_t remain;

            rtos_lock_mutex(&s_settings.lock);
            dirty = s_settings.dirty;
            remain = (int32_t)PT_SETTINGS_DEBOUNCE_MS -
                     (int32_t)(rtos_get_time() - s_settings.last_change_ms);
            rtos_unlock_mutex(&s_settings.lock);

            if (dirty == 0) {
                break;
            }
            if (remain > 0) {
                /* Debounce: a new change wakes us early and restarts the window. */
                (void)rtos_get_semaphore(&s_settings.wake_sem, (uint32_t)remain);
                continue;
            }
            if (pt_settings_flush() == BK_OK) {
                break;
            }
            /* Do not spin on a failing flash write. */
            rtos_delay_milliseconds(PT_SETTINGS_RETRY_MS);
        }
    }

    s_settings.thread = NULL;
    rtos_delete_thread(NULL);
}

bk_err_t pt_settings_init(void)
{
    bk_err_t ret;

    if (s_settings.initialized) {
        return BK_OK;
    }

    os_memset(&s_settings, 0, sizeof(s_settings));

    ret = rtos_init_mutex(&s_settings.lock);
    if (ret != BK_OK) {
        LOGE("init mutex failed: %d\r\n", ret);
        return ret;
    }

    ret = rtos_init_semaphore(&s_settings.wake_sem, 1);
    if (ret != BK_OK) {
        LOGE("init semaphore failed: %d\r\n", ret);
        goto fail_lock;
    }

    /* The load phase runs in a single thread, so no locking is needed */
    pt_settings_load_all();
    s_settings.initialized = true;

    s_settings.running = true;
    ret = rtos_create_thread(&s_settings.thread,
                             BEKEN_DEFAULT_WORKER_PRIORITY,
                             "pt_settings",
                             (beken_thread_function_t)pt_settings_task,
                             PT_SETTINGS_TASK_STACK,
                             NULL);
    if (ret != BK_OK) {
        LOGE("create task failed: %d\r\n", ret);
        s_settings.running = false;
        s_settings.initialized = false;
        goto fail_sem;
    }

    LOGI("settings ready\r\n");
    return BK_OK;

fail_sem:
    (void)rtos_deinit_semaphore(&s_settings.wake_sem);
fail_lock:
    (void)rtos_deinit_mutex(&s_settings.lock);
    return ret;
}

uint8_t pt_settings_get_u8(uint8_t slot)
{
    uint8_t value;

    if (!s_settings.initialized || slot >= PT_CFG_SLOT_NUM) {
        return 0;
    }

    rtos_lock_mutex(&s_settings.lock);
    value = s_settings.slots[slot];
    rtos_unlock_mutex(&s_settings.lock);

    return value;
}

bk_err_t pt_settings_set_u8(uint8_t slot, uint8_t value)
{
    bool changed = false;

    if (!s_settings.initialized) {
        return BK_ERR_STATE;
    }
    /* Only allocated slots may be written, preventing free-slot bits from being carried into valid_mask in storage */
    if (slot >= PT_SLOT_ALLOCATED) {
        return BK_ERR_PARAM;
    }

    rtos_lock_mutex(&s_settings.lock);
    if (s_settings.slots[slot] != value) {
        s_settings.slots[slot] = value;
        s_settings.dirty |= PT_DIRTY_CFG;
        s_settings.last_change_ms = rtos_get_time();
        changed = true;
    }
    rtos_unlock_mutex(&s_settings.lock);

    if (changed) {
        (void)rtos_set_semaphore(&s_settings.wake_sem);
    }

    return BK_OK;
}

bk_err_t pt_settings_get_preset(uint8_t index, pt_preset_t *out)
{
    if (!s_settings.initialized || out == NULL || index >= PT_PRESET_NUM) {
        return BK_ERR_PARAM;
    }

    rtos_lock_mutex(&s_settings.lock);
    *out = s_settings.presets[index];
    rtos_unlock_mutex(&s_settings.lock);

    return BK_OK;
}

bk_err_t pt_settings_set_preset(uint8_t index, const pt_preset_t *in)
{
    bool changed = false;

    if (!s_settings.initialized || in == NULL || index >= PT_PRESET_NUM) {
        return BK_ERR_PARAM;
    }

    rtos_lock_mutex(&s_settings.lock);
    if (os_memcmp(&s_settings.presets[index], in, sizeof(pt_preset_t)) != 0) {
        s_settings.presets[index] = *in;
        s_settings.dirty |= PT_DIRTY_PRESET;
        s_settings.last_change_ms = rtos_get_time();
        changed = true;
    }
    rtos_unlock_mutex(&s_settings.lock);

    if (changed) {
        (void)rtos_set_semaphore(&s_settings.wake_sem);
    }

    return BK_OK;
}

bk_err_t pt_settings_get_cruise(pt_cruise_t *out)
{
    if (!s_settings.initialized || out == NULL) {
        return BK_ERR_PARAM;
    }

    rtos_lock_mutex(&s_settings.lock);
    *out = s_settings.cruise;
    rtos_unlock_mutex(&s_settings.lock);

    return BK_OK;
}

bk_err_t pt_settings_set_cruise(const pt_cruise_t *in)
{
    bool changed = false;

    if (!s_settings.initialized || in == NULL) {
        return BK_ERR_PARAM;
    }

    rtos_lock_mutex(&s_settings.lock);
    if (os_memcmp(&s_settings.cruise, in, sizeof(pt_cruise_t)) != 0) {
        s_settings.cruise = *in;
        s_settings.dirty |= PT_DIRTY_CRUISE;
        s_settings.last_change_ms = rtos_get_time();
        changed = true;
    }
    rtos_unlock_mutex(&s_settings.lock);

    if (changed) {
        (void)rtos_set_semaphore(&s_settings.wake_sem);
    }

    return BK_OK;
}

static bk_err_t pt_settings_flush(void)
{
    uint8_t slots[PT_CFG_SLOT_NUM];
    pt_preset_t presets[PT_PRESET_NUM];
    pt_cruise_t cruise;
    uint32_t dirty;
    bk_err_t ret = BK_OK;

    if (!s_settings.initialized) {
        return BK_ERR_STATE;
    }

    /* Take a snapshot and clear the dirty flags under the lock, then perform the flash write outside the lock to avoid holding it for long */
    rtos_lock_mutex(&s_settings.lock);
    dirty = s_settings.dirty;
    os_memcpy(slots, s_settings.slots, sizeof(slots));
    os_memcpy(presets, s_settings.presets, sizeof(presets));
    cruise = s_settings.cruise;
    s_settings.dirty = 0;
    rtos_unlock_mutex(&s_settings.lock);

    if (dirty == 0) {
        return BK_OK;
    }

    if ((dirty & PT_DIRTY_CFG) != 0 && pt_settings_write_cfg(slots) != BK_OK) {
        ret = BK_FAIL;
    }
    if ((dirty & PT_DIRTY_PRESET) != 0 &&
        pt_settings_write_preset(presets) != BK_OK) {
        ret = BK_FAIL;
    }
    if ((dirty & PT_DIRTY_CRUISE) != 0 &&
        pt_settings_write_cruise(&cruise) != BK_OK) {
        ret = BK_FAIL;
    }

    /* Restore the dirty flags if the write fails, leaving them for the next round to retry */
    if (ret != BK_OK) {
        rtos_lock_mutex(&s_settings.lock);
        s_settings.dirty |= dirty;
        rtos_unlock_mutex(&s_settings.lock);
        (void)rtos_set_semaphore(&s_settings.wake_sem);
    }

    return ret;
}

bk_err_t pt_settings_reset_defaults(void)
{
    uint8_t i;

    if (!s_settings.initialized) {
        return BK_ERR_STATE;
    }

    (void)bk_set_env_enhance(PT_CFG_KEY, NULL, 0);
    (void)bk_set_env_enhance(PT_PRESET_KEY, NULL, 0);
    (void)bk_set_env_enhance(PT_CRUISE_KEY, NULL, 0);

    rtos_lock_mutex(&s_settings.lock);
    for (i = 0; i < PT_CFG_SLOT_NUM; i++) {
        s_settings.slots[i] = s_slot_defaults[i];
    }
    os_memset(s_settings.presets, 0, sizeof(s_settings.presets));
    os_memset(&s_settings.cruise, 0, sizeof(s_settings.cruise));
    s_settings.dirty = 0;
    rtos_unlock_mutex(&s_settings.lock);

    LOGI("reset to defaults\r\n");
    return BK_OK;
}
