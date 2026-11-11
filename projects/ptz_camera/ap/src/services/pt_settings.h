#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Configuration persistence layer. Storage only, no business logic.
 *
 * Layout: three independent keys, all fixed length and never extended.
 *   pt_cfg        40 B   magic + size + valid_mask + slot[32]
 *   ptx_preset    22 B   magic + preset[4]
 *   ptx_cruise    18 B   magic + win[4][2]
 *
 * Compatibility: no version field. Each key carries its own magic and length;
 * a length that differs from the compile-time sizeof is treated as invalid and
 * all values fall back to defaults.
 * New scalars may only take a free slot number. Never insert, reorder or reuse
 * an existing slot number.
 */

/* Total scalar slots, fixed at 32 to match the 32 bits of valid_mask */
#define PT_CFG_SLOT_NUM        32

/*
 * Number of allocated slots. Only these 19 bits are set when writing to flash,
 * bits [19, 32) stay 0. When a later firmware assigns a meaning to one of the
 * free slots, those bits read back as 0 from old data, so the new default is
 * used instead of a value frozen to 0.
 * Adding a field only needs +1 here plus a default in the table; the struct
 * itself does not change.
 */
#define PT_SLOT_ALLOCATED      19

#define PT_PRESET_NUM          4
#define PT_CRUISE_WIN_NUM      4

/* ---------------------------------------------------------------
 * Scalar slot numbers: once assigned they are permanent.
 * Never change them and never reuse them.
 * --------------------------------------------------------------- */
#define PT_SLOT_RECORD_ENABLE      0   /* 0/1, default 1 */
#define PT_SLOT_RECORD_CLIP_DUR    1   /* 10/20/30 s, default 20 */
#define PT_SLOT_RECORD_MODE        2   /* 0 event / 1 continuous, default 0 */
#define PT_SLOT_OSD_ENABLE         3   /* 0/1, default 1 */
#define PT_SLOT_NIGHT_VISION       4   /* 0 auto / 1 on / 2 off, default 0 */
#define PT_SLOT_FLIP_ENABLE        5   /* 0 off / 1 180 deg / 2 left-right mirror, default 0 */
#define PT_SLOT_ANTI_FLICKER       6   /* 0 off / 1 50Hz / 2 60Hz, default 0 */
#define PT_SLOT_PRIVACY_ENABLE     7   /* 0/1, default 0 */
#define PT_SLOT_MOTION_ENABLE      8   /* 0/1, default 1 */
#define PT_SLOT_MOTION_SENS        9   /* 0 low / 1 mid / 2 high, default 1 */
#define PT_SLOT_SOUND_ENABLE      10   /* 0/1, default 0 */
#define PT_SLOT_SOUND_SENS        11   /* 0 low / 1 high, default 0 */
#define PT_SLOT_LIGHT_MODE        12   /* 0 auto / 1 on / 2 off, default 0 */
#define PT_SLOT_SMART_LIGHT       13   /* 0/1, default 0 */
#define PT_SLOT_SPEAKER_VOLUME    14   /* 0..100 step 10, default 80 */
#define PT_SLOT_FOLLOW_ENABLE     15   /* 0/1, default 0 */
#define PT_SLOT_ALARM_SOUND       16   /* 0/1, default 0 */
#define PT_SLOT_CRUISE_ENABLE     17   /* 0/1, default 0 */
#define PT_SLOT_CRUISE_MODE       18   /* 0 panorama / 1 preset, default 0 */
/* 19..31 free, reserved for future scalars */

/* Enum values match the app protocol: store the protocol enum, not the physical
 * value (never store 50/60) */
typedef enum {
    PT_NIGHT_VISION_AUTO = 0,
    PT_NIGHT_VISION_ON   = 1,
    PT_NIGHT_VISION_OFF  = 2,
} pt_night_vision_t;

typedef enum {
    PT_ANTI_FLICKER_OFF  = 0,
    PT_ANTI_FLICKER_50HZ = 1,
    PT_ANTI_FLICKER_60HZ = 2,
} pt_anti_flicker_t;

/* Note: the cfg_ prefix avoids a name clash with pt_light_mode_t from
 * pt_light_service.h (day / night / smart white light, the runtime business
 * state). The two are different concepts. */
typedef enum {
    PT_CFG_LIGHT_MODE_AUTO = 0,
    PT_CFG_LIGHT_MODE_ON   = 1,
    PT_CFG_LIGHT_MODE_OFF  = 2,
} pt_cfg_light_mode_t;

typedef struct {
    uint8_t  used;   /* 0 empty / 1 stored */
    uint16_t pan;    /* motor pan coordinate, range defined by pt_motor */
    uint16_t tilt;   /* motor tilt coordinate */
} __attribute__((packed)) pt_preset_t;

typedef struct {
    uint16_t win[PT_CRUISE_WIN_NUM][2];   /* [i][0] start, [i][1] end, minute of day 0..1439 */
} pt_cruise_t;

/* Load from flash into RAM. Returns BK_OK even on failure, falling back to
 * defaults internally, so startup is never blocked. */
bk_err_t pt_settings_init(void);

/* Read a scalar slot. Returns 0 when not initialized or the slot is out of range. */
uint8_t pt_settings_get_u8(uint8_t slot);

/* Write a scalar slot. Only [0, PT_SLOT_ALLOCATED) is writable. An unchanged
 * value is not marked dirty. */
bk_err_t pt_settings_set_u8(uint8_t slot, uint8_t value);

bk_err_t pt_settings_get_preset(uint8_t index, pt_preset_t *out);
bk_err_t pt_settings_set_preset(uint8_t index, const pt_preset_t *in);

bk_err_t pt_settings_get_cruise(pt_cruise_t *out);
bk_err_t pt_settings_set_cruise(const pt_cruise_t *in);

/*
 * Write pending changes immediately (synchronous, runs on the caller thread).
 * The background task already debounces for 500 ms, so normal business flows
 * do not need to call this. Use it only when the reply must follow a completed
 * flash write; note that it blocks the calling thread.
 */
bk_err_t pt_settings_flush(void);

/* Delete all three keys and restore defaults, for factory reset. */
bk_err_t pt_settings_reset_defaults(void);

#ifdef __cplusplus
}
#endif
