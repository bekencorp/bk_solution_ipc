#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Capability IDs start at 1 and are contiguous, bit = ID - 1.
 * New capabilities may only be appended after the current highest ID; never
 * insert in the middle and never reuse an ID */
#define DOORBELL_CAP_PREVIEW                1
#define DOORBELL_CAP_PLAYBACK               2
#define DOORBELL_CAP_PLAYBACK_SPEED         3
#define DOORBELL_CAP_PLAYBACK_AUDIO         4
#define DOORBELL_CAP_TWO_WAY_AUDIO          5
#define DOORBELL_CAP_RECORD_ENABLE          6
#define DOORBELL_CAP_RECORD_MODE            7
#define DOORBELL_CAP_EVENT_CLIP_DURATION    8
#define DOORBELL_CAP_STORAGE_INFO           9
#define DOORBELL_CAP_STORAGE_FORMAT         10
#define DOORBELL_CAP_STORAGE_EJECT          11
/* ID kept from the retired delete-by-day capability; the bit now means
 * "storage clip delete" (doorbell.storage.deleteClips). */
#define DOORBELL_CAP_STORAGE_DELETE_CLIP    12
#define DOORBELL_CAP_PTZ_MOVE               13
#define DOORBELL_CAP_PTZ_FOLLOW             14
#define DOORBELL_CAP_PTZ_PRESET             15
#define DOORBELL_CAP_PTZ_CRUISE             16
#define DOORBELL_CAP_IMAGE_OSD              17
#define DOORBELL_CAP_IMAGE_NIGHT_VISION     18
#define DOORBELL_CAP_IMAGE_FLIP             19
#define DOORBELL_CAP_IMAGE_ANTI_FLICKER     20
#define DOORBELL_CAP_MOTION_DETECTION       21
#define DOORBELL_CAP_MOTION_AREA            22
#define DOORBELL_CAP_SOUND_DETECTION        23
#define DOORBELL_CAP_SIREN                  24
#define DOORBELL_CAP_ALARM_SOUND            25
#define DOORBELL_CAP_LIGHT_CONTROL          26
#define DOORBELL_CAP_SPEAKER_VOLUME         27
#define DOORBELL_CAP_DEVICE_REBOOT          28
#define DOORBELL_CAP_STORAGE_DOWNLOAD       29
#define DOORBELL_CAP_IMAGE_PRIVACY          30
#define DOORBELL_CAP_PTZ_CALIBRATION        31

/* bitmap is a string[]; each word holds 32 entries: bit = (ID-1) % 32,
 * word = (ID-1) / 32. Only 1 word (31 entries) is used today; 4 words
 * (128 entries) are reserved so future capabilities only append IDs without
 * changing the protocol. */
#define DOORBELL_CAP_MAX_WORD_COUNT         4
#define DOORBELL_CAP_MAX_COUNT              (DOORBELL_CAP_MAX_WORD_COUNT * 32)

typedef struct {
    uint16_t    id;           /* capability ID, 1..DOORBELL_CAP_MAX_COUNT */
    bool        supported;    /* false: the bit stays 0 and this entry's options are not sent */
    const char *options_json; /* NULL means no parameters; otherwise a JSON object shaped as {"values":...} */
} doorbell_capability_t;

/* Register the capability table (the table is static const and is not copied).
 * The JSON fragment needed by lanPreviewReady is generated once here, so the
 * runtime path is read-only. */
bk_err_t doorbell_capabilities_register(const doorbell_capability_t *table,
                                        uint32_t count);

/* Return the pre-generated fragment, which starts with a comma:
 * ,"bitmap":["0x0100305F"],"options":[{"id":3,...}]
 * Returns NULL when registration did not succeed. The returned pointer refers
 * to read-only static memory; the caller must not modify or free it. */
const char *doorbell_capabilities_fragment(void);

#ifdef __cplusplus
}
#endif
