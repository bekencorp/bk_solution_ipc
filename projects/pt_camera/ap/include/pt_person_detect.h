#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PT_PERSON_DETECT_MAX_BOXES 32
#define PT_PERSON_INPUT_WIDTH      (320u)
#define PT_PERSON_INPUT_HEIGHT     (180u)
#define PT_PERSON_INPUT_GRAY_BYTES (PT_PERSON_INPUT_WIDTH * PT_PERSON_INPUT_HEIGHT)

typedef struct {
    float x;
    float y;
    float w;
    float h;
    float score;
} pt_person_detect_box_t;

typedef struct {
    uint32_t frame_id;
    uint32_t timestamp_ms;
    uint16_t width;
    uint16_t height;
    uint8_t detected;
    uint8_t count;
    pt_person_detect_box_t boxes[PT_PERSON_DETECT_MAX_BOXES];
} pt_person_detect_result_t;

bk_err_t pt_person_detect_init(void);
bk_err_t pt_person_detect_deinit(void);
bk_err_t pt_person_detect_run_frame(const uint8_t *frame, uint32_t frame_len,
                                    pt_person_detect_result_t *result);
bk_err_t pt_person_detect_get_result(pt_person_detect_result_t *result);

bool pt_person_detect_is_inited(void);
bool pt_person_detect_is_enabled(void);
bk_err_t pt_person_detect_set_enabled(bool enabled);

#ifdef __cplusplus
}
#endif
