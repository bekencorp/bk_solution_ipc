#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "pt_person_detect.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Manual PTZ override: while true, auto follow is suspended
 * (manual takes priority, existing semantics kept) */
void pt_person_follow_set_manual_override(bool enabled);

/* Mode B (person follow): driven by NPU detection result, box[0] center */
void pt_person_follow_update(const pt_person_detect_result_t *result);

/* Mode A (motion follow): driven by the frame-diff centroid.
 * Coordinates are Q7 (0..512, screen center 256), x rightward,
 * y downward; valid=false means no valid motion target this frame. */
void pt_person_follow_update_motion(uint32_t centroid_x_q7,
                                    uint32_t centroid_y_q7,
                                    bool valid);

/* Returns true while inside a follow pulse settle tail
 * (used by the monitor task for self-interference gating) */
bool pt_person_follow_in_settle(void);

/* Gating: only clears the sample window, does not touch the motor
 * (the image centroid is meaningless while the motor moves) */
void pt_person_follow_suspend(void);

void pt_person_follow_stop(void);

#ifdef __cplusplus
}
#endif
