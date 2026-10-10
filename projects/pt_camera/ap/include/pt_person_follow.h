#pragma once

#include <stdbool.h>

#include "pt_person_detect.h"

#ifdef __cplusplus
extern "C" {
#endif

void pt_person_follow_set_manual_override(bool enabled);
void pt_person_follow_update(const pt_person_detect_result_t *result);
void pt_person_follow_stop(void);

#ifdef __cplusplus
}
#endif
