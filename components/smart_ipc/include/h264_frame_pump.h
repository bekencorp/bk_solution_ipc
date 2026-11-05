#pragma once

#include <stdbool.h>
#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

bk_err_t h264_frame_pump_start(void);
bk_err_t h264_frame_pump_stop(void);
bool h264_frame_pump_is_running(void);

#ifdef __cplusplus
}
#endif
