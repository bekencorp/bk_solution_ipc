#ifndef VIDEO_OSD_H
#define VIDEO_OSD_H

#include <components/avdk_utils/avdk_error.h>
#include <components/bk_encode/bk_h264_encode_ctlr.h>

#ifdef __cplusplus
extern "C" {
#endif

avdk_err_t video_osd_time_on(bk_h264_encode_ctlr_handle_t enc, const char *datetime);
void video_osd_time_off(void);

/* Draw switch; keeps the refresh timer and timestamp base alive. */
void video_osd_set_draw_enabled(bool enabled);

#ifdef __cplusplus
}
#endif

#endif
