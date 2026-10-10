#ifndef VIDEO_OSD_H
#define VIDEO_OSD_H

#include <stdint.h>
#include <components/avdk_utils/avdk_error.h>
#include <components/bk_encode/bk_h264_encode_ctlr.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float x;
    float y;
    float w;
    float h;
    float score;
} video_osd_box_t;

avdk_err_t video_osd_time_on(bk_h264_encode_ctlr_handle_t enc, const char *datetime);
void video_osd_time_off(void);

/**
 * Draw up to three detection boxes. Coordinates are in the source image space
 * and are scaled to the encoded destination image. Time OSD (slot 0) wins when
 * a box shares a hardware CTB with it.
 */
avdk_err_t video_osd_boxes_update(const video_osd_box_t *boxes, uint32_t count,
                                  uint32_t src_width, uint32_t src_height,
                                  uint32_t dst_width, uint32_t dst_height);
void video_osd_boxes_clear(void);

#ifdef __cplusplus
}
#endif

#endif
