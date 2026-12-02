#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Drop the cached previous-frame mean before a new comparison chain starts. */
void aov_ap_motion_begin_cycle(void);
int aov_ap_motion_capture_gray(void *user_data, uint8_t *dst, uint32_t size);
int aov_ap_motion_detect(void *user_data,
                         const uint8_t *previous,
                         const uint8_t *current,
                         uint16_t width,
                         uint16_t height,
                         bool *motion);
/* NV12 bytes of one SP frame. */
uint32_t aov_ap_motion_sp_frame_size(void);
void aov_ap_motion_sp_geometry(uint16_t *width, uint16_t *height);
/* Pop one SP frame into dst, then hand the ISP buffer back. */
int aov_ap_motion_copy_sp_frame(uint8_t *dst, uint32_t size);
/* Costs of the last bring-up, for the per-cycle timing log. */
uint64_t aov_ap_motion_last_open_us(void);
uint64_t aov_ap_motion_last_frame_us(void);
void aov_ap_motion_stage_mark_resume(void);
/* Hand exposure control back to ISP AE (motion confirmed / image unusable). */
int aov_ap_motion_resume_ae(void);
int aov_ap_motion_stop(void *user_data);

#ifdef __cplusplus
}
#endif
