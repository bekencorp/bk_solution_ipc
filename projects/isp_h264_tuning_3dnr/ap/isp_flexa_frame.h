#pragma once

#include <stdint.h>
#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Notification that one complete NV12 frame has been assembled.
 *
 * Raised from the assembler worker thread, not from the ISP ISR. The buffer
 * stays owned by the consumer until isp_flexa_frame_release() is called, so a
 * consumer that forgets to release stalls the pipeline instead of getting a
 * buffer overwritten underneath it.
 */
typedef void (*isp_flexa_frame_ready_cb_t)(uint8_t *frame, uint32_t length,
                                           uint32_t sequence, void *user_data);

/**
 * @brief Start assembling full frames out of the ISP MP flexa ring buffer.
 *
 * The ISP channel must already be open in flexa (line) mode. Every 16-line
 * macro-block interrupt copies one ring segment into the frame being filled;
 * the frame-end interrupt publishes it to the worker thread.
 *
 * @param isp_handle ISP handle from app_isp_handle_get()
 * @param cb frame-ready notification, may not be NULL
 * @param user_data opaque pointer handed back to cb
 */
bk_err_t isp_flexa_frame_start(void *isp_handle, isp_flexa_frame_ready_cb_t cb, void *user_data);

bk_err_t isp_flexa_frame_stop(void);

/** @brief Hand the published frame back to the assembler. */
void isp_flexa_frame_release(void);

/** @brief Frame buffer by index, valid while the assembler is started. */
uint8_t *isp_flexa_frame_buffer(uint8_t index);

/** @brief Assembled frame size in bytes (NV12, width * height * 3 / 2). */
uint32_t isp_flexa_frame_size(void);

#ifdef __cplusplus
}
#endif
