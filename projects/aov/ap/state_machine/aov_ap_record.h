#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Motion-event recording measurement path: hot-open the ISP MP channel, bring
 * the H.264 encoder up and bond it to the flexa stream, then consume encoded
 * frames just to time them. Nothing is written to storage yet.
 *
 * motion_us is the AON RTC stamp of the moment motion was confirmed; all the
 * reported segments are measured against it and against each other. */
int aov_ap_record_start(uint64_t motion_us);

/* Unbind, stop the encoder and log the AP_EVENT/AP_ENC summary. Safe to call
 * when recording never started (no-op). */
int aov_ap_record_stop(void);

bool aov_ap_record_active(void);

/* AON RTC us of the first encoded I frame of the current/last event (0 = none). */
uint64_t aov_ap_record_first_idr_us(void);

#ifdef __cplusplus
}
#endif
