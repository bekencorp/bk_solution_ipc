#pragma once

#include <stdint.h>

/*
 * Bring-up switches. Flip to 1 in this header to enable; editing it only
 * rebuilds the files that include it, no Kconfig regeneration or clean.
 */
#ifndef AOV_DEBUG_IO
#define AOV_DEBUG_IO      0
#endif
#ifndef AOV_DEBUG_TIMER
#define AOV_DEBUG_TIMER   0
#endif
/* Bring-up aid: report "motion" for the first N comparisons of a cycle so the
 * event path (MP hot-open + H.264 encode) can be measured on a static scene.
 * 0 = off. */
#ifndef AOV_DEBUG_FORCE_MOTION_FRAMES
#define AOV_DEBUG_FORCE_MOTION_FRAMES  0
#endif

#if AOV_DEBUG_IO
#include <soc/soc.h>

/* 32 = wake / AP teardown / CP power-down, 33 = frame wait / gray
 * conversion, 34 = frame difference. GPIO32 carries two pulses: pulse 1 =
 * CP RTC tick -> AP app_resume, pulse 2 = app_resume -> camera_open()
 * returned (sensor + ISP config and stream start merged in one pulse; the
 * finer cfg/start boundaries are software stamps in AP_STAGE). */
#define AOV_DBG_WAKE_WINDOW_START()    GPIO_UP(32)   // pulse 1: CP RTC tick -> AP app_resume; pulse 2 (after STAGE): app_resume -> camera_open returned
#define AOV_DBG_WAKE_WINDOW_END()      GPIO_DOWN(32)

/* Low gap between the two wake pulses. 1 ms is enough to separate them on a
 * 1 ms/div timebase; set it to 0 to measure with a faster timebase. */
#ifndef AOV_DBG_WAKE_SPLIT_GAP_MS
#define AOV_DBG_WAKE_SPLIT_GAP_MS      (0)
#endif

/* Close the current pulse, hold the line low, then re-open it as the next
 * pulse: CP tick -> AP app_resume -> camera_open returned. No extra IO. */
#define AOV_DBG_WAKE_WINDOW_SPLIT()    do { \
        GPIO_DOWN(32); \
        rtos_delay_milliseconds(AOV_DBG_WAKE_SPLIT_GAP_MS); \
        GPIO_UP(32); \
    } while (0)

/* Cut the wake window at app_resume: pulse 1 = CP tick -> AP app_resume
 * (T1), pulse 2 = app_resume -> camera_open() returned (T2 + T3). */
#define AOV_DBG_WAKE_STAGE()           AOV_DBG_WAKE_WINDOW_SPLIT()

#define AOV_DBG_AP_OFF_START()         GPIO_UP(32)   // AP teardown: raised before stop_all(), lowered after POWERDOWN_READY is sent; ~10 ms
#define AOV_DBG_AP_OFF_END()           GPIO_DOWN(32)

#define AOV_DBG_AP_POWERDOWN_START()   GPIO_UP(32)   // CP power-down: raised before pl_power_down_host(), lowered once AP is physically off; 2 ms~250 ms, typically 30~60 ms (AP ack wait + CP sleep IO)
#define AOV_DBG_AP_POWERDOWN_END()     GPIO_DOWN(32)

#define AOV_DBG_FRAME_READ_START()     GPIO_UP(33)
#define AOV_DBG_FRAME_READ_END()       GPIO_DOWN(33)

#define AOV_DBG_GRAY_CONV_START()      GPIO_UP(33)
#define AOV_DBG_GRAY_CONV_END()        GPIO_DOWN(33)

#define AOV_DBG_FRAME_DIFF_START()     GPIO_UP(34)
#define AOV_DBG_FRAME_DIFF_END()       GPIO_DOWN(34)

#define AOV_DBG_PINS_INIT_LOW()        do { \
        for (uint32_t i = 32; i <= 39; i++) { \
            GPIO_DOWN(i); \
        } \
    } while (0)
#else
#define AOV_DBG_WAKE_WINDOW_START()    ((void)0)
#define AOV_DBG_WAKE_WINDOW_END()      ((void)0)
#define AOV_DBG_WAKE_WINDOW_SPLIT()    ((void)0)
#define AOV_DBG_WAKE_STAGE()           ((void)0)
#define AOV_DBG_AP_OFF_START()         ((void)0)
#define AOV_DBG_AP_OFF_END()           ((void)0)
#define AOV_DBG_AP_POWERDOWN_START()   ((void)0)
#define AOV_DBG_AP_POWERDOWN_END()     ((void)0)
#define AOV_DBG_FRAME_READ_START()     ((void)0)
#define AOV_DBG_FRAME_READ_END()       ((void)0)
#define AOV_DBG_GRAY_CONV_START()      ((void)0)
#define AOV_DBG_GRAY_CONV_END()        ((void)0)
#define AOV_DBG_FRAME_DIFF_START()     ((void)0)
#define AOV_DBG_FRAME_DIFF_END()       ((void)0)
#define AOV_DBG_PINS_INIT_LOW()        ((void)0)
#endif

/* Microseconds to milliseconds with one decimal place. */
#define AOV_US_TO_MS_DEC(us) \
    (unsigned)((uint64_t)(us) / 1000u), \
    (unsigned)(((uint64_t)(us) % 1000u) / 100u)
