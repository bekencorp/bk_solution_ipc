#ifndef _ISP_H264_TUNING_DEVICE_H_
#define _ISP_H264_TUNING_DEVICE_H_

#include <driver/gpio.h>

/*
 * Device hardware adaptation, controlled by the Kconfig option
 * ISP_H264_TUNING_DEVICE_PTZ_CAMERA:
 *   1: adapt to the ptz_camera device hardware (default)
 *   0: keep the original isp_h264_tuning hardware configuration
 */
#if CONFIG_ISP_H264_TUNING_DEVICE_PTZ_CAMERA

#define ISP_H264_TUNING_DEVICE_NAME         "ptz_camera"
#define ISP_H264_TUNING_MIPI_PIN_SCL        GPIO_64
#define ISP_H264_TUNING_MIPI_PIN_SDA        GPIO_65
#define ISP_H264_TUNING_MIPI_PIN_RESET      GPIO_60
#define ISP_H264_TUNING_MIPI_PIN_XCLK       GPIO_59
#define ISP_H264_TUNING_MIPI_HMIRROR        1
#define ISP_H264_TUNING_VIDEO_WIDTH         1920
#define ISP_H264_TUNING_VIDEO_HEIGHT        1080
#define ISP_H264_TUNING_VIDEO_FPS           20

#else

#define ISP_H264_TUNING_DEVICE_NAME         "isp_h264_tuning"
#define ISP_H264_TUNING_MIPI_PIN_SCL        GPIO_69
#define ISP_H264_TUNING_MIPI_PIN_SDA        GPIO_70
#define ISP_H264_TUNING_MIPI_PIN_RESET      GPIO_71
#define ISP_H264_TUNING_MIPI_PIN_XCLK       GPIO_59
#define ISP_H264_TUNING_MIPI_HMIRROR        0
#define ISP_H264_TUNING_VIDEO_WIDTH         2304
#define ISP_H264_TUNING_VIDEO_HEIGHT        1296
#define ISP_H264_TUNING_VIDEO_FPS           20

#endif

#endif /* _ISP_H264_TUNING_DEVICE_H_ */
