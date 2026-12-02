// Copyright 2020-2021 Beken
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include "app_camera_types.h"
#include <components/bk_isp_camera_types.h>
#include <components/bk_camera_sensor.h>
#include <common/avdk_pixel_types.h>
#include "avdk_error.h"

#define APP_ISP_MP_CHN_ID 0
#define APP_ISP_SP_CHN_ID 1

int app_isp_camera_turn_off(void);
bool app_isp_camera_state_get(void);
int app_isp_camera_soft_reset(void);
void *app_isp_handle_get(void);
bk_isp_camera_ctlr_handle_t app_isp_camera_ctlr_handle_get(void);
bk_camera_sensor_handle_t app_isp_camera_sensor_handle_get(void);
int app_isp_mipi_camera_turn_on(const camera_board_config_t *config);
int app_isp_mipi_camera_sp_turn_on(const camera_board_config_t *config);
int app_isp_camera_sp_prepare(const camera_board_config_t *config);
/* Keep-alive fast wake-up: sensor stays powered across AP power-off. */
int app_camera_keepalive_enable(bool enable);
int app_isp_camera_sp_prepare_fast(const camera_board_config_t *config);
int app_camera_keepalive_release(void);
int app_isp_dvp_camera_turn_on(camera_parameters_ext_t *paramters);
int app_isp_camera_sp_channel_turn_on(const camera_board_config_t *config);
int app_isp_camera_mp_channel_turn_on(const camera_board_config_t *config);
avdk_err_t app_isp_camera_sp_snapshot_channel_ensure(uint16_t width, uint16_t height);
int app_isp_camera_channel_read(uint8_t channel ,uint8_t *frame, uint32_t size, uint32_t timeout);
int app_isp_camera_set_sensor_init_exposure(uint32_t exposure);
int app_isp_camera_query_exposure_info(
    bk_isp_camera_exposure_info_t *info);

int app_isp_dual_camera_turn_on(camera_parameters_ext_t *paramters);
int app_isp_dual_camera_port_change();
int app_isp_dual_dvp_on(camera_parameters_ext_t *paramters);

int app_uvc_turn_on(camera_parameters_ext_t *paramters);
int app_uvc_turn_off(uint8_t port_id);



int app_camera_board_config_set(camera_board_config_t *config);
camera_board_config_t *app_camera_board_config_get(void);

/* Update sensor mirror/flip; applied at once when the sensor is running,
 * otherwise only remembered for the next turn-on. */
avdk_err_t app_camera_set_mirror_flip(bool hmirror, bool vflip);

/* Board-level sensor AVDD hook; weak no-op, overridden by projects that need
 * an extra rail. */
void app_camera_board_sensor_avdd_set(bool on);

/**
 * @brief Vote MIPI camera AuxLDOs (1.8V iovdd + 1.2V dvdd) on/off.
 *
 * Only MIPI sensors on this board need these two rails. DVP/UVC paths must NOT
 * call this helper. This is the single owner of PM_AUXLDO_USER_CAMERA; higher
 * layers MUST NOT vote PM_AUXLDO_USER_CAMERA themselves to avoid double voting.
 */
avdk_err_t app_mipi_camera_power_enable(bool enable);

#ifdef __cplusplus
}
#endif
