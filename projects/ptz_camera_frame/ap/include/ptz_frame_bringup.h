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

/**
 * @brief Project-local frame-mode codec + NDR bond bring-up.
 *
 * Replaces app_h264e_turn_on() + bk_flexa_isp_h264e_bond_start() for this
 * project: creates a frame-mode H264 encoder fed by the line-interrupt 3DNR
 * assembler, which takes over the ISP MP channel.
 *
 * The name is fixed by components/smart_ipc/src/doorbell_devices.c, which
 * declares and calls it from its CONFIG_PT_MP_H264_FRAME_MODE branch. Do not
 * rename it to match this project.
 *
 * Call after the MP camera has been turned on in flexa (line) mode.
 *
 * @return BK_OK on success.
 */
int pt_camera_frame_codec_bond_start(void);

/**
 * @brief Symmetric teardown: stop the assembler, then the encoder.
 * @return BK_OK on success.
 */
int pt_camera_frame_codec_bond_stop(void);

/** @brief Register the project-local pt_dnr command. */
int ptz_camera_frame_cli_init(void);

#ifdef __cplusplus
}
#endif
