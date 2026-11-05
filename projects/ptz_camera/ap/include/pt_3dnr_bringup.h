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
 * Called by doorbell_camera_turn_on() and smart_ipc_h264_attach() when 3DNR
 * mode is enabled: creates a frame-mode H264 encoder fed by the line-interrupt
 * 3DNR assembler, which takes over the ISP MP channel.
 *
 * The names are fixed by components/smart_ipc/src/doorbell_devices.c, which
 * declares and calls them from its CONFIG_PTZ_CAMERA_3DNR_SUPPORT branches. Do
 * not rename them to match this project.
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

/**
 * @brief Get the RAM-only 3DNR mode flag (session-level pipeline selection).
 *
 * Read once per camera turn-on by doorbell_devices.c; false (default) keeps
 * the stock flexa encoder path, true builds the 3DNR frame path. The value is
 * restored from the persisted registration config by pt_3dnr_load_from_env().
 */
bool pt_3dnr_mode_enabled(void);

/**
 * @brief Set the 3DNR mode flag (takes effect at the next camera session).
 *
 * Does not touch a running pipeline: a live preview keeps the pipeline it was
 * started with. Set from the "pt_dnr mode on|off" CLI command.
 */
void pt_3dnr_mode_set(bool enabled);

/**
 * @brief Reload the 3DNR mode flag from the persisted registration config.
 *
 * Called before each camera session starts, so the pipeline selected here is
 * the one provisioned at registration time. Missing config falls back to the
 * stock path.
 */
void pt_3dnr_load_from_env(void);

/** @brief Register the project-local pt_dnr command. */
int pt_3dnr_cli_init(void);

#ifdef __cplusplus
}
#endif
