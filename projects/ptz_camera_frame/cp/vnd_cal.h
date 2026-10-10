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

/*
 * The CP side is shared with ptz_camera verbatim (see cp/CMakeLists.txt), but
 * cp/components/bk_init/bk_init.c includes "vnd_cal.h" through the build
 * system's implicit -I<project>/cp, which only ever points at this directory.
 * Forward to the real header instead of keeping a second copy of the
 * calibration tables in sync.
 */

#pragma once

#include "../../ptz_camera/cp/vnd_cal.h"
