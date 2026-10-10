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

#include <stdint.h>
#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Largest single transfer; the hardware xsize field is 16 bits. */
#define PT_DMA_COPY_MAX_SIZE 65535U

typedef enum {
	/** Spin until the channel is idle BEFORE programming the new transfer. */
	PT_DMA_COPY_CHECK_IDLE = 1 << 0,
	/** Spin until this transfer has retired before returning. */
	PT_DMA_COPY_BLOCKING   = 1 << 1,
} pt_dma_copy_flag_t;

/**
 * @brief Reserve HPDMA channel 0 for the line-ISR history prefetch.
 *
 * The line-interrupt 3DNR path cannot use bk_hpdma_init() per transfer: it runs
 * directional cache maintenance over the whole transfer every time, which this
 * path does not need and cannot afford at a 470us cadence. So the channel is
 * reserved through the driver (which also brings up the controller and votes
 * BAKP_DMA0/1 power on) and the kick itself is done by register writes.
 *
 * Must be called from task context before arming the ISP interrupts.
 */
bk_err_t pt_dma_copy_open(void);

/** @brief Wait for any in-flight transfer, then hand channel 0 back. */
void pt_dma_copy_close(void);

/**
 * @brief Program and kick one linear copy on the reserved channel.
 *
 * ISR-safe: a handful of register writes, no locks, no allocation. Only one
 * transfer can be in flight, so a caller that kicks back-to-back transfers must
 * pass PT_DMA_COPY_CHECK_IDLE (or have another reason to know the channel is
 * idle, e.g. a preceding pt_dma_copy_wait()).
 *
 * No cache maintenance is performed, so both buffers must be either in the
 * uncached 0x28xxxxxx SRAM view or in write-through PSRAM. @p size must not
 * exceed PT_DMA_COPY_MAX_SIZE.
 */
void pt_dma_copy(uint32_t src_addr, uint32_t dst_addr, uint32_t size, uint32_t flags);

/** @brief Spin until the channel is idle. */
void pt_dma_copy_wait(void);

#ifdef __cplusplus
}
#endif
