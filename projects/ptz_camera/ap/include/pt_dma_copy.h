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

/**
 * @brief Two dedicated channels: 0 prefetches history (RDMA), 1 writes the
 *        blended segment back to history (WDMA).
 *
 * Keeping them apart lets the prefetch of the next segment overlap the blend
 * of the current one and the write-back of the previous one.
 */
#define PT_DMA_COPY_RDMA_IDX 0U
#define PT_DMA_COPY_WDMA_IDX 1U
#define PT_DMA_COPY_CHAN_CNT 2U

/**
 * @brief Convert a CPU pointer to the address view the HPDMA engine can fetch.
 *
 * SRAM is cacheable to the CPU at 0x2Cxxxxxx and reachable by the bus masters
 * only at 0x28xxxxxx (same physical memory, only bit 26 differs). The check is
 * range-guarded on the top byte so PSRAM (0x60/0x61/0x64/0x68/0x6C...), register
 * and already-converted 0x28 addresses pass through unchanged - a raw
 * "clear bit 26" would corrupt PSRAM1/QSPI addresses. Used for the channel's
 * next_ll_addr; the addresses inside the descriptors get the same range-guarded
 * conversion inside bk_hpdma_link_set_desc().
 */
#define PT_DMA_DMA_VIEW(addr) \
	(((((uint32_t)(addr) & 0xFF000000U) == 0x2C000000U) || \
	  (((uint32_t)(addr) & 0xFF000000U) == 0x3C000000U)) ? \
	 ((uint32_t)(addr) & ~0x04000000U) : (uint32_t)(addr))

/** @brief One node of the two-node Y + UV linked list. */
typedef struct {
	uint32_t src_addr;
	uint32_t dst_addr;
	uint32_t size;
} pt_dma_seg_t;

/**
 * @brief Nodes per kick: the luma block followed by its chroma block.
 *
 * Both are chained into one HPDMA linked list and retired by a single kick, so
 * the engine walks Y -> UV back to back without a second register setup or a
 * second start latency.
 */
#define PT_DMA_COPY_SEG_CNT 2U

typedef enum {
	/** Spin until the channel is idle BEFORE programming the new transfer. */
	PT_DMA_COPY_CHECK_IDLE = 1 << 0,
	/** Spin until this transfer has retired before returning. */
	PT_DMA_COPY_BLOCKING   = 1 << 1,
} pt_dma_copy_flag_t;

/**
 * @brief Reserve the two HPDMA channels used by the line-interrupt 3DNR path.
 *
 * The per-transfer kick bypasses bk_hpdma_init() on purpose: that helper runs
 * directional cache maintenance over the whole transfer on every call, which
 * this path does not need and cannot afford at a sub-millisecond cadence. The
 * channels are still reserved through the driver, so the controller and the
 * BAKP_DMA power votes are brought up there and nobody else can be handed the
 * same channel.
 *
 * Must be called from task context before arming the ISP interrupts.
 */
bk_err_t pt_dma_copy_open(void);

/** @brief Wait for both channels, then hand them back. */
void pt_dma_copy_close(void);

/**
 * @brief Program and kick one two-node linked-list transfer on channel @p idx.
 *
 * @p segs[0] (luma) and @p segs[1] (chroma) are written into the channel's
 * descriptor table and the channel is started once: the engine walks
 * Y -> UV without CPU involvement. Descriptors are built through
 * bk_hpdma_link_set_desc(), which applies the SRAM 0x2C -> 0x28 bus-alias
 * conversion the engine requires.
 *
 * ISR-safe: a handful of descriptor words plus three register writes, no locks,
 * no allocation, no blocking beyond the optional spins.
 *
 * @param idx    PT_DMA_COPY_RDMA_IDX or PT_DMA_COPY_WDMA_IDX.
 * @param segs   Two segments; sizes must not exceed PT_DMA_COPY_MAX_SIZE.
 * @param flags  PT_DMA_COPY_CHECK_IDLE / PT_DMA_COPY_BLOCKING bitmask, or 0.
 *
 * No cache maintenance is performed on the payload here, so the buffers must
 * live in uncached memory, write-through PSRAM, or be cleaned by the caller.
 */
void pt_dma_copy_chain(uint8_t idx, const pt_dma_seg_t segs[PT_DMA_COPY_SEG_CNT],
		       uint32_t flags);

/** @brief Spin until the given channel is idle. */
void pt_dma_copy_wait(uint8_t idx);

#ifdef __cplusplus
}
#endif
