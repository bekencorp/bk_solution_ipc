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
 * Minimal HPDMA memory-to-memory copy for the line-interrupt 3DNR path.
 *
 * The channel is reserved through the regular driver, so the controller's
 * global registers and the BAKP_DMA power votes are set up by
 * bk_hpdma_driver_init() and nothing else can be handed the same channel.
 *
 * Only the per-transfer kick bypasses the driver, and deliberately so:
 * bk_hpdma_init() runs directional cache maintenance over the whole transfer
 * for every call, which is both wasted work and unaffordable here. All of this
 * module's buffers live in the uncached 0x28xxxxxx SRAM view or in
 * write-through PSRAM, and the kick runs in the ISP line ISR under a sub-
 * millisecond deadline.
 */

#include <os/os.h>
#include <components/log.h>
#include <driver/hpdma.h>
#include <driver/hal/hal_hpdma_types.h>
#include <soc/soc.h>
#include <hpdma_struct.h>
#include "pt_dma_copy.h"

#define TAG "pt_dma_copy"

#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

/* Arbitrary applicant token, only used to pair alloc with free. */
#define PT_DMA_COPY_USER_ID 0x5044U

#define PT_HPDMA      ((hpdma_hw_t *)(SOC_HPDMA_REG_BASE))
#define PT_HPDMA_CHAN (&PT_HPDMA->config_group[HPDMA_ID_0])

/*
 * SRAM is visible to the CPU at 0x2Cxxxxxx (cached) and to the bus masters at
 * 0x28xxxxxx; the two differ by bit 26. The DMA engine must be handed the
 * 0x28xxxxxx view. The mask is a no-op for PSRAM and for SRAM pointers that are
 * already in the peripheral view, which is what every caller here passes.
 */
#define PT_DMA_SRAM_ALIAS_MASK (~0x04000000U)

static uint8_t s_dma_copy_opened;

bk_err_t pt_dma_copy_open(void)
{
	bk_err_t ret;
	hpdma_id_t id;

	if (s_dma_copy_opened) {
		return BK_OK;
	}

	ret = bk_hpdma_driver_init();
	if (ret != BK_OK) {
		LOGE("hpdma driver init failed: %d\r\n", ret);
		return ret;
	}

	id = bk_fixed_hpdma_alloc(PT_DMA_COPY_USER_ID, HPDMA_ID_0);
	if (id != HPDMA_ID_0) {
		LOGE("hpdma channel %u is already taken\r\n", HPDMA_ID_0);
		return BK_ERR_BUSY;
	}

	/*
	 * Everything except the two addresses and the length is constant for the
	 * lifetime of the channel, so program it once here and let the kick touch
	 * three registers. 128-bit beats in bursts of 16 is the widest the engine
	 * offers, which is what keeps a 30KB segment inside the deadline.
	 */
	hpdma_hw_t *hw = PT_HPDMA;

	hw->config_group[HPDMA_ID_0].ctrl.v = 0;
	hw->config_group[HPDMA_ID_0].req_mux.v = 0;

	hw->config_group[HPDMA_ID_0].ctrl.mode = HPDMA_WORK_MODE_SINGLE;
	hw->config_group[HPDMA_ID_0].ctrl.src_data_width = HPDMA_DATA_WIDTH_128BITS;
	hw->config_group[HPDMA_ID_0].ctrl.dest_data_width = HPDMA_DATA_WIDTH_128BITS;
	hw->config_group[HPDMA_ID_0].ctrl.src_addr_inc_en = HPDMA_ADDR_INC_ENABLE;
	hw->config_group[HPDMA_ID_0].ctrl.dest_addr_inc_en = HPDMA_ADDR_INC_ENABLE;
	hw->config_group[HPDMA_ID_0].ctrl.src_addr_loop_en = HPDMA_ADDR_LOOP_DISABLE;
	hw->config_group[HPDMA_ID_0].ctrl.dest_addr_loop_en = HPDMA_ADDR_LOOP_DISABLE;
	hw->config_group[HPDMA_ID_0].ctrl.cfg_cache = 2;

	hw->config_group[HPDMA_ID_0].req_mux.src_burst_len = HPDMA_BURST_LEN_INC16;
	hw->config_group[HPDMA_ID_0].req_mux.dtst_burst_len = HPDMA_BURST_LEN_INC16;
	hw->config_group[HPDMA_ID_0].req_mux.src_sec_attr = HPDMA_ATTR_SEC;
	hw->config_group[HPDMA_ID_0].req_mux.dest_sec_attr = HPDMA_ATTR_SEC;

	/* Single row per transfer: ysize 0 means one row in hardware terms. */
	hw->config_group[HPDMA_ID_0].ysize_reg.v = 0;
	hw->config_group[HPDMA_ID_0].step_reg.v = 0;
	hw->config_group[HPDMA_ID_0].src_loop_end_addr = 0;
	hw->config_group[HPDMA_ID_0].dest_loop_end_addr = 0;
	hw->config_group[HPDMA_ID_0].next_ll_addr = 0;

	s_dma_copy_opened = 1;
	LOGI("hpdma chan %u reserved\r\n", HPDMA_ID_0);
	return BK_OK;
}

void pt_dma_copy_close(void)
{
	if (!s_dma_copy_opened) {
		return;
	}

	pt_dma_copy_wait();
	s_dma_copy_opened = 0;
	(void)bk_hpdma_free(PT_DMA_COPY_USER_ID, HPDMA_ID_0);
}

void pt_dma_copy(uint32_t src_addr, uint32_t dst_addr, uint32_t size, uint32_t flags)
{
	hpdma_hw_t *hw = PT_HPDMA;

	if (flags & PT_DMA_COPY_CHECK_IDLE) {
		while (hw->config_group[HPDMA_ID_0].ctrl.enable) {
		}
	}

	hw->config_group[HPDMA_ID_0].src_start_addr = src_addr & PT_DMA_SRAM_ALIAS_MASK;
	hw->config_group[HPDMA_ID_0].dest_start_addr = dst_addr & PT_DMA_SRAM_ALIAS_MASK;
	hw->config_group[HPDMA_ID_0].xsize_reg.xsize.src_xsize = size;
	hw->config_group[HPDMA_ID_0].xsize_reg.xsize.dest_xsize = size;
	hw->config_group[HPDMA_ID_0].ctrl.enable = 1;

	if (flags & PT_DMA_COPY_BLOCKING) {
		while (hw->config_group[HPDMA_ID_0].ctrl.enable) {
		}
	}
}

void pt_dma_copy_wait(void)
{
	hpdma_hw_t *hw = PT_HPDMA;

	while (hw->config_group[HPDMA_ID_0].ctrl.enable) {
	}
}
