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
 * Two channels are reserved through the regular driver, so the controller's
 * global registers and the BAKP_DMA power votes are set up by
 * bk_hpdma_driver_init() and nothing else can be handed the same channels:
 *
 *   channel 0 (RDMA): prefetch the next history segment out of PSRAM
 *   channel 1 (WDMA): write the blended ring segment back to history
 *
 * Only the per-transfer kick bypasses the driver, and deliberately so:
 * bk_hpdma_init() runs directional cache maintenance over the whole transfer
 * for every call, which is both wasted work and unaffordable here. Each kick
 * carries a two-node HPDMA linked list (luma then chroma) built with the
 * official bk_hpdma_link_set_desc(), so the engine retires both blocks after a
 * single start. The caller is responsible for any cache maintenance of the
 * payload buffers. The kick runs in the ISP line ISR under a sub-millisecond
 * deadline.
 */

#include <os/os.h>
#include <components/log.h>
#include <driver/hpdma.h>
#include <driver/hal/hal_hpdma_types.h>
#include <soc/soc.h>
#include <hpdma_struct.h>
#include "cmsis_gcc.h"
#include "pt_dma_copy.h"

#define TAG "pt_dma_copy"

#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

/* Arbitrary applicant token, only used to pair alloc with free. */
#define PT_DMA_COPY_USER_ID 0x5044U

#define PT_HPDMA      ((hpdma_hw_t *)(SOC_HPDMA_REG_BASE))

static uint8_t s_dma_copy_opened;
static hpdma_id_t s_dma_chan[PT_DMA_COPY_CHAN_CNT];
/* Two-node descriptor tables (luma + chroma), kept for the channel lifetime so
 * the ISR never has to allocate. */
static void *s_dma_desc[PT_DMA_COPY_CHAN_CNT];

static hpdma_id_t pt_dma_chan_alloc(hpdma_id_t fixed_id)
{
	hpdma_id_t id = bk_fixed_hpdma_alloc(PT_DMA_COPY_USER_ID, fixed_id);

	if (id == fixed_id) {
		return id;
	}

	/* The fixed channel may already belong to another driver. */
	id = bk_hpdma_alloc(PT_DMA_COPY_USER_ID);
	if (id >= HPDMA_ID_MAX) {
		return HPDMA_ID_MAX;
	}
	return id;
}

/*
 * Everything except the descriptors is constant for the lifetime of a channel,
 * so program it once here and let the kick only rewrite the two descriptors,
 * arm next_ll_addr and set enable. 128-bit beats and the burst policy below
 * apply to every node of the chain, because descriptors carry no burst/width
 * information of their own.
 *
 * The register-side transfer is left at zero length (xsize 0, one row): it is
 * only a placeholder, all real work comes from the linked list, exactly as the
 * SDK's own bk_hpdma_link_transfer() sets it up.
 *
 * Burst policy mirrors the reference implementation: the history prefetch
 * (index 0) issues 16-beat bursts, while the write-back (index 1) uses single
 * beats. This keeps the write-back from monopolising the bus while the ISP is
 * writing the ring.
 */
static void pt_dma_chan_init(uint8_t idx, hpdma_id_t id)
{
	hpdma_hw_t *hw = PT_HPDMA;

	hw->config_group[id].ctrl.v = 0;
	hw->config_group[id].req_mux.v = 0;

	hw->config_group[id].ctrl.mode = HPDMA_WORK_MODE_SINGLE;
	hw->config_group[id].ctrl.src_data_width = HPDMA_DATA_WIDTH_128BITS;
	hw->config_group[id].ctrl.dest_data_width = HPDMA_DATA_WIDTH_128BITS;
	hw->config_group[id].ctrl.src_addr_inc_en = HPDMA_ADDR_INC_ENABLE;
	hw->config_group[id].ctrl.dest_addr_inc_en = HPDMA_ADDR_INC_ENABLE;
	hw->config_group[id].ctrl.src_addr_loop_en = HPDMA_ADDR_LOOP_DISABLE;
	hw->config_group[id].ctrl.dest_addr_loop_en = HPDMA_ADDR_LOOP_DISABLE;
	hw->config_group[id].ctrl.cfg_cache = 2;

	/*
	 * Burst policy (verified stable on hardware):
	 *   - RDMA (history prefetch, PSRAM -> HSRAM): INC16 on both ends. A burst
	 *     mode is only effective when src and dest are paired, and a single
	 *     INC16 read channel is the only burst on the engine.
	 *   - WDMA (history write-back, PSRAM -> PSRAM): SINGLE beats on both
	 *     ends. Making the write-back a burst master (INC8) wedges the HPDMA
	 *     engine under load - the PSRAM write path it shares with the ISP
	 *     ring writes and the encoder reads stalls, the channel never
	 *     completes, and the unbounded wait in the line ISR froze the whole
	 *     AP (twice, confirmed by a watchdog dump). Do not burst the WDMA.
	 */
	hw->config_group[id].req_mux.src_burst_len =
		(idx == PT_DMA_COPY_RDMA_IDX) ? HPDMA_BURST_LEN_INC16 : HPDMA_BURST_LEN_SINGLE;
	hw->config_group[id].req_mux.dtst_burst_len =
		(idx == PT_DMA_COPY_RDMA_IDX) ? HPDMA_BURST_LEN_INC16 : HPDMA_BURST_LEN_SINGLE;
	hw->config_group[id].req_mux.src_sec_attr = HPDMA_ATTR_SEC;
	hw->config_group[id].req_mux.dest_sec_attr = HPDMA_ATTR_SEC;

	/* Zero-length register-side placeholder; the linked list does the work. */
	hw->config_group[id].src_start_addr = 0;
	hw->config_group[id].dest_start_addr = 0;
	hw->config_group[id].xsize_reg.v = 0;
	hw->config_group[id].ysize_reg.v = 0;
	hw->config_group[id].step_reg.v = 0;
	hw->config_group[id].src_loop_end_addr = 0;
	hw->config_group[id].dest_loop_end_addr = 0;
	hw->config_group[id].next_ll_addr = 0;
}

bk_err_t pt_dma_copy_open(void)
{
	bk_err_t ret;

	if (s_dma_copy_opened) {
		return BK_OK;
	}

	ret = bk_hpdma_driver_init();
	if (ret != BK_OK) {
		LOGE("hpdma driver init failed: %d\r\n", ret);
		return ret;
	}

	s_dma_chan[PT_DMA_COPY_RDMA_IDX] = pt_dma_chan_alloc(HPDMA_ID_0);
	if (s_dma_chan[PT_DMA_COPY_RDMA_IDX] >= HPDMA_ID_MAX) {
		LOGE("no free hpdma channel for the history prefetch\r\n");
		return BK_ERR_BUSY;
	}

	s_dma_chan[PT_DMA_COPY_WDMA_IDX] = pt_dma_chan_alloc(HPDMA_ID_1);
	if (s_dma_chan[PT_DMA_COPY_WDMA_IDX] >= HPDMA_ID_MAX) {
		LOGE("no free hpdma channel for the history write-back\r\n");
		(void)bk_hpdma_free(PT_DMA_COPY_USER_ID, s_dma_chan[PT_DMA_COPY_RDMA_IDX]);
		s_dma_chan[PT_DMA_COPY_RDMA_IDX] = HPDMA_ID_MAX;
		return BK_ERR_BUSY;
	}

	pt_dma_chan_init(PT_DMA_COPY_RDMA_IDX, s_dma_chan[PT_DMA_COPY_RDMA_IDX]);
	pt_dma_chan_init(PT_DMA_COPY_WDMA_IDX, s_dma_chan[PT_DMA_COPY_WDMA_IDX]);

	s_dma_desc[PT_DMA_COPY_RDMA_IDX] = bk_hpdma_link_init(PT_DMA_COPY_SEG_CNT);
	if (s_dma_desc[PT_DMA_COPY_RDMA_IDX] == NULL) {
		goto fail_desc;
	}
	s_dma_desc[PT_DMA_COPY_WDMA_IDX] = bk_hpdma_link_init(PT_DMA_COPY_SEG_CNT);
	if (s_dma_desc[PT_DMA_COPY_WDMA_IDX] == NULL) {
		goto fail_desc;
	}

	s_dma_copy_opened = 1;
	LOGI("hpdma reserved, rdma chan %u wdma chan %u\r\n",
	     s_dma_chan[PT_DMA_COPY_RDMA_IDX], s_dma_chan[PT_DMA_COPY_WDMA_IDX]);
	return BK_OK;

fail_desc:
	LOGE("no memory for the linked-list descriptor tables\r\n");
	bk_hpdma_link_deinit(s_dma_desc[PT_DMA_COPY_RDMA_IDX]);
	s_dma_desc[PT_DMA_COPY_RDMA_IDX] = NULL;
	(void)bk_hpdma_free(PT_DMA_COPY_USER_ID, s_dma_chan[PT_DMA_COPY_RDMA_IDX]);
	(void)bk_hpdma_free(PT_DMA_COPY_USER_ID, s_dma_chan[PT_DMA_COPY_WDMA_IDX]);
	s_dma_chan[PT_DMA_COPY_RDMA_IDX] = HPDMA_ID_MAX;
	s_dma_chan[PT_DMA_COPY_WDMA_IDX] = HPDMA_ID_MAX;
	return BK_ERR_NO_MEM;
}

void pt_dma_copy_close(void)
{
	if (!s_dma_copy_opened) {
		return;
	}

	pt_dma_copy_wait(PT_DMA_COPY_RDMA_IDX);
	pt_dma_copy_wait(PT_DMA_COPY_WDMA_IDX);

	s_dma_copy_opened = 0;
	bk_hpdma_link_deinit(s_dma_desc[PT_DMA_COPY_RDMA_IDX]);
	bk_hpdma_link_deinit(s_dma_desc[PT_DMA_COPY_WDMA_IDX]);
	s_dma_desc[PT_DMA_COPY_RDMA_IDX] = NULL;
	s_dma_desc[PT_DMA_COPY_WDMA_IDX] = NULL;
	(void)bk_hpdma_free(PT_DMA_COPY_USER_ID, s_dma_chan[PT_DMA_COPY_RDMA_IDX]);
	(void)bk_hpdma_free(PT_DMA_COPY_USER_ID, s_dma_chan[PT_DMA_COPY_WDMA_IDX]);
	s_dma_chan[PT_DMA_COPY_RDMA_IDX] = HPDMA_ID_MAX;
	s_dma_chan[PT_DMA_COPY_WDMA_IDX] = HPDMA_ID_MAX;
}

/*
 * Idle means the engine has dropped both busy indicators. next_ll_addr is
 * cleared only once the whole chain has been walked, so checking dma_en alone
 * could return while the linked list is still in flight (same pair of tests as
 * the reference dmac0 driver and hpdma_link_wait_ready()).
 */
static void pt_dma_chan_wait_idle(hpdma_id_t id)
{
	hpdma_hw_t *hw = PT_HPDMA;

	while (hw->config_group[id].ctrl.enable || hw->config_group[id].next_ll_addr) {
	}
}

void pt_dma_copy_chain(uint8_t idx, const pt_dma_seg_t segs[PT_DMA_COPY_SEG_CNT],
		       uint32_t flags)
{
	hpdma_hw_t *hw = PT_HPDMA;
	hpdma_id_t id;
	void *table;
	uint32_t i;

	if (!s_dma_copy_opened || idx >= PT_DMA_COPY_CHAN_CNT || segs == NULL) {
		return;
	}

	id = s_dma_chan[idx];
	table = s_dma_desc[idx];
	if (table == NULL) {
		return;
	}

	if (flags & PT_DMA_COPY_CHECK_IDLE) {
		pt_dma_chan_wait_idle(id);
	}

	/*
	 * One descriptor per node, walked back to back by the engine. Addresses are
	 * still in the CPU view here: bk_hpdma_link_set_desc() applies the SRAM
	 * 0x2C -> 0x28 bus-alias conversion (and cleans the descriptor) itself.
	 * Finish interrupts stay off; completion is polled on dma_en.
	 */
	for (i = 0; i < PT_DMA_COPY_SEG_CNT; i++) {
		hpdma_link_config_t cfg;

		cfg.src_addr = segs[i].src_addr;
		cfg.dst_addr = segs[i].dst_addr;
		cfg.src_xsize = (uint16_t)segs[i].size;
		cfg.dst_xsize = (uint16_t)segs[i].size;
		cfg.src_ysize = 1;
		cfg.dst_ysize = 1;
		cfg.src_step = 0;
		cfg.dst_step = 0;
		cfg.finish_int_en = 0;
		cfg.half_finish_int_en = 0;
		(void)bk_hpdma_link_set_desc(table, i, &cfg);
	}

	hw->config_group[id].next_ll_addr = PT_DMA_DMA_VIEW((uint32_t)(uintptr_t)table);
	__DSB();
	hw->config_group[id].ctrl.enable = 1;

	if (flags & PT_DMA_COPY_BLOCKING) {
		pt_dma_copy_wait(idx);
	}
}

void pt_dma_copy_wait(uint8_t idx)
{
	hpdma_id_t id;

	if (!s_dma_copy_opened || idx >= PT_DMA_COPY_CHAN_CNT) {
		return;
	}

	id = s_dma_chan[idx];
	pt_dma_chan_wait_idle(id);
}
