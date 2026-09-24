#include <stddef.h>
#include <stdint.h>
#include "dma.h"

#define DMA_NUM             (1)
#define DMA_CHANNEL_NUM     (4)
#define dmac0               ((volatile DMAContext*)0x5C300000)

typedef struct _DMAConfig
{
    volatile uint32_t enable                : 1;
    volatile uint32_t mode                  : 1; //0: single, 1: repeat
    volatile uint32_t src_data_width        : 3; //0: 8 bits, 1: 16 bits, 2: 32 bits, 3: 64 bits, 4: 128bits
    volatile uint32_t dst_data_width        : 3; //0: 8 bits, 1: 16 bits, 2: 32 bits, 3: 64 bits, 4: 128bits
    volatile uint32_t src_addr_mode         : 1; //0: no change, 1: increase
    volatile uint32_t dst_addr_mode         : 1; //0: no change, 1: increase
    volatile uint32_t src_addr_loop_en      : 1; //0: no loop, 1: loop
    volatile uint32_t dst_addr_loop_en      : 1; //0: no loop, 1: loop
    volatile uint32_t prioprity             : 3; //big value means high prioprity
    volatile uint32_t fast_mode             : 1; //only can be set when single channel is used to increase bandwith
    volatile uint32_t cacheable             : 4; //cacheable configuration
    volatile uint32_t                       : 0;

    volatile uint32_t dst_start_address;
    volatile uint32_t src_start_address;
    volatile uint32_t dst_loop_stop_addr;
    volatile uint32_t src_xsize             : 16;
    volatile uint32_t dst_xsize             : 16;
    volatile uint32_t                       :  0;
    volatile uint32_t src_loop_stop_addr;
    volatile uint32_t src_ysize             : 16;
    volatile uint32_t dst_ysize             : 16;
    volatile uint32_t                       :  0;

    volatile uint32_t src_request           : 6; //@see DMA_REQ
    volatile uint32_t dst_request           : 6; //@see DMA_REQ
    volatile uint32_t src_readd_intval      : 4; //@Unit in cycle
    volatile uint32_t dst_write_interval    : 4; //@Unit in cycle
    volatile uint32_t src_security_attr     : 1; //0:Non-security, 1:Security
    volatile uint32_t dst_security_attr     : 1; //0:Non-security, 1:Security
    volatile uint32_t int_bus_error_en      : 1;
    volatile uint32_t int_fifo_error_en     : 1;
    volatile uint32_t src_burst_itors       : 2; //@see DMA_BURST
    volatile uint32_t dst_burst_itors       : 2; //@see DMA_BURST
    volatile uint32_t pixel_trans_type      : 2; //@see DMA_PIXEL_TRANS
    volatile uint32_t int_finish_en         : 1;
    volatile uint32_t int_half_finish_en    : 1;
    volatile uint32_t                       : 0;

    volatile uint32_t src_pause_address;
    volatile uint32_t dst_pause_address;
    volatile uint32_t src_point_address;
    volatile uint32_t dst_point_address;

    volatile uint32_t desc_num              :16;
    volatile uint32_t int_fifo_error_flag   : 1;
    volatile uint32_t int_half_finish_flag  : 1;
    volatile uint32_t int_finish_flag       : 1;
    volatile uint32_t int_bus_error_flag    : 1;
    volatile uint32_t                       : 1;
    volatile uint32_t repeat_rd_pause       : 1;
    volatile uint32_t repeat_wr_pause       : 1;
    volatile uint32_t int_finish_cnt        : 4;
    volatile uint32_t int_half_finish_cnt   : 4;
    volatile uint32_t                       : 0;

    volatile uint32_t src_xskip             : 15;
    volatile uint32_t dst_xskip             : 15;
    volatile uint32_t                       :  0;

    volatile uint32_t remain_len;
    volatile uint32_t next_link_list;

}DMAConfig;

typedef struct _DMAContext
{
    volatile uint32_t did;//device ID
    volatile uint32_t vid;//version ID

    volatile uint32_t soft_reset            : 1;
    volatile uint32_t clock_gating_bypass   : 1;
    volatile uint32_t prioprity_mode        : 1;
    volatile uint32_t                       : 0;

    volatile uint32_t reg0x3_reserved;
    volatile uint32_t security_attribute;   //0:Non-security, 1:Security
    volatile uint32_t privileged_attribute; //0:Non-privileged, 1:Privileged
    volatile uint32_t int0_status;
    volatile uint32_t int1_status;
    volatile uint32_t int2_status;
    volatile uint32_t int3_status;
    volatile uint32_t int4_status;
    volatile uint32_t int_allocate;

    volatile uint32_t reg0xc_reserved;
    volatile uint32_t reg0xd_reserved;
    volatile uint32_t reg0xe_reserved;
    volatile uint32_t reg0xf_reserved;

    volatile DMAConfig config[DMA_CHANNEL_NUM];

}DMAContext;

void dma_copy_init(void)
{
    dmac0->soft_reset = 0;
    dmac0->soft_reset = 1;

    DMAConfig* dma = (DMAConfig*)&dmac0->config[0];

    dma->int_finish_en       = 0;
    dma->int_half_finish_en  = 0;
    dma->int_bus_error_en    = 0;
    dma->int_fifo_error_en   = 0;
    dma->mode                = DMA_MODE_SINGLE;
    dma->cacheable           = 2;
    dma->src_request         = 0;
    dma->src_loop_stop_addr  = 0;
    dma->src_addr_loop_en    = 0;
    dma->src_addr_mode       = DMA_ADDR_AUTO_INCREASE;
    dma->src_data_width      = DMA_DATA_TYPE_128bit;
    dma->src_burst_itors     = 3;
    dma->src_security_attr   = 1;
    dma->dst_request         = 0;
    dma->dst_loop_stop_addr  = 0;
    dma->dst_addr_loop_en    = 0;
    dma->dst_addr_mode       = DMA_ADDR_AUTO_INCREASE;
    dma->dst_data_width      = DMA_DATA_TYPE_128bit;
    dma->dst_burst_itors     = 3;
    dma->dst_security_attr   = 1;
    dma->next_link_list      = 0;
    dma->src_ysize           = 0;
    dma->dst_ysize           = 0;
    dma->src_xskip           = 0;
    dma->dst_xskip           = 0;
}

void dma_copy(uint32_t src_addr, uint32_t dst_addr, uint32_t size, uint32_t flags)
{
    DMAConfig* dma = (DMAConfig*)&dmac0->config[0];

    if(flags & DMA_FLAG_CHECK_ENABLE) while(((DMAConfig*)dma)->enable);

    dma->src_start_address = src_addr & ~0x04000000U;
    dma->dst_start_address = dst_addr & ~0x04000000U;
    dma->src_xsize         = size;
    dma->dst_xsize         = size;
    dma->enable            = 1;

    if(flags & DMA_FLAG_BLOCK_2_DONE) while(((DMAConfig*)dma)->enable);
}

void dma_copy_wait(void)
{
    DMAConfig* dma = (DMAConfig*)&dmac0->config[0];

    while(dma->enable);
}
