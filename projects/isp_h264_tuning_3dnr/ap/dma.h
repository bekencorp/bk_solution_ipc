#ifndef __DMA_H__
#define __DMA_H__

#ifdef __cplusplus
extern "C" {
#endif//__cplusplus

#include <stdint.h>

/**
 * @brief DMA transfer mode definition
 */
typedef enum
{
    DMA_MODE_SINGLE = 0,
    DMA_MODE_REPEAT,
}DMA_MODE;

/**
 * @brief DMA address mode definition
 */
typedef enum
{
    DMA_ADDR_NO_CHANGE     = 0,
    DMA_ADDR_AUTO_INCREASE = 1,
}DMA_ADDR_MODE;

/**
 * @brief DMA data type (or width) definition
 */
typedef enum
{
    DMA_DATA_TYPE_CHAR = 0,
    DMA_DATA_TYPE_SHORT,
    DMA_DATA_TYPE_LONG,
    DMA_DATA_TYPE_64bit,
    DMA_DATA_TYPE_128bit,//BK7311 deprecated
}DMA_DATA_TYPE;

/**
 * @brief DMA pixel transform definition
 */
typedef enum
{
    DMA_PIXEL_TRANS_NONE,
    DMA_PIXEL_TRANS_RGB888_YUV422,
    DMA_PIXEL_TRANS_YUV422_RGB888,
}DMA_PIXEL_TRANS;

typedef enum
{
    DMA_FLAG_CHECK_ENABLE = 1 << 0,
    DMA_FLAG_BLOCK_2_DONE = 1 << 1,
}DMA_FLAG;

void dma_copy_init(void);
void dma_copy(uint32_t src_addr,
                        uint32_t dst_addr,
                        uint32_t size,
                        uint32_t flags);
void dma_copy_wait(void);

#ifdef __cplusplus
}
#endif//__cplusplus

#endif//__DMA_H__
