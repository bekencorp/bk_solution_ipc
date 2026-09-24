#include <os/os.h>
#include <os/mem.h>
#include <components/log.h>
#include <components/bk_frame_buffer.h>
#include <components/bk_isp_camera.h>
#include <driver/isp.h>
#include "driver/hpdma.h"
#include "app_camera.h"
#include "isp_flexa_frame.h"
#include "dma.h"
#include "cache.h"

#define TAG "isp_flexa_frame"

#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

#define ISP_FLEXA_FRAME_BUF_CNT     2
#define ISP_FLEXA_WORKER_STACK      3072
#define ISP_FLEXA_WORKER_POLL_MS    100
#define ISP_FLEXA_SEG_LUMA_LINES    16
#define ISP_FLEXA_SEG_CHROMA_LINES  (ISP_FLEXA_SEG_LUMA_LINES / 2)

typedef struct
{
    uint8_t  started;
    uint16_t width;
    uint16_t height;
    uint32_t frame_size;
    uint32_t ring_y_addr;
    uint32_t ring_uv_addr;
    uint8_t  ring_seg_cnt;

    uint8_t *dma_buffer;
    uint8_t *dma_buffer_aligned;
    uint8_t *frame[ISP_FLEXA_FRAME_BUF_CNT];

    volatile uint8_t fill_index;
    volatile uint8_t ready_index;
    volatile uint8_t consumer_busy;
    volatile uint8_t frame_corrupt;
    volatile uint8_t worker_run;
    volatile uint32_t ready_sequence;
    uint32_t dropped;

    bk_isp_camera_ctlr_handle_t cam_handle;
    isp_flexa_frame_ready_cb_t ready_cb;
    void *user_data;

    beken_semaphore_t frame_sem;
    beken_semaphore_t worker_sem;
    beken_thread_t worker;
} isp_flexa_frame_ctx_t;

static isp_flexa_frame_ctx_t s_flexa_ctx;

#define DNR_BLEND_ALPHA_MAX (256U)

__attribute__((used)) static volatile uint32_t dnr_alpha = 100;

void isp_dnr_blend_alpha_set(uint32_t alpha)
{
    dnr_alpha = alpha > DNR_BLEND_ALPHA_MAX ? DNR_BLEND_ALPHA_MAX : alpha;
}

__attribute__((section(".itcm")))
void isp_dnr_blend(uint8_t *dst, uint8_t *src, uint8_t *his, uint32_t size, uint32_t alpha)
{
    uint32_t blocks;
    uint32_t inv_alpha;

    blocks = size >> 6;
    inv_alpha = DNR_BLEND_ALPHA_MAX - alpha;
 
    __asm volatile(
        "vdup.8      q0, %[alpha]             \n"
        "vdup.8      q1, %[inv_alpha]         \n"
        "cbz         %[blocks], 2f            \n"
        "1:                                   \n"
        "vldrb.8     q2, [%[src]], #16        \n"
        "vldrb.8     q3, [%[his]], #16        \n"
        "vrmulh.u8   q2, q2, q0               \n"
        "vrmulh.u8   q3, q3, q1               \n"
        "vqadd.u8    q2, q2, q3               \n"
        "vstrb.8     q2, [%[dst]], #16        \n"
        "vldrb.8     q2, [%[src]], #16        \n"
        "vldrb.8     q3, [%[his]], #16        \n"
        "vrmulh.u8   q2, q2, q0               \n"
        "vrmulh.u8   q3, q3, q1               \n"
        "vqadd.u8    q2, q2, q3               \n"
        "vstrb.8     q2, [%[dst]], #16        \n"
        "vldrb.8     q2, [%[src]], #16        \n"
        "vldrb.8     q3, [%[his]], #16        \n"
        "vrmulh.u8   q2, q2, q0               \n"
        "vrmulh.u8   q3, q3, q1               \n"
        "vqadd.u8    q2, q2, q3               \n"
        "vstrb.8     q2, [%[dst]], #16        \n"
        "vldrb.8     q2, [%[src]], #16        \n"
        "vldrb.8     q3, [%[his]], #16        \n"
        "vrmulh.u8   q2, q2, q0               \n"
        "vrmulh.u8   q3, q3, q1               \n"
        "vqadd.u8    q2, q2, q3               \n"
        "vstrb.8     q2, [%[dst]], #16        \n"
        "subs        %[blocks], %[blocks], #1 \n"
        "bne         1b                       \n"
        "2:                                   \n"
        : [dst] "+r"(dst),
        [src] "+r"(src),
        [his] "+r"(his),
        [blocks]    "+r"(blocks)
        : [alpha]     "r"(alpha),
        [inv_alpha] "r"(inv_alpha)
        : "q0", "q1", "q2", "q3", "memory", "cc");
}

/*
 * Runs in the ISP MI interrupt. The ring holds ring_seg_cnt segments and the
 * MI restarts at segment 0 on every frame, so segment (line - 1) % ring_seg_cnt
 * is the one that just completed. Copying here rather than on a thread keeps us
 * well inside the ring wrap deadline (ring_seg_cnt - 1 segment periods).
 */
static void isp_flexa_frame_line_isr(uint32_t sequence, uint32_t line, uint8_t chnl,
                                     uint8_t ok, void *param)
{
    isp_flexa_frame_ctx_t *ctx = (isp_flexa_frame_ctx_t *)param;

    uint32_t seg;
    uint32_t row0;
    uint32_t rows;

    (void)sequence;

    if (ctx->frame_corrupt || chnl != APP_ISP_MP_CHN_ID || line == 0)
    {
        return;
    }

    if (!ok)
    {
        ctx->frame_corrupt = 1;
        return;
    }

    uint32_t h264e_is_encoding_iframe(void);
    if(h264e_is_encoding_iframe())
    {
        ctx->frame_corrupt = 1;
        return;
    }

    seg = (line - 1) % ctx->ring_seg_cnt;

    uint32_t iwidth  = ctx->width;
    uint32_t iheight = ctx->height;
    uint8_t* psrc_y  = (uint8_t*)(uintptr_t)(ctx->ring_y_addr + seg * iwidth * ISP_FLEXA_SEG_LUMA_LINES);
    uint8_t* psrc_uv = (uint8_t*)(uintptr_t)(ctx->ring_uv_addr + seg * iwidth * ISP_FLEXA_SEG_CHROMA_LINES);
    uint8_t* phis_y  = ctx->frame[ctx->fill_index^1];
    uint8_t* phis_uv = phis_y + (uint32_t)iwidth * iheight;
    uint8_t* pdst_y  = ctx->frame[ctx->fill_index];
    uint8_t* pdst_uv = pdst_y + (uint32_t)iwidth * iheight;

    row0 = (line - 1) * ISP_FLEXA_SEG_LUMA_LINES;
    if (row0 >= ctx->height)
    {
        ctx->frame_corrupt = 1;
        return;
    }
    rows = ctx->height - row0;
    if (rows > ISP_FLEXA_SEG_LUMA_LINES)
    {
        rows = ISP_FLEXA_SEG_LUMA_LINES;
    }

    phis_y  += row0 * iwidth;
    phis_uv += row0 * iwidth / 2;
    pdst_y  += row0 * iwidth;
    pdst_uv += row0 * iwidth / 2;

    uint8_t *slot_y = ctx->dma_buffer_aligned;
    uint8_t *slot_uv = slot_y + iwidth * ISP_FLEXA_SEG_LUMA_LINES;
    uint32_t next_row0 = row0 + ISP_FLEXA_SEG_LUMA_LINES;
    uint32_t next_rows = 0;

    if (next_row0 < iheight)
    {
        next_rows = iheight - next_row0;
        if (next_rows > ISP_FLEXA_SEG_LUMA_LINES)
        {
            next_rows = ISP_FLEXA_SEG_LUMA_LINES;
        }
    }

    /* Slot A already holds this segment's Y history (prefetched by the previous
     * segment, or by frame end for segment 0), so start pulling the UV history
     * and blend Y while that transfer is in flight. */
    dma_copy((uint32_t)(uintptr_t)phis_uv, (uint32_t)(uintptr_t)slot_uv, rows * iwidth / 2, DMA_FLAG_CHECK_ENABLE);

    isp_dnr_blend(pdst_y, psrc_y, slot_y, rows * iwidth, dnr_alpha);

    /* Refill slot A for the next segment. CHECK_ENABLE makes this kick wait for
     * the UV transfer above, which is what also makes the UV blend below safe;
     * on the last segment there is no kick, so wait explicitly instead. */
    if (next_rows != 0)
    {
        dma_copy((uint32_t)(uintptr_t)phis_y + iwidth * ISP_FLEXA_SEG_LUMA_LINES, (uint32_t)(uintptr_t)slot_y, next_rows * iwidth, DMA_FLAG_CHECK_ENABLE);
    }
    else
    {
        dma_copy_wait();
    }

    isp_dnr_blend(pdst_uv, psrc_uv, slot_uv, rows * iwidth / 2, dnr_alpha);
}

static void isp_flexa_frame_end_isr(uint32_t sequence, uint32_t line, uint8_t chnl, uint8_t ok, void *param)
{
    isp_flexa_frame_ctx_t *ctx = (isp_flexa_frame_ctx_t *)param;
    uint8_t corrupt = ctx->frame_corrupt;
    uint8_t published = 0;

    if (chnl != APP_ISP_MP_CHN_ID) return;

    ctx->frame_corrupt = 0;

    /* Incomplete frame, or the consumer still owns the other buffer: keep the
     * same fill buffer so the next frame simply overwrites this one. */
    if (!ok || corrupt || ctx->consumer_busy)
    {
        ctx->dropped++;
    }
    else
    {
        ctx->ready_index = ctx->fill_index;
        ctx->ready_sequence = sequence;
        ctx->consumer_busy = 1;
        ctx->fill_index ^= 1;
        published = 1;
    }

    /* Prefetch segment 0 of the history the next frame will blend against.
     * Done on the drop path too, otherwise the first segment of the next frame
     * would blend against whatever the previous frame left in slot A. */
     dma_copy((uint32_t)(uintptr_t)ctx->frame[ctx->fill_index ^ 1], (uint32_t)(uintptr_t)ctx->dma_buffer_aligned, ISP_FLEXA_SEG_LUMA_LINES * ctx->width, 0);

    if (published) rtos_set_semaphore(&ctx->frame_sem);
}

static void isp_flexa_frame_worker(beken_thread_arg_t arg)
{
    isp_flexa_frame_ctx_t *ctx = (isp_flexa_frame_ctx_t *)arg;

    rtos_set_semaphore(&ctx->worker_sem);

    while (ctx->worker_run)
    {
        if (rtos_get_semaphore(&ctx->frame_sem, ISP_FLEXA_WORKER_POLL_MS) != BK_OK)
        {
            continue;
        }

        if (!ctx->worker_run)
        {
            break;
        }

        if (ctx->ready_cb != NULL)
        {
            ctx->ready_cb(ctx->frame[ctx->ready_index], ctx->frame_size, ctx->ready_sequence, ctx->user_data);
        }
        else
        {
            ctx->consumer_busy = 0;
        }
    }

    ctx->worker = NULL;
    rtos_set_semaphore(&ctx->worker_sem);
    rtos_delete_thread(NULL);
}

static void isp_flexa_frame_buffers_free(isp_flexa_frame_ctx_t *ctx)
{
    for (uint8_t i = 0; i < ISP_FLEXA_FRAME_BUF_CNT; i++)
    {
        if (ctx->frame[i] != NULL)
        {
            bk_frame_buffer_free(ctx->frame[i]);
            ctx->frame[i] = NULL;
        }
    }
}

static bk_err_t isp_flexa_frame_buffers_alloc(isp_flexa_frame_ctx_t *ctx)
{
    uint32_t luma_size = (uint32_t)ctx->width * ctx->height;

    for (uint8_t i = 0; i < ISP_FLEXA_FRAME_BUF_CNT; i++)
    {
        ctx->frame[i] = (uint8_t *)bk_frame_buffer_malloc(MEM_SLAB_HEAP_UNCODED, ctx->frame_size);
        if (ctx->frame[i] == NULL)
        {
            LOGE("alloc frame buffer %u failed, size %u\n", i, ctx->frame_size);
            isp_flexa_frame_buffers_free(ctx);
            return BK_ERR_NO_MEM;
        }

        /* Neutral black, so the very first encode cannot pick up stale PSRAM. */
        os_memset(ctx->frame[i], 0x10, luma_size);
        os_memset(ctx->frame[i] + luma_size, 0x80, ctx->frame_size - luma_size);

        /* Write-through keeps the CPU-assembled frame visible to the encoder
         * without relying on a full-frame cache flush; optional by platform. */
        (void)bk_frame_buffer_set(ctx->frame[i], BK_FRAME_BUFFER_FLAG_WRITE_THROUGH);
    }

    return BK_OK;
}

bk_err_t isp_flexa_frame_start(void *isp_handle, isp_flexa_frame_ready_cb_t cb, void *user_data)
{
    isp_flexa_frame_ctx_t *ctx = &s_flexa_ctx;
    isp_control_t *isp_control = (isp_control_t *)isp_handle;
    isp_channel_config_t *chn;
    bk_err_t ret;

    if (isp_handle == NULL || cb == NULL)
    {
        return BK_ERR_PARAM;
    }

    if (ctx->started)
    {
        return BK_OK;
    }

    chn = &isp_control->chn[APP_ISP_MP_CHN_ID];
    if (!chn->enable_flexa || chn->y_addr == 0 || chn->u_addr <= chn->y_addr || chn->buf_cnt == 0)
    {
        LOGE("ISP MP channel is not in flexa mode\n");
        return BK_ERR_STATE;
    }

    ctx->cam_handle = app_isp_camera_ctlr_handle_get();
    if (ctx->cam_handle == NULL)
    {
        LOGE("ISP camera controller handle is NULL\n");
        return BK_ERR_STATE;
    }

    os_memset(ctx->frame, 0, sizeof(ctx->frame));
    ctx->width = chn->chn_attr.chnFormat.width;
    ctx->height = chn->chn_attr.chnFormat.height;
    ctx->frame_size = (uint32_t)ctx->width * ctx->height * 3U / 2U;
    ctx->ring_y_addr = chn->y_addr;
    ctx->ring_uv_addr = chn->u_addr;
    ctx->ring_seg_cnt = chn->buf_cnt;
    ctx->fill_index = 0;
    ctx->ready_index = 0;
    ctx->consumer_busy = 0;
    ctx->frame_corrupt = 0;
    ctx->ready_sequence = 0;
    ctx->dropped = 0;
    ctx->ready_cb = cb;
    ctx->user_data = user_data;

    ret = isp_flexa_frame_buffers_alloc(ctx);
    if (ret != BK_OK)
    {
        return ret;
    }

    ret = rtos_init_semaphore(&ctx->frame_sem, 1);
    if (ret != BK_OK)
    {
        LOGE("init frame sem failed: %d\n", ret);
        goto fail_buffers;
    }

    ret = rtos_init_semaphore(&ctx->worker_sem, 1);
    if (ret != BK_OK)
    {
        LOGE("init worker sem failed: %d\n", ret);
        goto fail_frame_sem;
    }

    ctx->worker_run = 1;
    ret = rtos_create_hsram_thread(&ctx->worker,
                                   BEKEN_DEFAULT_WORKER_PRIORITY,
                                   "isp_flexa_frm",
                                   (beken_thread_function_t)isp_flexa_frame_worker,
                                   ISP_FLEXA_WORKER_STACK,
                                   ctx);
    if (ret != BK_OK)
    {
        LOGE("create worker thread failed: %d\n", ret);
        ctx->worker_run = 0;
        goto fail_worker_sem;
    }
    rtos_get_semaphore(&ctx->worker_sem, BEKEN_WAIT_FOREVER);

    /* One 16-line Y slot plus one 8-line UV slot, staged in HSRAM so the blend
     * never reads history straight out of PSRAM. Must exist before the ISRs are armed. */
    ctx->dma_buffer = (uint8_t *)hsram_malloc((uint32_t)ctx->width * ISP_FLEXA_SEG_LUMA_LINES * 3U / 2U + 32U);
    if (ctx->dma_buffer == NULL)
    {
        LOGE("alloc dma staging buffer failed\n");
        ret = BK_ERR_NO_MEM;
        goto fail_worker;
    }
    ctx->dma_buffer_aligned = (uint8_t *)(((uint32_t)(uintptr_t)ctx->dma_buffer + 31) & ~31);
    dma_copy_init();
    LOGI("dma_buffer_aligned: %p\n", ctx->dma_buffer_aligned);

    //FIXME@TODO
    void arch_interrupt_set_priority(uint32_t int_number, uint32_t int_priority);
    arch_interrupt_set_priority(19, 5);

    ret = bk_isp_camera_register_isr_callback(ctx->cam_handle, ISR_TYPE_16LINE_DONE, isp_flexa_frame_line_isr, ctx);
    if (ret != AVDK_ERR_OK)
    {
        LOGE("register line ISR failed: %d\n", ret);
        goto fail_dma_buffer;
    }

    ret = bk_isp_camera_register_isr_callback(ctx->cam_handle, ISR_TYPE_FRAME_COMPLETE, isp_flexa_frame_end_isr, ctx);
    if (ret != AVDK_ERR_OK)
    {
        LOGE("register frame end ISR failed: %d\n", ret);
        (void)bk_isp_camera_deregister_isr_callback(ctx->cam_handle, ISR_TYPE_16LINE_DONE, ctx);
        goto fail_dma_buffer;
    }

    ctx->started = 1;
    LOGI("assembler started %ux%u frame=%u ring_seg=%u\n", ctx->width, ctx->height, ctx->frame_size, ctx->ring_seg_cnt);
    return BK_OK;

fail_dma_buffer:
    dma_copy_wait();
    hsram_free(ctx->dma_buffer);
    ctx->dma_buffer = NULL;
    ctx->dma_buffer_aligned = NULL;
fail_worker:
    ctx->worker_run = 0;
    rtos_get_semaphore(&ctx->worker_sem, BEKEN_WAIT_FOREVER);
fail_worker_sem:
    rtos_deinit_semaphore(&ctx->worker_sem);
fail_frame_sem:
    rtos_deinit_semaphore(&ctx->frame_sem);
fail_buffers:
    isp_flexa_frame_buffers_free(ctx);

    return ret;
}

bk_err_t isp_flexa_frame_stop(void)
{
    isp_flexa_frame_ctx_t *ctx = &s_flexa_ctx;

    if (!ctx->started)
    {
        return BK_OK;
    }

    (void)bk_isp_camera_deregister_isr_callback(ctx->cam_handle, ISR_TYPE_16LINE_DONE, ctx);
    (void)bk_isp_camera_deregister_isr_callback(ctx->cam_handle, ISR_TYPE_FRAME_COMPLETE, ctx);

    /* A prefetch may still be reading a frame buffer; let it retire before the
     * source and destination are handed back to the heaps. */
    dma_copy_wait();

    ctx->worker_run = 0;
    rtos_set_semaphore(&ctx->frame_sem);
    rtos_get_semaphore(&ctx->worker_sem, BEKEN_WAIT_FOREVER);

    rtos_deinit_semaphore(&ctx->worker_sem);
    rtos_deinit_semaphore(&ctx->frame_sem);
    isp_flexa_frame_buffers_free(ctx);

    hsram_free(ctx->dma_buffer);
    ctx->dma_buffer = NULL;
    ctx->dma_buffer_aligned = NULL;

    ctx->started = 0;
    ctx->ready_cb = NULL;
    ctx->cam_handle = NULL;
    LOGI("assembler stopped, dropped=%u\n", ctx->dropped);
    return BK_OK;
}

void isp_flexa_frame_release(void)
{
    s_flexa_ctx.consumer_busy = 0;
}

uint8_t *isp_flexa_frame_buffer(uint8_t index)
{
    if (index >= ISP_FLEXA_FRAME_BUF_CNT)
    {
        return NULL;
    }
    return s_flexa_ctx.frame[index];
}

uint32_t isp_flexa_frame_size(void)
{
    return s_flexa_ctx.frame_size;
}
