#include "pt_person_detect.h"

extern "C" {
#include <common/avdk_pixel_types.h>
#include <common/bk_include.h>
#include <components/bk_frame_buffer.h>
#include <os/mem.h>
#include <os/os.h>
}

#include "box.h"

#include <new>

#if CONFIG_TFLM_PERSON_DETECTION_GRAY
#include "tflm_person_detect.h"

typedef struct {
    PersonDetectModel *model;
    bool model_inited;
    bool infer_enabled;
    uint32_t frame_id;
    pt_person_detect_result_t result;
} pt_person_detect_ctx_t;

static pt_person_detect_ctx_t *s_person_ctx = nullptr;

static void *pt_person_detect_alloc(uint32_t size)
{
    return bk_frame_buffer_malloc(MEM_SLAB_HEAP_UNCODED, size);
}

static void pt_person_detect_free(void *ptr)
{
    if (ptr != nullptr) {
        bk_frame_buffer_free(ptr);
    }
}

static void pt_person_detect_copy_result(pt_person_detect_result_t *result)
{
    if (result == nullptr) {
        return;
    }

    if (s_person_ctx == nullptr) {
        os_memset(result, 0, sizeof(*result));
        return;
    }

    uint32_t int_level = rtos_disable_int();
    os_memcpy(result, &s_person_ctx->result, sizeof(*result));
    rtos_enable_int(int_level);
}

static void pt_person_detect_box_cb(Box *boxes, int count)
{
    if (s_person_ctx == nullptr) {
        return;
    }

    pt_person_detect_result_t next = {};
    int copy_count = 0;

    next.frame_id = s_person_ctx->frame_id;
    next.timestamp_ms = rtos_get_time();
    next.width = PT_PERSON_INPUT_WIDTH;
    next.height = PT_PERSON_INPUT_HEIGHT;

    if (boxes != nullptr && count > 0) {
        copy_count = count > PT_PERSON_DETECT_MAX_BOXES ?
            PT_PERSON_DETECT_MAX_BOXES : count;
        for (int i = 0; i < copy_count; i++) {
            next.boxes[i].x = boxes[i].x;
            next.boxes[i].y = boxes[i].y;
            next.boxes[i].w = boxes[i].w;
            next.boxes[i].h = boxes[i].h;
            next.boxes[i].score = boxes[i].score;
        }
    }

    next.count = (uint8_t)copy_count;
    next.detected = copy_count > 0 ? 1 : 0;

    uint32_t int_level = rtos_disable_int();
    os_memcpy(&s_person_ctx->result, &next, sizeof(next));
    rtos_enable_int(int_level);
}

static void pt_person_detect_free_ctx(void)
{
    if (s_person_ctx == nullptr) {
        return;
    }

    if (s_person_ctx->model != nullptr) {
        if (s_person_ctx->model_inited) {
            (void)s_person_ctx->model->deinit();
            s_person_ctx->model_inited = false;
        }
        s_person_ctx->model->~PersonDetectModel();
        pt_person_detect_free(s_person_ctx->model);
        s_person_ctx->model = nullptr;
    }

    pt_person_detect_free(s_person_ctx);
    s_person_ctx = nullptr;
}

static bk_err_t pt_person_detect_model_init(void)
{
    if (s_person_ctx == nullptr || s_person_ctx->model == nullptr) {
        return BK_ERR_STATE;
    }
    if (s_person_ctx->model_inited) {
        return BK_OK;
    }

    int ret = s_person_ctx->model->init();
    if (ret != BK_OK) {
        return BK_FAIL;
    }

    s_person_ctx->model_inited = true;
    return BK_OK;
}

bk_err_t pt_person_detect_init(void)
{
    if (s_person_ctx != nullptr && s_person_ctx->model != nullptr) {
        return pt_person_detect_model_init();
    }

    s_person_ctx = (pt_person_detect_ctx_t *)pt_person_detect_alloc(sizeof(*s_person_ctx));
    if (s_person_ctx == nullptr) {
        return BK_ERR_NO_MEM;
    }
    os_memset(s_person_ctx, 0, sizeof(*s_person_ctx));

    void *model_mem = pt_person_detect_alloc(sizeof(PersonDetectModel));
    if (model_mem == nullptr) {
        pt_person_detect_free_ctx();
        return BK_ERR_NO_MEM;
    }

    s_person_ctx->model = new (model_mem) PersonDetectModel();
    s_person_ctx->model->LogEnable(true);
    s_person_ctx->model->setBoxDetectionCallback(pt_person_detect_box_cb);

    bk_err_t ret = pt_person_detect_model_init();
    if (ret != BK_OK) {
        pt_person_detect_free_ctx();
        return ret;
    }

    return BK_OK;
}

bk_err_t pt_person_detect_deinit(void)
{
    pt_person_detect_free_ctx();
    return BK_OK;
}

bk_err_t pt_person_detect_run_frame(const uint8_t *frame, uint32_t frame_len,
                                    pt_person_detect_result_t *result)
{
    if (frame == nullptr || frame_len < PT_PERSON_INPUT_GRAY_BYTES) {
        return BK_ERR_PARAM;
    }

    if (s_person_ctx == nullptr || s_person_ctx->model == nullptr) {
        return BK_ERR_STATE;
    }

    bk_err_t model_ret = pt_person_detect_model_init();
    if (model_ret != BK_OK) {
        return model_ret;
    }

    s_person_ctx->frame_id++;
    int count = s_person_ctx->model->run((uint8_t *)frame,
                                         frame_len,
                                         BK_PIXEL_FORMAT_NV12);
    if (count < 0) {
        if (result != nullptr) {
            pt_person_detect_copy_result(result);
        }
        return BK_FAIL;
    }

    if (result != nullptr) {
        pt_person_detect_copy_result(result);
    }
    return BK_OK;
}

bk_err_t pt_person_detect_get_result(pt_person_detect_result_t *result)
{
    if (result == nullptr) {
        return BK_ERR_PARAM;
    }

    pt_person_detect_copy_result(result);
    return BK_OK;
}

bool pt_person_detect_is_inited(void)
{
    return s_person_ctx != nullptr &&
           s_person_ctx->model != nullptr &&
           s_person_ctx->model_inited;
}

bool pt_person_detect_is_enabled(void)
{
    return s_person_ctx != nullptr && s_person_ctx->infer_enabled;
}

bk_err_t pt_person_detect_set_enabled(bool enabled)
{
    if (!pt_person_detect_is_inited()) {
        return BK_ERR_STATE;
    }

    s_person_ctx->infer_enabled = enabled;
    return BK_OK;
}

#else /* !CONFIG_TFLM_PERSON_DETECTION_GRAY */

bk_err_t pt_person_detect_init(void)
{
    return BK_ERR_NOT_SUPPORT;
}

bk_err_t pt_person_detect_deinit(void)
{
    return BK_OK;
}

bk_err_t pt_person_detect_run_frame(const uint8_t *frame, uint32_t frame_len,
                                    pt_person_detect_result_t *result)
{
    (void)frame;
    (void)frame_len;
    if (result != nullptr) {
        os_memset(result, 0, sizeof(*result));
    }
    return BK_ERR_NOT_SUPPORT;
}

bk_err_t pt_person_detect_get_result(pt_person_detect_result_t *result)
{
    if (result == nullptr) {
        return BK_ERR_PARAM;
    }
    os_memset(result, 0, sizeof(*result));
    return BK_ERR_NOT_SUPPORT;
}

bool pt_person_detect_is_inited(void)
{
    return false;
}

bool pt_person_detect_is_enabled(void)
{
    return false;
}

bk_err_t pt_person_detect_set_enabled(bool enabled)
{
    (void)enabled;
    return BK_ERR_NOT_SUPPORT;
}

#endif /* CONFIG_TFLM_PERSON_DETECTION_GRAY */
