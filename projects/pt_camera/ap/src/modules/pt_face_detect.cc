#include "pt_face_detect.h"

extern "C" {
#include <common/avdk_pixel_types.h>
#include <common/bk_include.h>
#include <os/mem.h>
#include <os/os.h>
}

#include "box.h"
#include "tflm_face_detect.h"

#include <new>

#define PT_FACE_INPUT_WIDTH  (320u)
#define PT_FACE_INPUT_HEIGHT (320u)

typedef struct {
    FaceDetectModel *model;
    bool model_inited;
    uint32_t frame_id;
    pt_face_detect_result_t result;
} pt_face_detect_ctx_t;

static pt_face_detect_ctx_t *s_face_ctx = nullptr;

static void pt_face_detect_copy_result(pt_face_detect_result_t *result)
{
    if (result == nullptr) {
        return;
    }

    if (s_face_ctx == nullptr) {
        os_memset(result, 0, sizeof(*result));
        return;
    }

    uint32_t int_level = rtos_disable_int();
    os_memcpy(result, &s_face_ctx->result, sizeof(*result));
    rtos_enable_int(int_level);
}

static void pt_face_detect_box_cb(Box *boxes, int count)
{
    if (s_face_ctx == nullptr) {
        return;
    }

    pt_face_detect_result_t next = {};
    int copy_count = 0;

    next.frame_id = s_face_ctx->frame_id;
    next.timestamp_ms = rtos_get_time();
    next.width = PT_FACE_INPUT_WIDTH;
    next.height = PT_FACE_INPUT_HEIGHT;

    if (boxes != nullptr && count > 0) {
        copy_count = count > PT_FACE_DETECT_MAX_BOXES ?
            PT_FACE_DETECT_MAX_BOXES : count;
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
    os_memcpy(&s_face_ctx->result, &next, sizeof(next));
    rtos_enable_int(int_level);
}

static bk_err_t pt_face_detect_model_init(void)
{
    if (s_face_ctx == nullptr || s_face_ctx->model == nullptr) {
        return BK_ERR_STATE;
    }
    if (s_face_ctx->model_inited) {
        return BK_OK;
    }

    int ret = s_face_ctx->model->init();
    if (ret != BK_OK) {
        return BK_FAIL;
    }

    s_face_ctx->model_inited = true;
    return BK_OK;
}

bk_err_t pt_face_detect_init(void)
{
    if (s_face_ctx != nullptr && s_face_ctx->model != nullptr) {
        return BK_OK;
    }

    s_face_ctx = (pt_face_detect_ctx_t *)os_malloc(sizeof(*s_face_ctx));
    if (s_face_ctx == nullptr) {
        return BK_ERR_NO_MEM;
    }
    os_memset(s_face_ctx, 0, sizeof(*s_face_ctx));

    void *model_mem = os_malloc(sizeof(FaceDetectModel));
    if (model_mem == nullptr) {
        os_free(s_face_ctx);
        s_face_ctx = nullptr;
        return BK_ERR_NO_MEM;
    }

    s_face_ctx->model = new (model_mem) FaceDetectModel();
    s_face_ctx->model->LogEnable(true);
    s_face_ctx->model->setBoxDetectionCallback(pt_face_detect_box_cb);
    return BK_OK;
}

bk_err_t pt_face_detect_run_frame(const uint8_t *frame, uint32_t frame_len,
                                  pt_face_detect_result_t *result)
{
    if (frame == nullptr || frame_len == 0 || result == nullptr) {
        return BK_ERR_PARAM;
    }

    if (s_face_ctx == nullptr || s_face_ctx->model == nullptr) {
        bk_err_t init_ret = pt_face_detect_init();
        if (init_ret != BK_OK) {
            return init_ret;
        }
    }

    bk_err_t model_ret = pt_face_detect_model_init();
    if (model_ret != BK_OK) {
        return model_ret;
    }

    s_face_ctx->frame_id++;
    int count = s_face_ctx->model->run((uint8_t *)frame,
                                       frame_len,
                                       BK_PIXEL_FORMAT_BGRA8888);
    (void)count;

    pt_face_detect_copy_result(result);
    return BK_OK;
}

bk_err_t pt_face_detect_get_result(pt_face_detect_result_t *result)
{
    if (result == nullptr) {
        return BK_ERR_PARAM;
    }

    pt_face_detect_copy_result(result);
    return BK_OK;
}
