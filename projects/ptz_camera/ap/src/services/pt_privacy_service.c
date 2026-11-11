#include "pt_privacy_service.h"

#include <stddef.h>

#include <components/log.h>
#include <os/mem.h>
#include <os/os.h>

#include "pt_settings.h"
#include "pt_state_machine.h"

#define TAG "pt_privacy"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

/* Upper bound for the pipeline teardown/rebuild reported by the state task. */
#define PT_PRIVACY_TRANSITION_TIMEOUT_MS (5000u)

typedef struct {
    bool initialized;
    bool transitioning;
    bk_err_t result;
    beken_mutex_t lock;
    beken_semaphore_t done_sem;
} pt_privacy_service_ctx_t;

static pt_privacy_service_ctx_t s_privacy;

bool pt_privacy_service_is_enabled(void)
{
    return pt_settings_get_u8(PT_SLOT_PRIVACY_ENABLE) != 0;
}

bk_err_t pt_privacy_service_init(void)
{
    bk_err_t ret;

    if (s_privacy.initialized) {
        return BK_OK;
    }

    os_memset(&s_privacy, 0, sizeof(s_privacy));
    ret = rtos_init_mutex(&s_privacy.lock);
    if (ret != BK_OK) {
        return ret;
    }
    ret = rtos_init_semaphore(&s_privacy.done_sem, 1);
    if (ret != BK_OK) {
        (void)rtos_deinit_mutex(&s_privacy.lock);
        s_privacy.lock = NULL;
        return ret;
    }

    s_privacy.initialized = true;
    LOGI("init, enabled=%u\r\n", pt_privacy_service_is_enabled() ? 1u : 0u);
    return BK_OK;
}

void pt_privacy_service_notify_result(bk_err_t result)
{
    if (!s_privacy.initialized) {
        return;
    }

    if (rtos_lock_mutex(&s_privacy.lock) == BK_OK) {
        s_privacy.result = result;
        (void)rtos_unlock_mutex(&s_privacy.lock);
    }
    (void)rtos_set_semaphore(&s_privacy.done_sem);
}

/* Clear the busy flag and report the stored transition result. */
static bk_err_t pt_privacy_service_finish(void)
{
    bk_err_t result = BK_FAIL;

    if (rtos_lock_mutex(&s_privacy.lock) != BK_OK) {
        return BK_FAIL;
    }
    result = s_privacy.result;
    s_privacy.transitioning = false;
    (void)rtos_unlock_mutex(&s_privacy.lock);
    return result;
}

static bk_err_t pt_privacy_service_persist(bool enabled)
{
    bk_err_t ret;

    ret = pt_settings_set_u8(PT_SLOT_PRIVACY_ENABLE, enabled ? 1 : 0);
    if (ret != BK_OK) {
        return ret;
    }
    /* Privacy is a safety setting: do not leave it in the debounce queue. */
    return pt_settings_flush();
}

bk_err_t pt_privacy_service_set(bool enabled)
{
    bool previous;
    bk_err_t ret;

    if (!s_privacy.initialized) {
        return BK_ERR_STATE;
    }

    if (rtos_lock_mutex(&s_privacy.lock) != BK_OK) {
        return BK_ERR_BUSY;
    }
    if (s_privacy.transitioning) {
        (void)rtos_unlock_mutex(&s_privacy.lock);
        LOGW("set rejected: transition in progress\r\n");
        return BK_ERR_BUSY;
    }
    previous = pt_settings_get_u8(PT_SLOT_PRIVACY_ENABLE) != 0;
    if (previous == enabled) {
        (void)rtos_unlock_mutex(&s_privacy.lock);
        return BK_OK;
    }
    /* Drop a completion left over from a previously timed-out transition. */
    (void)rtos_get_semaphore(&s_privacy.done_sem, 0);
    s_privacy.transitioning = true;
    s_privacy.result = BK_FAIL;
    (void)rtos_unlock_mutex(&s_privacy.lock);

    ret = pt_privacy_service_persist(enabled);
    if (ret != BK_OK) {
        (void)pt_privacy_service_persist(previous);
        goto out;
    }

    if (pt_state_machine_get_state() != PT_STATE_WORKING) {
        /* No capture pipeline to tear down yet; the persisted flag is applied
         * the next time monitoring starts. */
        LOGI("enabled=%u stored, pipeline not running\r\n",
             enabled ? 1u : 0u);
        ret = BK_OK;
        goto out;
    }

    ret = pt_state_machine_post_simple_event(enabled ? PT_EVT_PRIVACY_ENTER :
                                                      PT_EVT_PRIVACY_EXIT);
    if (ret != BK_OK) {
        (void)pt_privacy_service_persist(previous);
        goto out;
    }

    ret = rtos_get_semaphore(&s_privacy.done_sem,
                             PT_PRIVACY_TRANSITION_TIMEOUT_MS);
    if (ret != BK_OK) {
        LOGE("transition timeout\r\n");
        ret = BK_ERR_TIMEOUT;
        goto out;
    }

    ret = pt_privacy_service_finish();
    LOGI("enabled=%u result=%d\r\n", enabled ? 1u : 0u, ret);
    return ret;

out:
    if (rtos_lock_mutex(&s_privacy.lock) == BK_OK) {
        s_privacy.transitioning = false;
        (void)rtos_unlock_mutex(&s_privacy.lock);
    }
    return ret;
}
