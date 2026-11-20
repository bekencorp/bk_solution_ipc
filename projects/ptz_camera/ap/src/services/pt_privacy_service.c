#include "pt_privacy_service.h"

#include <stddef.h>

#include <components/log.h>
#include <os/mem.h>
#include <os/os.h>

#include "pt_settings.h"
#include "pt_state_machine.h"
#include "pt_state_store.h"
#include "pt_ptz_session.h"

#define TAG "pt_privacy"
#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

/* Upper bound for the pipeline teardown/rebuild reported by the state task. */
#define PT_PRIVACY_TRANSITION_TIMEOUT_MS (5000u)

typedef struct {
    bool initialized;
    volatile pt_privacy_state_t state;
    bk_err_t result;
    beken_mutex_t lock;
    beken_semaphore_t done_sem;
} pt_privacy_service_ctx_t;

static pt_privacy_service_ctx_t s_privacy;

static const char *const s_privacy_state_names[] = {
    [PT_PRIVACY_STATE_IDLE] = "idle",
    [PT_PRIVACY_STATE_ENTERING] = "entering",
    [PT_PRIVACY_STATE_EXITING] = "exiting",
    [PT_PRIVACY_STATE_ERROR] = "error",
};

const char *pt_privacy_service_state_name(pt_privacy_state_t state)
{
    if (state > PT_PRIVACY_STATE_ERROR) {
        return "error";
    }
    return s_privacy_state_names[state];
}

bool pt_privacy_service_is_enabled(void)
{
    return pt_settings_get_u8(PT_SLOT_PRIVACY_ENABLE) != 0;
}

bool pt_privacy_service_is_active(void)
{
    return pt_privacy_service_is_enabled() ||
           s_privacy.state != PT_PRIVACY_STATE_IDLE;
}

pt_privacy_state_t pt_privacy_service_get_state(void)
{
    return s_privacy.state;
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

    if (rtos_lock_mutex(&s_privacy.lock) != BK_OK) {
        return;
    }
    if (s_privacy.state != PT_PRIVACY_STATE_ENTERING &&
        s_privacy.state != PT_PRIVACY_STATE_EXITING) {
        /* Timed-out transition: the caller already reported error. */
        (void)rtos_unlock_mutex(&s_privacy.lock);
        return;
    }

    s_privacy.result = result;
    s_privacy.state = (result == BK_OK) ? PT_PRIVACY_STATE_IDLE :
                                          PT_PRIVACY_STATE_ERROR;
    (void)rtos_unlock_mutex(&s_privacy.lock);

    pt_state_store_notify_command_field("image.privacyState");
    (void)rtos_set_semaphore(&s_privacy.done_sem);
}

static void pt_privacy_service_notify_setting(void)
{
    pt_state_store_notify_command_field("image.privacyState");
}

bk_err_t pt_privacy_service_set(bool enabled)
{
    bool previous;
    bool runtime;
    bk_err_t ret;

    if (!s_privacy.initialized) {
        return BK_ERR_STATE;
    }

    /* Entering privacy aborts the mechanism, which would cut the one-shot boot
     * calibration short. Reject the transition before the setting is committed;
     * disabling privacy is always allowed. */
    if (enabled && !pt_privacy_service_is_enabled() &&
        pt_ptz_session_is_calibrating()) {
        LOGW("privacy enable rejected: calibration in progress\r\n");
        return BK_ERR_BUSY;
    }

    if (rtos_lock_mutex(&s_privacy.lock) != BK_OK) {
        return BK_ERR_BUSY;
    }
    if (s_privacy.state == PT_PRIVACY_STATE_ENTERING ||
        s_privacy.state == PT_PRIVACY_STATE_EXITING) {
        (void)rtos_unlock_mutex(&s_privacy.lock);
        LOGW("set rejected: transition in progress\r\n");
        return BK_ERR_BUSY;
    }
    previous = pt_privacy_service_is_enabled();
    if (previous == enabled && s_privacy.state == PT_PRIVACY_STATE_IDLE) {
        (void)rtos_unlock_mutex(&s_privacy.lock);
        return BK_OK;
    }

    /* Drop a completion left over from a previous transition. */
    (void)rtos_get_semaphore(&s_privacy.done_sem, 0);
    s_privacy.state = enabled ? PT_PRIVACY_STATE_ENTERING :
                                PT_PRIVACY_STATE_EXITING;
    s_privacy.result = BK_FAIL;
    runtime = pt_state_machine_get_state() == PT_STATE_WORKING;
    (void)rtos_unlock_mutex(&s_privacy.lock);

    /* Commit first: the RAM value is authoritative even if the runtime
     * transition fails below. Flash persistence is handled by pt_settings. */
    ret = pt_settings_set_u8(PT_SLOT_PRIVACY_ENABLE, enabled ? 1 : 0);
    if (ret != BK_OK) {
        LOGE("persist target=%u failed: %d\r\n", enabled ? 1u : 0u, ret);
        goto fail;
    }
    /* commit-first: the target config value is already committed; the revision is
     * bumped by the entering/exiting state push (matching the design example, so
     * commit and push do not each add one and make the APP see a gap). */
    pt_privacy_service_notify_setting();

    if (!runtime) {
        /* No capture pipeline to rebuild; the setting is applied on the next
         * monitoring start. */
        LOGI("enabled=%u stored, pipeline not running\r\n",
             enabled ? 1u : 0u);
        if (rtos_lock_mutex(&s_privacy.lock) == BK_OK) {
            s_privacy.state = PT_PRIVACY_STATE_IDLE;
            (void)rtos_unlock_mutex(&s_privacy.lock);
        }
        pt_privacy_service_notify_setting();
        return BK_OK;
    }

    /* Push entering/exiting before starting the transition so progress precedes
     * the final result. */
    pt_state_store_flush();
    ret = pt_state_machine_post_simple_event(enabled ? PT_EVT_PRIVACY_ENTER :
                                                      PT_EVT_PRIVACY_EXIT);
    if (ret != BK_OK) {
        LOGE("post privacy event failed: %d\r\n", ret);
        goto fail;
    }

    ret = rtos_get_semaphore(&s_privacy.done_sem,
                             PT_PRIVACY_TRANSITION_TIMEOUT_MS);
    if (ret != BK_OK) {
        LOGE("transition timeout\r\n");
        if (rtos_lock_mutex(&s_privacy.lock) == BK_OK) {
            if (s_privacy.state == PT_PRIVACY_STATE_ENTERING ||
                s_privacy.state == PT_PRIVACY_STATE_EXITING) {
                s_privacy.state = PT_PRIVACY_STATE_ERROR;
                pt_state_store_notify_command_field("image.privacyState");
            }
            (void)rtos_unlock_mutex(&s_privacy.lock);
        }
        return BK_ERR_TIMEOUT;
    }

    if (rtos_lock_mutex(&s_privacy.lock) != BK_OK) {
        return BK_FAIL;
    }
    ret = s_privacy.result;
    (void)rtos_unlock_mutex(&s_privacy.lock);

    LOGI("enabled=%u result=%d\r\n", enabled ? 1u : 0u, ret);
    return ret;

fail:
    if (rtos_lock_mutex(&s_privacy.lock) == BK_OK) {
        s_privacy.state = PT_PRIVACY_STATE_ERROR;
        (void)rtos_unlock_mutex(&s_privacy.lock);
    }
    pt_state_store_notify_command_field("image.privacyState");
    return ret;
}
