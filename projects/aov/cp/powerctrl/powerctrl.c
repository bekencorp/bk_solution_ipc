#include <string.h>
#include <os/mem.h>
#include <os/os.h>
#include "os/str.h"
#include "powerctrl.h"
#include "db_ipc_msg.h"
//#include "bk_ef.h"
#include <driver/aon_rtc.h>
#include <driver/pwr_clk.h>
#include "modules/cif_common.h"
#include "aov_debug.h"


#define PL_TAG "PL"
#define LOGI(...)   BK_LOGI(PL_TAG, ##__VA_ARGS__)
#define LOGW(...)   BK_LOGW(PL_TAG, ##__VA_ARGS__)
#define LOGE(...)   BK_LOGE(PL_TAG, ##__VA_ARGS__)
#define LOGD(...)   BK_LOGD(PL_TAG, ##__VA_ARGS__)
#define LOGV(...)   BK_LOGV(PL_TAG, ##__VA_ARGS__)
#define LOG_RAW(...)   BK_LOG_RAW(PL_TAG, ##__VA_ARGS__)

pl_wakeup_t pl_wakeup_env = {
    .wakeup_reason    = 0,
    .timer            = {0},
    .delay_action     = 0,
    .delay_arg1       = 0,
    .delay_arg2       = 0
};

#if AOV_DEBUG_TIMER
static pl_powerdown_time_t s_pd_time;
#endif

void pl_wakeup_host(uint32_t flag)
{
    LOGI("%s %d\n", __func__, __LINE__);
    pl_set_wakeup_reason(flag);
    bk_pm_module_vote_boot_ap_ctrl(PM_BOOT_AP_MODULE_NAME_APP,PM_POWER_MODULE_STATE_ON);
    cif_power_up_host();
    bk_wifi_send_listen_interval_req(1);
}

bk_err_t pl_power_down_host(void)
{
    bk_err_t ret;

    LOGI("%s %d\n", __func__, __LINE__);
    pl_reset_wakeup_reason();
#if AOV_DEBUG_TIMER
    uint64_t start_us = bk_aon_rtc_get_us();
#endif
    /*
     * Blocks until the AP publishes sleep-ready, is powered off, and the
     * POWER_OFF callbacks have run. This is the AP-side cost of the
     * handshake, not CP sleep IO.
     */
    ret = bk_pm_module_vote_boot_ap_ctrl(PM_BOOT_AP_MODULE_NAME_APP,
                                         PM_POWER_MODULE_STATE_OFF);
#if AOV_DEBUG_TIMER
    uint64_t ack_us = bk_aon_rtc_get_us();
#endif
    cif_power_down_host();
#if AOV_DEBUG_TIMER
    uint64_t cif_us = bk_aon_rtc_get_us();
#endif
    bk_wifi_send_listen_interval_req(10);
#if AOV_DEBUG_TIMER
    uint64_t end_us = bk_aon_rtc_get_us();

    s_pd_time.ap_ack_us = (uint32_t)(ack_us - start_us);
    s_pd_time.cif_io_us = (uint32_t)(cif_us - ack_us);
    s_pd_time.wifi_io_us = (uint32_t)(end_us - cif_us);
    s_pd_time.done_us = end_us;
    s_pd_time.valid = true;
#endif
    return ret;
}

bool pl_power_down_time_get(pl_powerdown_time_t *out)
{
#if AOV_DEBUG_TIMER
    if (out == NULL || !s_pd_time.valid) {
        return false;
    }
    *out = s_pd_time;
    s_pd_time.valid = false;
    return true;
#else
    (void)out;
    return false;
#endif
}

void pl_start_lv_sleep(void)
{
    LOGI("%s %d\n", __func__, __LINE__);
    cif_start_lv_sleep();
}

void pl_exit_lv_sleep(void)
{
    LOGI("%s %d\n", __func__, __LINE__);
    cif_exit_sleep();
}