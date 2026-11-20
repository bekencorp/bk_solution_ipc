#include <stdint.h>

#include "cli.h"
#include "device_cloud.h"
#include "pt_hardware_service.h"
#include "pt_light_service.h"
#include "pt_monitor_service.h"
#include "pt_qr_provision_service.h"
#include "pt_siren.h"
#include "pt_state_machine.h"
#include <components/system.h>
#include <os/os.h>
#include <os/str.h>

static char pt_state_cli_norm_char(char c)
{
    if (c >= 'a' && c <= 'z') {
        return c - 'a' + 'A';
    }
    if (c == '-') {
        return '_';
    }
    return c;
}

static int pt_state_cli_name_equal(const char *lhs, const char *rhs)
{
    if (!lhs || !rhs) {
        return 0;
    }

    while (*lhs && *rhs) {
        if (pt_state_cli_norm_char(*lhs) != pt_state_cli_norm_char(*rhs)) {
            return 0;
        }
        lhs++;
        rhs++;
    }

    return *lhs == '\0' && *rhs == '\0';
}

static int pt_state_cli_name_starts_with(const char *text, const char *prefix)
{
    if (!text || !prefix) {
        return 0;
    }

    while (*prefix) {
        if (pt_state_cli_norm_char(*text) != pt_state_cli_norm_char(*prefix)) {
            return 0;
        }
        text++;
        prefix++;
    }

    return 1;
}

static int pt_state_cli_match_name(const char *text, const char *name, const char *prefix)
{
    if (pt_state_cli_name_equal(text, name)) {
        return 1;
    }

    if (prefix && pt_state_cli_name_starts_with(text, prefix)) {
        return pt_state_cli_name_equal(text + os_strlen(prefix), name);
    }

    return 0;
}

static int pt_state_cli_parse_u32(const char *text, uint32_t *value)
{
    char *end = NULL;
    unsigned long parsed;

    if (!text || !value || text[0] == '\0') {
        return 0;
    }

    parsed = os_strtoul(text, &end, 0);
    if (end == text || !end || *end != '\0') {
        return 0;
    }

    *value = (uint32_t)parsed;
    return 1;
}

static int pt_state_cli_parse_i32(const char *text, int *value)
{
    uint32_t parsed;
    int sign = 1;

    if (!text || !value || text[0] == '\0') {
        return 0;
    }

    if (text[0] == '-') {
        sign = -1;
        text++;
    }

    if (!pt_state_cli_parse_u32(text, &parsed)) {
        return 0;
    }

    *value = (sign < 0) ? -(int)parsed : (int)parsed;
    return 1;
}

static int pt_state_cli_parse_state(const char *text, pt_state_t *state)
{
    uint32_t value;

    if (!text || !state) {
        return 0;
    }

    if (pt_state_cli_parse_u32(text, &value)) {
        if (value >= PT_STATE_MAX) {
            return 0;
        }
        *state = (pt_state_t)value;
        return 1;
    }

    for (uint32_t i = 0; i < PT_STATE_MAX; i++) {
        if (pt_state_cli_match_name(text, pt_state_machine_state_name((pt_state_t)i), "PT_STATE_")) {
            *state = (pt_state_t)i;
            return 1;
        }
    }

    return 0;
}

static int pt_state_cli_parse_event(const char *text, pt_event_id_t *event)
{
    uint32_t value;

    if (!text || !event) {
        return 0;
    }

    if (pt_state_cli_parse_u32(text, &value)) {
        if (value >= PT_EVT_MAX) {
            return 0;
        }
        *event = (pt_event_id_t)value;
        return 1;
    }

    for (uint32_t i = 0; i < PT_EVT_MAX; i++) {
        if (pt_state_cli_match_name(text, pt_state_machine_event_name((pt_event_id_t)i), "PT_EVT_")) {
            *event = (pt_event_id_t)i;
            return 1;
        }
    }

    return 0;
}

static void pt_state_cli_usage(void)
{
    bk_printf("usage:\r\n");
    bk_printf("  pt_state status\r\n");
    bk_printf("  pt_state list\r\n");
    bk_printf("  pt_state set <state_id|state_name>\r\n");
    bk_printf("  pt_state post <event_id|event_name> [result]\r\n");
    bk_printf("example:\r\n");
    bk_printf("  pt_state set WORKING\r\n");
    bk_printf("  pt_state post PROVISION_CONFIG_READY\r\n");
    bk_printf("  pt_state post CLOUD_CONNECTED\r\n");
    bk_printf("  pt_state post PT_EVT_SERVICE_ERROR -1\r\n");
}

static void pt_state_cli_print_list(void)
{
    bk_printf("[pt_state] states:\r\n");
    for (uint32_t i = 0; i < PT_STATE_MAX; i++) {
        bk_printf("  %u: %s\r\n", (unsigned int)i,
                  pt_state_machine_state_name((pt_state_t)i));
    }

    bk_printf("[pt_state] events:\r\n");
    for (uint32_t i = 0; i < PT_EVT_MAX; i++) {
        bk_printf("  %u: %s\r\n", (unsigned int)i,
                  pt_state_machine_event_name((pt_event_id_t)i));
    }
}

static void pt_state_cli_print_status(void)
{
    pt_state_t state = pt_state_machine_get_state();

    bk_printf("[pt_state] state=%s(%u)\r\n",
              pt_state_machine_state_name(state), (unsigned int)state);
    bk_printf("[pt_state] actual registered=%u cloud=%u camera=%u monitor=%u qr=%u\r\n",
              (unsigned int)device_cloud_is_registered(),
              (unsigned int)device_cloud_is_online(),
              (unsigned int)pt_hardware_service_camera_is_on(),
              (unsigned int)pt_monitor_service_is_running(),
              (unsigned int)pt_qr_provision_service_is_running());
}

static void pt_state_cli_cmd(char *pcWriteBuffer, int xWriteBufferLen, int argc, char **argv)
{
    int ret = BK_FAIL;

    if (argc < 2) {
        pt_state_cli_usage();
        goto out;
    }

    if (os_strcmp(argv[1], "status") == 0) {
        pt_state_cli_print_status();
        ret = BK_OK;
    } else if (os_strcmp(argv[1], "list") == 0) {
        pt_state_cli_print_list();
        ret = BK_OK;
    } else if ((os_strcmp(argv[1], "set") == 0 || os_strcmp(argv[1], "state") == 0) && argc >= 3) {
        pt_state_t state;

        if (!pt_state_cli_parse_state(argv[2], &state)) {
            pt_state_cli_usage();
            goto out;
        }

        ret = pt_state_machine_set_state(state);
        if (ret == BK_OK) {
            bk_printf("[pt_state] set state=%s(%u)\r\n",
                      pt_state_machine_state_name(state), (unsigned int)state);
        }
    } else if ((os_strcmp(argv[1], "post") == 0 ||
                os_strcmp(argv[1], "event") == 0 ||
                os_strcmp(argv[1], "inject") == 0) && argc >= 3) {
        pt_event_id_t event_id;
        int result = BK_OK;

        if (!pt_state_cli_parse_event(argv[2], &event_id)) {
            pt_state_cli_usage();
            goto out;
        }

        if (argc >= 4 && !pt_state_cli_parse_i32(argv[3], &result)) {
            pt_state_cli_usage();
            goto out;
        }
        if (argc >= 5) {
            pt_state_cli_usage();
            goto out;
        }

        ret = pt_state_machine_post_event(event_id, result, NULL, 0);
        if (ret == BK_OK) {
            bk_printf("[pt_state] post event=%s(%u) result=%d\r\n",
                      pt_state_machine_event_name(event_id),
                      (unsigned int)event_id,
                      result);
        }
    } else {
        pt_state_cli_usage();
    }

out:
    if (pcWriteBuffer) {
        os_snprintf(pcWriteBuffer, xWriteBufferLen, "%s", ret == BK_OK ? CLI_CMD_RSP_SUCCEED : CLI_CMD_RSP_ERROR);
    }
}

static void pt_isp_luma_cli_cmd(char *pcWriteBuffer, int xWriteBufferLen,
                                int argc, char **argv)
{
    bk_err_t ret = BK_FAIL;
    uint32_t luminance = 0;

    (void)argv;
    if (argc != 1) {
        bk_printf("usage: pt_isp_luma\r\n");
        goto out;
    }

    ret = pt_light_service_get_luminance(&luminance);
    if (ret != BK_OK) {
        bk_printf("[pt_isp_luma] ISP not ready or query failed, ret=%d\r\n",
                  ret);
    } else {
        bk_printf("[pt_isp_luma] luminance=%u scale=1000\r\n",
                  (unsigned int)luminance);
    }

out:
    if (pcWriteBuffer) {
        os_snprintf(pcWriteBuffer, xWriteBufferLen, "%s",
                    ret == BK_OK ? CLI_CMD_RSP_SUCCEED :
                                   CLI_CMD_RSP_ERROR);
    }
}

static void pt_siren_cli_print(void)
{
    bool on = false;
    uint16_t sec = 0u;

    (void)pt_siren_get(&on);
    (void)pt_siren_get_duration(&sec);
    bk_printf("[pt_siren] state=%s duration=%us range=[%u,%u]\r\n",
              on ? "on" : "off", (unsigned int)sec,
              (unsigned int)PT_SIREN_MIN_SEC, (unsigned int)PT_SIREN_MAX_SEC);
}

static void pt_siren_cli_usage(void)
{
    bk_printf("usage:\r\n");
    bk_printf("  pt_siren state\r\n");
    bk_printf("  pt_siren on | off\r\n");
    bk_printf("  pt_siren motion\r\n");
    bk_printf("  pt_siren dur [sec]\r\n");
    bk_printf("example:\r\n");
    bk_printf("  pt_siren dur 60\r\n");
    bk_printf("  pt_siren on\r\n");
}

static void pt_siren_cli_cmd(char *pcWriteBuffer, int xWriteBufferLen, int argc, char **argv)
{
    bk_err_t ret = BK_FAIL;
    uint32_t value = 0u;

    if (argc < 2) {
        pt_siren_cli_usage();
        goto out;
    }

    if (os_strcmp(argv[1], "state") == 0) {
        pt_siren_cli_print();
        ret = BK_OK;
    } else if (os_strcmp(argv[1], "on") == 0) {
        ret = pt_siren_set(true);
        bk_printf("[pt_siren] manual on ret=%d\r\n", ret);
    } else if (os_strcmp(argv[1], "off") == 0) {
        ret = pt_siren_set(false);
        bk_printf("[pt_siren] off ret=%d\r\n", ret);
    } else if (os_strcmp(argv[1], "motion") == 0) {
        pt_siren_on_motion();
        ret = BK_OK;
    } else if (os_strcmp(argv[1], "dur") == 0) {
        if (argc < 3) {
            pt_siren_cli_print();
            ret = BK_OK;
            goto out;
        }
        if (!pt_state_cli_parse_u32(argv[2], &value) || value > 0xFFFFu) {
            pt_siren_cli_usage();
            goto out;
        }
        ret = pt_siren_set_duration((uint16_t)value);
        bk_printf("[pt_siren] set duration=%u ret=%d\r\n",
                  (unsigned int)value, ret);
    } else {
        pt_siren_cli_usage();
    }

out:
    if (pcWriteBuffer) {
        os_snprintf(pcWriteBuffer, xWriteBufferLen, "%s",
                    ret == BK_OK ? CLI_CMD_RSP_SUCCEED : CLI_CMD_RSP_ERROR);
    }
}

static const struct cli_command s_pt_state_commands[] =
{
    {"pt_state", "pt_state status | list | set <state> | post <event> [result] [value]", pt_state_cli_cmd},
};
static const struct cli_command s_pt_isp_luma_commands[] =
{
    {"pt_isp_luma", "query current ISP exposure luminance", pt_isp_luma_cli_cmd},
};

static const struct cli_command s_pt_siren_commands[] =
{
    {"pt_siren", "pt_siren state | on | off | motion | dur [sec]", pt_siren_cli_cmd},
};

int cli_pt_state_init(void)
{
    return cli_register_commands(s_pt_state_commands,
                                 sizeof(s_pt_state_commands) / sizeof(s_pt_state_commands[0]));
}

int cli_pt_isp_luma_init(void)
{
    return cli_register_commands(
        s_pt_isp_luma_commands,
        sizeof(s_pt_isp_luma_commands) / sizeof(s_pt_isp_luma_commands[0]));
}

int cli_pt_siren_init(void)
{
    return cli_register_commands(
        s_pt_siren_commands,
        sizeof(s_pt_siren_commands) / sizeof(s_pt_siren_commands[0]));
}
