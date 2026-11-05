#include "doorbell_capabilities.h"

#include <stddef.h>

#include <components/log.h>
#include <os/str.h>

#define TAG "db_cap"

#define LOGI(...) BK_LOGI(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

/* The bitmap takes about 28B and the options of all parameterized capabilities
 * about 600B; the rest is headroom for capabilities added later */
#define DOORBELL_CAPABILITY_FRAGMENT_SIZE 768

static bool s_cap_ready;
static char s_cap_fragment[DOORBELL_CAPABILITY_FRAGMENT_SIZE];

bk_err_t doorbell_capabilities_register(const doorbell_capability_t *table,
                                        uint32_t count)
{
    uint32_t i;
    uint32_t offset;
    uint32_t word_count;
    uint32_t bitmap[DOORBELL_CAP_MAX_WORD_COUNT] = { 0 };
    bool has_options = false;
    int n;

    if (table == NULL || count == 0) {
        LOGE("register invalid table, count=%u\r\n", count);
        return BK_ERR_PARAM;
    }

    for (i = 0; i < count; i++) {
        if (table[i].id == 0 || table[i].id > DOORBELL_CAP_MAX_COUNT) {
            LOGE("capability id %u out of range\r\n", table[i].id);
            return BK_ERR_PARAM;
        }
        if (table[i].supported) {
            uint32_t id = table[i].id;

            bitmap[(id - 1) / 32] |= (uint32_t)1 << ((id - 1) % 32);
        }
    }

    /* Emit only up to the highest word with a bit set; trailing all-zero words
     * take no space in the payload */
    word_count = 1;
    for (i = 0; i < DOORBELL_CAP_MAX_WORD_COUNT; i++) {
        if (bitmap[i] != 0) {
            word_count = i + 1;
        }
    }

    s_cap_ready = false;

    n = os_snprintf(s_cap_fragment, sizeof(s_cap_fragment), ",\"bitmap\":[");
    if (n < 0 || (size_t)n >= sizeof(s_cap_fragment)) {
        LOGE("build bitmap head failed\r\n");
        return BK_ERR_NO_MEM;
    }
    offset = (uint32_t)n;

    for (i = 0; i < word_count; i++) {
        n = os_snprintf(s_cap_fragment + offset, sizeof(s_cap_fragment) - offset,
                        "%s\"0x%08X\"", i == 0 ? "" : ",", (unsigned int)bitmap[i]);
        if (n < 0 || (size_t)n >= sizeof(s_cap_fragment) - offset) {
            LOGE("build bitmap word %u failed\r\n", i);
            return BK_ERR_NO_MEM;
        }
        offset += (uint32_t)n;
    }

    n = os_snprintf(s_cap_fragment + offset, sizeof(s_cap_fragment) - offset, "]");
    if (n < 0 || (size_t)n >= sizeof(s_cap_fragment) - offset) {
        LOGE("build bitmap tail failed\r\n");
        return BK_ERR_NO_MEM;
    }
    offset += (uint32_t)n;

    for (i = 0; i < count; i++) {
        const char *body;
        uint32_t body_len;

        if (!table[i].supported || table[i].options_json == NULL) {
            continue;
        }
        body = table[i].options_json;
        body_len = (uint32_t)os_strlen(body);
        if (body_len < 2 || body[0] != '{' || body[body_len - 1] != '}') {
            LOGW("capability %u options is not a JSON object, skipped\r\n", table[i].id);
            continue;
        }

        n = os_snprintf(s_cap_fragment + offset, sizeof(s_cap_fragment) - offset,
                        "%s{\"id\":%u,%.*s}",
                        has_options ? "," : ",\"options\":[",
                        (unsigned int)table[i].id,
                        (int)(body_len - 2), body + 1);
        if (n < 0 || (size_t)n >= sizeof(s_cap_fragment) - offset) {
            LOGE("build options fragment failed at capability %u\r\n", table[i].id);
            return BK_ERR_NO_MEM;
        }
        offset += (uint32_t)n;
        has_options = true;
    }

    if (has_options) {
        n = os_snprintf(s_cap_fragment + offset, sizeof(s_cap_fragment) - offset, "]");
        if (n < 0 || (size_t)n >= sizeof(s_cap_fragment) - offset) {
            LOGE("build options tail failed\r\n");
            return BK_ERR_NO_MEM;
        }
        offset += (uint32_t)n;
    }

    s_cap_ready = true;

    LOGI("capabilities registered count=%u words=%u bitmap=0x%08X options=%s len=%u\r\n",
         count, word_count, (unsigned int)bitmap[0],
         has_options ? "yes" : "none", offset);
    return BK_OK;
}

const char *doorbell_capabilities_fragment(void)
{
    return s_cap_ready ? s_cap_fragment : NULL;
}
