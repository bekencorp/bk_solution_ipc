#include "pt_state_store.h"

#include <stdio.h>
#include <string.h>

#include <os/mem.h>
#include <os/os.h>

#include "components/log.h"
#include "audio_output.h"
#include "ipc_device_control.h"
#include "pt_motor.h"
#include "pt_privacy_service.h"
#include "pt_ptz_session.h"
#include "pt_record_service.h"
#include "pt_sd_storage_service.h"
#include "pt_settings.h"
#include "pt_siren.h"

#define TAG "pt_state"
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)

#define PT_STATE_PUSH_DELAY_MS   100u
#define PT_STATE_PUSH_MAX        8u

typedef struct {
    bool initialized;
    uint32_t revision;
    beken_mutex_t lock;
    beken_mutex_t publish_lock;
    bool timer_initialized;
    beken2_timer_t timer;
    const char *pending[PT_STATE_PUSH_MAX];
    uint8_t pending_count;
    bool command_pending;
    pt_state_store_publish_cb_t publish_cb;
} pt_state_store_ctx_t;

static pt_state_store_ctx_t s_state;

static const char *const s_all_fields[] = {
    "record.enable",  "record.mode",
    "image.osd",      "image.nightVision", "image.flip",
    "image.antiFlicker", "image.privacy",  "image.privacyState",
    "motion.enable",  "motion.sensitivity",
    "alarm.sound",    "ptz.follow",
    "sound.detection", "sound.sensitivity", "speaker.volume",
    "siren.state",
    "siren.duration",
    "ptz.cruise.mode", "ptz.cruise.windows", "ptz.cruise.enabled",
    "ptz.presets",    "ptz.state", "ptz.position", "ptz.lastError",
    "storage.status", "storage.totalKB", "storage.usedKB",
    "storage.freeKB", "storage.formatting", "storage.progress",
};

static const char *const s_push_fields[] = {
    "image.privacyState",
    "storage.formatting", "storage.progress", "storage.status",
    "ptz.cruise.enabled", "ptz.presets",
};

static const char *pt_state_night_vision_name(uint8_t v)
{
    static const char *const names[] = { "auto", "on", "off" };
    return v < 3u ? names[v] : "auto";
}

static const char *pt_state_flip_name(uint8_t v)
{
    static const char *const names[] = { "off", "flip180", "mirror" };
    return v < 3u ? names[v] : "off";
}

static const char *pt_state_anti_flicker_name(uint8_t v)
{
    static const char *const names[] = { "off", "50hz", "60hz" };
    return v < 3u ? names[v] : "off";
}

static const char *pt_state_sensitivity_name(uint8_t v)
{
    static const char *const names[] = { "low", "medium", "high" };
    return v < 3u ? names[v] : "medium";
}

static const char *pt_state_record_mode_name(uint8_t v)
{
    return v == (uint8_t)IPC_RECORD_MODE_CONTINUOUS ? "continuous" : "event";
}

static const char *pt_state_cruise_mode_name(uint8_t v)
{
    return v == 1u ? "preset" : "panorama";
}

static const char *pt_state_sd_status_name(pt_sd_status_t status)
{
    switch (status) {
    case PT_SD_STATUS_READY:
        return "ready";
    case PT_SD_STATUS_MOUNTING:
    case PT_SD_STATUS_FORMATTING:
        return "mounting";
    case PT_SD_STATUS_ERROR:
        return "error";
    default:
        return "absent";
    }
}

static const char *pt_state_ptz_name(pt_ptz_state_t state)
{
    switch (state) {
    case PT_PTZ_STATE_MANUAL:
    case PT_PTZ_STATE_PRESET:
        return "moving";
    case PT_PTZ_STATE_CALIB:
        return "calibrating";
    case PT_PTZ_STATE_CRUISE:
        return "cruising";
    default:
        return "idle";
    }
}

static const char *pt_state_ptz_error(const char *error)
{
    if (error == NULL) {
        return "none";
    }
    if (!strcmp(error, "calibration_timeout") ||
        !strcmp(error, "preset_timeout")) {
        return "ptz_timeout";
    }
    return error;
}

static cJSON *pt_state_windows_json(void)
{
    pt_cruise_t cruise;
    cJSON *array = cJSON_CreateArray();
    uint8_t i;

    if (array == NULL || pt_settings_get_cruise(&cruise) != BK_OK) {
        return array;
    }
    for (i = 0u; i < PT_CRUISE_WIN_NUM; i++) {
        uint16_t start = cruise.win[i][0];
        uint16_t end = cruise.win[i][1];
        char buf[8];
        cJSON *item;

        if (start == end) {
            continue;
        }
        item = cJSON_CreateObject();
        snprintf(buf, sizeof(buf), "%02u:%02u", start / 60u, start % 60u);
        cJSON_AddStringToObject(item, "start", buf);
        snprintf(buf, sizeof(buf), "%02u:%02u", end / 60u, end % 60u);
        cJSON_AddStringToObject(item, "end", buf);
        cJSON_AddItemToArray(array, item);
    }
    return array;
}

static cJSON *pt_state_presets_json(void)
{
    cJSON *array = cJSON_CreateArray();
    uint8_t i;

    if (array == NULL) {
        return NULL;
    }
    for (i = 0u; i < PT_PRESET_NUM; i++) {
        pt_preset_t preset = { 0 };
        cJSON *item = cJSON_CreateObject();

        (void)pt_settings_get_preset(i, &preset);
        cJSON_AddNumberToObject(item, "index", i);
        cJSON_AddBoolToObject(item, "used", preset.used != 0u);
        cJSON_AddNumberToObject(item, "pan", preset.pan);
        cJSON_AddNumberToObject(item, "tilt", preset.tilt);
        cJSON_AddItemToArray(array, item);
    }
    return array;
}

cJSON *pt_state_store_field_json(const char *name)
{
    if (!strcmp(name, "record.enable")) {
        return cJSON_CreateBool(pt_settings_get_u8(PT_SLOT_RECORD_ENABLE) != 0u);
    }
    if (!strcmp(name, "record.mode")) {
        return cJSON_CreateString(
            pt_state_record_mode_name(pt_settings_get_u8(PT_SLOT_RECORD_MODE)));
    }
    if (!strcmp(name, "image.osd")) {
        return cJSON_CreateBool(pt_settings_get_u8(PT_SLOT_OSD_ENABLE) != 0u);
    }
    if (!strcmp(name, "image.nightVision")) {
        return cJSON_CreateString(
            pt_state_night_vision_name(pt_settings_get_u8(PT_SLOT_NIGHT_VISION)));
    }
    if (!strcmp(name, "image.flip")) {
        return cJSON_CreateString(
            pt_state_flip_name(pt_settings_get_u8(PT_SLOT_FLIP_ENABLE)));
    }
    if (!strcmp(name, "image.antiFlicker")) {
        return cJSON_CreateString(
            pt_state_anti_flicker_name(pt_settings_get_u8(PT_SLOT_ANTI_FLICKER)));
    }
    if (!strcmp(name, "image.privacy")) {
        return cJSON_CreateBool(pt_privacy_service_is_enabled());
    }
    if (!strcmp(name, "image.privacyState")) {
        return cJSON_CreateString(pt_privacy_service_state_name(
            pt_privacy_service_get_state()));
    }
    if (!strcmp(name, "motion.enable")) {
        return cJSON_CreateBool(pt_settings_get_u8(PT_SLOT_MOTION_ENABLE) != 0u);
    }
    if (!strcmp(name, "motion.sensitivity")) {
        return cJSON_CreateString(
            pt_state_sensitivity_name(pt_settings_get_u8(PT_SLOT_MOTION_SENS)));
    }
    if (!strcmp(name, "alarm.sound")) {
        return cJSON_CreateBool(pt_settings_get_u8(PT_SLOT_ALARM_SOUND) != 0u);
    }
    if (!strcmp(name, "ptz.follow")) {
        return cJSON_CreateBool(pt_settings_get_u8(PT_SLOT_FOLLOW_ENABLE) != 0u);
    }
    if (!strcmp(name, "sound.detection")) {
        return cJSON_CreateBool(pt_settings_get_u8(PT_SLOT_SOUND_ENABLE) != 0u);
    }
    if (!strcmp(name, "sound.sensitivity")) {
        return cJSON_CreateNumber(
            pt_settings_get_u8(PT_SLOT_SOUND_SENS));
    }
    if (!strcmp(name, "speaker.volume")) {
        return cJSON_CreateNumber(audio_output_get_volume());
    }
    if (!strcmp(name, "siren.state")) {
        bool on = false;

        (void)pt_siren_get(&on);
        return cJSON_CreateBool(on);
    }
    if (!strcmp(name, "siren.duration")) {
        uint16_t sec = 0u;

        (void)pt_siren_get_duration(&sec);
        return cJSON_CreateNumber(sec);
    }
    if (!strcmp(name, "ptz.cruise.mode")) {
        return cJSON_CreateString(
            pt_state_cruise_mode_name(pt_settings_get_u8(PT_SLOT_CRUISE_MODE)));
    }
    if (!strcmp(name, "ptz.cruise.windows")) {
        return pt_state_windows_json();
    }
    if (!strcmp(name, "ptz.cruise.enabled")) {
        return cJSON_CreateBool(pt_settings_get_u8(PT_SLOT_CRUISE_ENABLE) != 0u);
    }
    if (!strcmp(name, "ptz.presets")) {
        return pt_state_presets_json();
    }
    if (!strcmp(name, "ptz.state")) {
        return cJSON_CreateString(pt_state_ptz_name(pt_ptz_session_get_state()));
    }
    if (!strcmp(name, "ptz.position")) {
        pt_motor_pos_t pos = { 0 };
        cJSON *obj = cJSON_CreateObject();

        (void)pt_motor_get_pos(&pos);
        cJSON_AddNumberToObject(obj, "pan", pos.pan);
        cJSON_AddNumberToObject(obj, "tilt", pos.tilt);
        return obj;
    }
    if (!strcmp(name, "ptz.lastError")) {
        return cJSON_CreateString(
            pt_state_ptz_error(pt_ptz_session_last_error()));
    }
    if (!strcmp(name, "storage.status")) {
        pt_sd_storage_info_t info;

        (void)pt_sd_storage_get_info_cached(&info);
        return cJSON_CreateString(pt_state_sd_status_name(info.status));
    }
    if (!strcmp(name, "storage.totalKB") ||
        !strcmp(name, "storage.usedKB") ||
        !strcmp(name, "storage.freeKB") ||
        !strcmp(name, "storage.formatting") ||
        !strcmp(name, "storage.progress")) {
        pt_sd_storage_info_t info;

        (void)pt_sd_storage_get_info_cached(&info);
        if (!strcmp(name, "storage.totalKB")) {
            return cJSON_CreateNumber((double)info.total_kb);
        }
        if (!strcmp(name, "storage.usedKB")) {
            return cJSON_CreateNumber((double)info.used_kb);
        }
        if (!strcmp(name, "storage.freeKB")) {
            return cJSON_CreateNumber((double)info.free_kb);
        }
        if (!strcmp(name, "storage.formatting")) {
            return cJSON_CreateBool(info.formatting);
        }
        return cJSON_CreateNumber(info.progress);
    }
    return NULL;
}

static bool pt_state_pushable(const char *name)
{
    uint8_t i;

    for (i = 0u; i < sizeof(s_push_fields) / sizeof(s_push_fields[0]); i++) {
        if (!strcmp(name, s_push_fields[i])) {
            return true;
        }
    }
    return false;
}

static void pt_state_publish_timer(void *larg, void *rarg)
{
    const char *fields[PT_STATE_PUSH_MAX];
    uint8_t count;
    uint32_t revision;
    bool command;
    cJSON *obj;
    uint8_t i;

    (void)larg;
    (void)rarg;
    /* Serialize capture + revision bump + publish so a concurrent flush/timer
     * cannot enqueue an old batch after a newer one. */
    if (s_state.publish_lock != NULL &&
        rtos_lock_mutex(&s_state.publish_lock) != BK_OK) {
        return;
    }
    if (rtos_lock_mutex(&s_state.lock) != BK_OK) {
        goto out_unlock;
    }
    count = s_state.pending_count;
    command = s_state.command_pending;
    for (i = 0u; i < count; i++) {
        fields[i] = s_state.pending[i];
    }
    s_state.pending_count = 0u;
    s_state.command_pending = false;
    if (count > 0u) {
        /* Each state gets its own revision, always greater than the previous
         * result revision. */
        s_state.revision++;
    }
    revision = s_state.revision;
    (void)rtos_unlock_mutex(&s_state.lock);

    if (count == 0u || s_state.publish_cb == NULL) {
        goto out_unlock;
    }

    obj = cJSON_CreateObject();
    if (obj == NULL) {
        goto out_unlock;
    }
    for (i = 0u; i < count; i++) {
        cJSON *value = pt_state_store_field_json(fields[i]);

        if (value != NULL) {
            cJSON_AddItemToObject(obj, fields[i], value);
        }
    }
    s_state.publish_cb(obj, revision, command ? "command" : "device");

out_unlock:
    if (s_state.publish_lock != NULL) {
        (void)rtos_unlock_mutex(&s_state.publish_lock);
    }
}

void pt_state_store_init(void)
{
    if (s_state.initialized) {
        return;
    }
    memset(&s_state, 0, sizeof(s_state));
    if (rtos_init_mutex(&s_state.lock) != BK_OK) {
        return;
    }
    if (rtos_init_mutex(&s_state.publish_lock) != BK_OK) {
        LOGW("state publish lock init failed\r\n");
        s_state.publish_lock = NULL;
    }
    if (rtos_init_oneshot_timer(&s_state.timer, PT_STATE_PUSH_DELAY_MS,
                                pt_state_publish_timer, NULL, NULL) != BK_OK) {
        LOGW("state publish timer init failed\r\n");
        return;
    }
    s_state.timer_initialized = true;
    s_state.initialized = true;
}

uint32_t pt_state_store_revision(void)
{
    uint32_t revision;

    if (!s_state.initialized ||
        rtos_lock_mutex(&s_state.lock) != BK_OK) {
        return s_state.revision;
    }
    revision = s_state.revision;
    (void)rtos_unlock_mutex(&s_state.lock);
    return revision;
}

void pt_state_store_commit(void)
{
    if (!s_state.initialized ||
        rtos_lock_mutex(&s_state.lock) != BK_OK) {
        return;
    }
    s_state.revision++;
    (void)rtos_unlock_mutex(&s_state.lock);
}

bool pt_state_store_is_config(const char *name)
{
    static const char *const configs[] = {
        "record.enable", "record.mode",
        "image.osd", "image.nightVision", "image.flip", "image.antiFlicker",
        "image.privacy",
        "motion.enable", "motion.sensitivity",
        "alarm.sound", "ptz.follow",
        "sound.detection", "sound.sensitivity", "speaker.volume",
        "siren.duration",
        "ptz.cruise.mode", "ptz.cruise.windows",
    };
    uint8_t i;

    if (name == NULL) {
        return false;
    }
    for (i = 0u; i < sizeof(configs) / sizeof(configs[0]); i++) {
        if (!strcmp(name, configs[i])) {
            return true;
        }
    }
    return false;
}

static bk_err_t pt_state_status_err(ipc_device_ctrl_status_t status)
{
    switch (status) {
    case IPC_DEVICE_CTRL_OK:
    case IPC_DEVICE_CTRL_ALREADY:
        return BK_OK;
    case IPC_DEVICE_CTRL_INVALID_PARAM:
        return BK_ERR_PARAM;
    case IPC_DEVICE_CTRL_BUSY:
        return BK_ERR_BUSY;
    case IPC_DEVICE_CTRL_UNSUPPORTED:
        return BK_ERR_NOT_SUPPORT;
    case IPC_DEVICE_CTRL_NOT_READY:
    case IPC_DEVICE_CTRL_PRIVACY:
        return BK_ERR_STATE;
    default:
        return BK_FAIL;
    }
}

static int pt_state_enum_from_string(const char *value, const char *const *names,
                                     uint8_t count)
{
    uint8_t i;

    for (i = 0u; i < count; i++) {
        if (!strcmp(value, names[i])) {
            return i;
        }
    }
    return -1;
}

static bk_err_t pt_state_apply_bool(const char *name, const cJSON *value,
                                    const ipc_device_control_ops_t *ops)
{
    bool enabled;
    bool final = false;

    if (!cJSON_IsBool(value)) {
        return BK_ERR_PARAM;
    }
    enabled = cJSON_IsTrue(value);
    if (!strcmp(name, "record.enable")) {
        return pt_state_status_err(
            pt_record_service_set_enable_sync(enabled, &final));
    }
    if (!strcmp(name, "image.osd")) {
        return pt_state_status_err(ops->set_osd(enabled, &final));
    }
    if (!strcmp(name, "motion.enable")) {
        return pt_state_status_err(ops->set_motion_detection(enabled, &final));
    }
    if (!strcmp(name, "alarm.sound")) {
        return pt_state_status_err(ops->set_alarm_sound(enabled, &final));
    }
    if (!strcmp(name, "sound.detection")) {
        return pt_state_status_err(ops->set_sound_detection(enabled, &final));
    }
    if (!strcmp(name, "ptz.follow")) {
        return pt_state_status_err(ops->set_follow(enabled, &final));
    }
    return BK_ERR_NOT_SUPPORT;
}

static bk_err_t pt_state_apply_enum(const char *name, const cJSON *value,
                                    const ipc_device_control_ops_t *ops)
{
    static const char *const record_modes[] = { "event", "continuous" };
    static const char *const sensitivity[] = { "low", "medium", "high" };
    static const char *const night_vision[] = { "auto", "on", "off" };
    static const char *const flip[] = { "off", "flip180", "mirror" };
    static const char *const anti_flicker[] = { "off", "50hz", "60hz" };
    static const char *const cruise_modes[] = { "panorama", "preset" };
    int v;

    if (!cJSON_IsString(value) || value->valuestring == NULL) {
        return BK_ERR_PARAM;
    }
    if (!strcmp(name, "record.mode")) {
        ipc_record_mode_t final = IPC_RECORD_MODE_EVENT;

        v = pt_state_enum_from_string(value->valuestring, record_modes, 2u);
        return v < 0 ? BK_ERR_PARAM :
            pt_state_status_err(ops->set_record_mode((ipc_record_mode_t)v, &final));
    }
    if (!strcmp(name, "image.nightVision")) {
        ipc_night_vision_t final = IPC_NIGHT_VISION_AUTO;

        v = pt_state_enum_from_string(value->valuestring, night_vision, 3u);
        return v < 0 ? BK_ERR_PARAM :
            pt_state_status_err(ops->set_night_vision((ipc_night_vision_t)v, &final));
    }
    if (!strcmp(name, "image.flip")) {
        ipc_image_flip_t final = IPC_IMAGE_FLIP_OFF;

        v = pt_state_enum_from_string(value->valuestring, flip, 3u);
        return v < 0 ? BK_ERR_PARAM :
            pt_state_status_err(ops->set_flip((ipc_image_flip_t)v, &final));
    }
    if (!strcmp(name, "image.antiFlicker")) {
        ipc_anti_flicker_t final = IPC_ANTI_FLICKER_OFF;

        v = pt_state_enum_from_string(value->valuestring, anti_flicker, 3u);
        return v < 0 ? BK_ERR_PARAM :
            pt_state_status_err(ops->set_anti_flicker((ipc_anti_flicker_t)v, &final));
    }
    if (!strcmp(name, "motion.sensitivity")) {
        v = pt_state_enum_from_string(value->valuestring, sensitivity, 3u);
        return v < 0 ? BK_ERR_PARAM :
            pt_settings_set_u8(PT_SLOT_MOTION_SENS, (uint8_t)v);
    }
    if (!strcmp(name, "ptz.cruise.mode")) {
        v = pt_state_enum_from_string(value->valuestring, cruise_modes, 2u);
        return v < 0 ? BK_ERR_PARAM :
            pt_settings_set_u8(PT_SLOT_CRUISE_MODE, (uint8_t)v);
    }
    return BK_ERR_NOT_SUPPORT;
}

static bk_err_t pt_state_apply_number(const char *name, const cJSON *value,
                                      const ipc_device_control_ops_t *ops)
{
    double number;

    if (!cJSON_IsNumber(value)) {
        return BK_ERR_PARAM;
    }
    number = value->valuedouble;
    if (!strcmp(name, "speaker.volume")) {
        uint8_t final = 0u;

        if (number < 0.0 || number > 100.0 || number != (double)(int)number) {
            return BK_ERR_PARAM;
        }
        return pt_state_status_err(
            ops->set_speaker_volume((uint8_t)number, &final));
    }
    if (!strcmp(name, "sound.sensitivity")) {
        uint8_t final = 0u;

        if (number < 0.0 || number > 1.0 || number != (double)(int)number) {
            return BK_ERR_PARAM;
        }
        return pt_state_status_err(
            ops->set_sound_sensitivity((uint8_t)number, &final));
    }
    if (!strcmp(name, "siren.duration")) {
        if (number < (double)PT_SIREN_MIN_SEC ||
            number > (double)PT_SIREN_MAX_SEC ||
            number != (double)(int)number) {
            return BK_ERR_PARAM;
        }
        return pt_siren_set_duration((uint16_t)number);
    }
    return BK_ERR_NOT_SUPPORT;
}

static bool pt_state_parse_clock(const char *text, uint16_t *minute)
{
    int hour;
    int min;

    if (text == NULL || strlen(text) != 5u || text[2] != ':') {
        return false;
    }
    hour = (text[0] - '0') * 10 + (text[1] - '0');
    min = (text[3] - '0') * 10 + (text[4] - '0');
    if (text[0] < '0' || text[0] > '9' || text[1] < '0' || text[1] > '9' ||
        text[3] < '0' || text[3] > '9' || text[4] < '0' || text[4] > '9' ||
        hour > 23 || min > 59) {
        return false;
    }
    *minute = (uint16_t)(hour * 60 + min);
    return true;
}

static bk_err_t pt_state_apply_windows(const cJSON *value)
{
    pt_cruise_t cruise;
    uint32_t count;
    uint32_t i;
    uint8_t out = 0u;

    if (!cJSON_IsArray(value)) {
        return BK_ERR_PARAM;
    }
    count = (uint32_t)cJSON_GetArraySize(value);
    if (count > PT_CRUISE_WIN_NUM) {
        return BK_ERR_PARAM;
    }
    memset(&cruise, 0, sizeof(cruise));
    for (i = 0u; i < count; i++) {
        cJSON *item = cJSON_GetArrayItem(value, (int)i);
        cJSON *start = cJSON_GetObjectItem(item, "start");
        cJSON *end = cJSON_GetObjectItem(item, "end");
        uint16_t start_min;
        uint16_t end_min;

        if (!cJSON_IsString(start) || !cJSON_IsString(end) ||
            !pt_state_parse_clock(start->valuestring, &start_min) ||
            !pt_state_parse_clock(end->valuestring, &end_min)) {
            return BK_ERR_PARAM;
        }
        if (start_min == end_min) {
            continue;
        }
        cruise.win[out][0] = start_min;
        cruise.win[out][1] = end_min;
        out++;
    }
    return pt_settings_set_cruise(&cruise);
}

bk_err_t pt_state_store_apply_config(const char *name, const cJSON *value)
{
    const ipc_device_control_ops_t *ops = ipc_device_control_get_ops();
    bk_err_t ret;

    if (name == NULL || value == NULL) {
        return BK_ERR_PARAM;
    }
    if (!strcmp(name, "ptz.cruise.windows")) {
        ret = pt_state_apply_windows(value);
    } else if (ops == NULL) {
        return BK_ERR_STATE;
    } else if (cJSON_IsBool(value)) {
        ret = pt_state_apply_bool(name, value, ops);
    } else if (cJSON_IsString(value)) {
        ret = pt_state_apply_enum(name, value, ops);
    } else if (cJSON_IsNumber(value)) {
        ret = pt_state_apply_number(name, value, ops);
    } else {
        return BK_ERR_PARAM;
    }
    if (ret == BK_OK) {
        /* Config writes emit no state; revision is bumped separately at commit. */
        pt_state_store_commit();
    }
    return ret;
}

cJSON *pt_state_store_fields_json(const cJSON *names, const char **bad_field)
{
    cJSON *obj;
    uint32_t count;
    uint32_t i;

    if (bad_field != NULL) {
        *bad_field = NULL;
    }
    obj = cJSON_CreateObject();
    if (obj == NULL) {
        return NULL;
    }
    if (names == NULL || !cJSON_IsArray(names) || cJSON_GetArraySize(names) == 0) {
        for (i = 0u; i < sizeof(s_all_fields) / sizeof(s_all_fields[0]); i++) {
            cJSON_AddItemToObject(obj, s_all_fields[i],
                              pt_state_store_field_json(s_all_fields[i]));
        }
        return obj;
    }

    count = (uint32_t)cJSON_GetArraySize(names);
    for (i = 0u; i < count; i++) {
        cJSON *item = cJSON_GetArrayItem(names, (int)i);
        cJSON *value;

        if (!cJSON_IsString(item)) {
            cJSON_Delete(obj);
            return NULL;
        }
        value = pt_state_store_field_json(item->valuestring);
        if (value == NULL) {
            if (bad_field != NULL) {
                *bad_field = item->valuestring;
            }
            cJSON_Delete(obj);
            return NULL;
        }
        cJSON_AddItemToObject(obj, item->valuestring, value);
    }
    return obj;
}

static void pt_state_notify(const char *name, bool command)
{
    uint8_t i;

    if (!s_state.initialized || name == NULL || !pt_state_pushable(name)) {
        return;
    }
    if (rtos_lock_mutex(&s_state.lock) != BK_OK) {
        return;
    }
    if (command) {
        s_state.command_pending = true;
    }
    for (i = 0u; i < s_state.pending_count; i++) {
        if (!strcmp(s_state.pending[i], name)) {
            (void)rtos_unlock_mutex(&s_state.lock);
            return;
        }
    }
    if (s_state.pending_count < PT_STATE_PUSH_MAX) {
        s_state.pending[s_state.pending_count++] = name;
    }
    (void)rtos_unlock_mutex(&s_state.lock);

    if (s_state.timer_initialized) {
        (void)rtos_oneshot_reload_timer_ex(&s_state.timer,
                                           PT_STATE_PUSH_DELAY_MS,
                                           pt_state_publish_timer, NULL, NULL);
    }
}

void pt_state_store_notify_field(const char *name)
{
    pt_state_notify(name, false);
}

void pt_state_store_notify_command_field(const char *name)
{
    pt_state_notify(name, true);
}

void pt_state_store_lock_publish(void)
{
    if (s_state.initialized && s_state.publish_lock != NULL) {
        (void)rtos_lock_mutex(&s_state.publish_lock);
    }
}

void pt_state_store_unlock_publish(void)
{
    if (s_state.initialized && s_state.publish_lock != NULL) {
        (void)rtos_unlock_mutex(&s_state.publish_lock);
    }
}

void pt_state_store_flush(void)
{
    if (!s_state.initialized) {
        return;
    }
    if (s_state.timer_initialized) {
        (void)rtos_stop_oneshot_timer(&s_state.timer);
    }
    pt_state_publish_timer(NULL, NULL);
}

void pt_state_store_set_publish_cb(pt_state_store_publish_cb_t cb)
{
    s_state.publish_cb = cb;
}
