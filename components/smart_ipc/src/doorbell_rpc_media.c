#include <common/bk_include.h>
#include <os/str.h>
#include <os/os.h>

#include "cJSON.h"

#include "doorbell_comm.h"
#include "doorbell_devices.h"
#include "doorbell_audio_device.h"
#include "app_display.h"
#include "doorbell_rpc_internal.h"

#define TAG "db-rpc-media"
#define LOGD(...) BK_LOGD(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

static cJSON *db_json_int(cJSON *obj, const char *key)
{
    cJSON *it = obj ? cJSON_GetObjectItem(obj, key) : NULL;
    return (it != NULL && cJSON_IsNumber(it)) ? it : NULL;
}

static cJSON *db_json_str(cJSON *obj, const char *key)
{
    cJSON *it = obj ? cJSON_GetObjectItem(obj, key) : NULL;
    return (it != NULL && cJSON_IsString(it)) ? it : NULL;
}

static int db_parse_codec_fmt(const char *s, uint8_t *out)
{
    if (os_strcmp(s, "pcm") == 0)   { *out = CODEC_FORMAT_PCM;   return BK_OK; }
    if (os_strcmp(s, "g711a") == 0) { *out = CODEC_FORMAT_G711A; return BK_OK; }
    if (os_strcmp(s, "g711u") == 0) { *out = CODEC_FORMAT_G711U; return BK_OK; }
    return BK_FAIL;
}

static int db_parse_acoustics_name(const char *s, uint32_t *out)
{
    if (os_strcmp(s, "echoDepth") == 0)    { *out = AA_ECHO_DEPTH;    return BK_OK; }
    if (os_strcmp(s, "maxAmplitude") == 0) { *out = AA_MAX_AMPLITUDE; return BK_OK; }
    if (os_strcmp(s, "minAmplitude") == 0) { *out = AA_MIN_AMPLITUDE; return BK_OK; }
    if (os_strcmp(s, "noiseLevel") == 0)   { *out = AA_NOISE_LEVEL;   return BK_OK; }
    if (os_strcmp(s, "noiseParam") == 0)   { *out = AA_NOISE_PARAM;   return BK_OK; }
    return BK_FAIL;
}

/* ---------------- device list ---------------- */

/* doorbell.device.getSupportedCameras : result = { "devices": [ ... ] }. */
bk_err_t doorbell_rpc_device_get_supported_cameras(cJSON *params, cJSON *id)
{
    cJSON *result = cJSON_CreateObject();
    cJSON *devices;
    cJSON *dev;
    cJSON *ppi;

    (void)params;

    if (result == NULL)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_INTERNAL, "no mem", NULL);
    }
    devices = cJSON_AddArrayToObject(result, "devices");
    dev = cJSON_CreateObject();
    if (devices == NULL || dev == NULL)
    {
        cJSON_Delete(result);
        return doorbell_rpc_send_error(id, DB_RPC_ERR_INTERNAL, "no mem", NULL);
    }
    cJSON_AddStringToObject(dev, "name", "UVC");
    cJSON_AddNumberToObject(dev, "id", UVC_DEVICE_ID);
    cJSON_AddStringToObject(dev, "type", "UVC");
    ppi = cJSON_AddArrayToObject(dev, "ppi");
    if (ppi != NULL)
    {
        cJSON_AddItemToArray(ppi, cJSON_CreateString("1920X1080"));
    }
    cJSON_AddItemToArray(devices, dev);
    return doorbell_rpc_send_result(id, result);
}

/* doorbell.device.getSupportedLcds : this product has no enumerable panel. */
bk_err_t doorbell_rpc_device_get_supported_lcds(cJSON *params, cJSON *id)
{
    cJSON *result = cJSON_CreateObject();

    (void)params;

    if (result == NULL)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_INTERNAL, "no mem", NULL);
    }
    cJSON_AddArrayToObject(result, "devices");
    return doorbell_rpc_send_result(id, result);
}

/* doorbell.device.getSupportedMics : not enumerated on this product. */
bk_err_t doorbell_rpc_device_get_supported_mics(cJSON *params, cJSON *id)
{
    (void)params;
    return doorbell_rpc_send_error(id, DB_RPC_ERR_NOT_SUPPORT, "not supported", NULL);
}

/* doorbell.device.getSupportedSpeakers : not enumerated on this product. */
bk_err_t doorbell_rpc_device_get_supported_speakers(cJSON *params, cJSON *id)
{
    (void)params;
    return doorbell_rpc_send_error(id, DB_RPC_ERR_NOT_SUPPORT, "not supported", NULL);
}

/* ---------------- camera ---------------- */

/* doorbell.camera.turnOn : legacy alias of doorbell.preview.start. */
bk_err_t doorbell_rpc_camera_turn_on(cJSON *params, cJSON *id)
{
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_OK;

    (void)params;

    if (doorbell_preview_is_on())
    {
        status = IPC_DEVICE_CTRL_ALREADY;
    }
    else if (doorbell_rpc_playback_active())
    {
        status = IPC_DEVICE_CTRL_BUSY;
    }
    else if (!smart_ipc_h264_is_ready())
    {
        status = IPC_DEVICE_CTRL_NOT_READY;
    }
    else if (doorbell_video_transfer_turn_on() != BK_OK)
    {
        status = IPC_DEVICE_CTRL_ERROR;
    }
    return doorbell_rpc_send_ctrl_status(id, status, NULL);
}

/* doorbell.camera.turnOff : legacy alias of doorbell.preview.stop. */
bk_err_t doorbell_rpc_camera_turn_off(cJSON *params, cJSON *id)
{
    ipc_device_ctrl_status_t status = IPC_DEVICE_CTRL_OK;

    (void)params;

    if (!doorbell_preview_is_on())
    {
        status = IPC_DEVICE_CTRL_ALREADY;
    }
    else if (doorbell_video_transfer_turn_off() != BK_OK)
    {
        status = IPC_DEVICE_CTRL_ERROR;
    }
    return doorbell_rpc_send_ctrl_status(id, status, NULL);
}

/* doorbell.camera.getStatus : result = { "status": "on" | "off" }. */
bk_err_t doorbell_rpc_camera_get_status(cJSON *params, cJSON *id)
{
    (void)params;
    return doorbell_rpc_send_status(id, doorbell_preview_is_on() ? "on" : "off");
}

/* ---------------- audio ---------------- */

/* doorbell.audio.turnOn : open two-way voice. All params optional. */
bk_err_t doorbell_rpc_audio_turn_on(cJSON *params, cJSON *id)
{
#ifdef CONFIG_VOICE_SERVICE
    audio_parameters_t parameters = {0};
    cJSON *aec = db_json_int(params, "aec");
    cJSON *rec_sr = db_json_int(params, "recordSampleRate");
    cJSON *play_sr = db_json_int(params, "playSampleRate");
    cJSON *rec_fmt = db_json_str(params, "recordFmt");
    cJSON *play_fmt = db_json_str(params, "playFmt");
    cJSON *asr = db_json_int(params, "asr");
    cJSON *uac = db_json_int(params, "uac");
    int ret;

    parameters.aec = (aec != NULL) ? (uint8_t)aec->valueint : 1;
    parameters.uac = (uac != NULL) ? (uint8_t)uac->valueint : 0;
    parameters.rmt_recorder_sample_rate = (rec_sr != NULL) ?
        (uint32_t)rec_sr->valueint : DB_SAMPLE_RARE_16K;
    parameters.rmt_player_sample_rate = (play_sr != NULL) ?
        (uint32_t)play_sr->valueint : DB_SAMPLE_RARE_16K;
    parameters.rmt_recorder_fmt = CODEC_FORMAT_PCM;
    parameters.rmt_player_fmt = CODEC_FORMAT_PCM;
    parameters.asr = (asr != NULL) ? (uint8_t)asr->valueint : 0;

    if (rec_fmt != NULL &&
        db_parse_codec_fmt(rec_fmt->valuestring, &parameters.rmt_recorder_fmt) != BK_OK)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Unsupported recordFmt", NULL);
    }
    if (play_fmt != NULL &&
        db_parse_codec_fmt(play_fmt->valuestring, &parameters.rmt_player_fmt) != BK_OK)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Unsupported playFmt", NULL);
    }

#if (CONFIG_ASR_SERVICE_WITH_MIC)
    doorbell_asr_turn_off();
#endif

    ret = doorbell_audio_turn_on(&parameters);
    if (ret != BK_OK)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_INTERNAL, "audio turn on failed", NULL);
    }
    return doorbell_rpc_send_result_null(id);
#else
    (void)params;
    return doorbell_rpc_send_error(id, DB_RPC_ERR_NOT_SUPPORT, "voice service disabled", NULL);
#endif
}

/* doorbell.audio.turnOff */
bk_err_t doorbell_rpc_audio_turn_off(cJSON *params, cJSON *id)
{
    (void)params;
#ifdef CONFIG_VOICE_SERVICE
    if (doorbell_audio_turn_off() != BK_OK)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_INTERNAL, "audio turn off failed", NULL);
    }
    return doorbell_rpc_send_result_null(id);
#else
    return doorbell_rpc_send_error(id, DB_RPC_ERR_NOT_SUPPORT, "voice service disabled", NULL);
#endif
}

/* doorbell.audio.getStatus : audio session state is not tracked here. */
bk_err_t doorbell_rpc_audio_get_status(cJSON *params, cJSON *id)
{
    (void)params;
    return doorbell_rpc_send_error(id, DB_RPC_ERR_NOT_SUPPORT, "not supported", NULL);
}

/* doorbell.audio.setAcoustics : params = { "name": <str>, "value": <int> }. */
bk_err_t doorbell_rpc_audio_set_acoustics(cJSON *params, cJSON *id)
{
#ifdef CONFIG_VOICE_SERVICE
    cJSON *name = db_json_str(params, "name");
    cJSON *value = db_json_int(params, "value");
    uint32_t index;

    if (name == NULL || value == NULL)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Invalid acoustics params", NULL);
    }
    if (db_parse_acoustics_name(name->valuestring, &index) != BK_OK)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Unknown acoustics name", NULL);
    }
    if (doorbell_audio_acoustics(index, (uint32_t)value->valueint) != BK_OK)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_INTERNAL, "setAcoustics failed", NULL);
    }
    return doorbell_rpc_send_result_null(id);
#else
    (void)params;
    return doorbell_rpc_send_error(id, DB_RPC_ERR_NOT_SUPPORT, "voice service disabled", NULL);
#endif
}

/* ---------------- lcd ---------------- */

/* doorbell.lcd.turnOn : light the on-board panel (panel fixed by board cfg). */
bk_err_t doorbell_rpc_lcd_turn_on(cJSON *params, cJSON *id)
{
    (void)params;
#if CONFIG_BK_DISPLAY
    if (doorbell_display_turn_on(app_display_board_config_get()) != BK_OK)
    {
        LOGE("doorbell_display_turn_on failed\n");
        return doorbell_rpc_send_error(id, DB_RPC_ERR_INTERNAL, "lcd turn on failed", NULL);
    }
    return doorbell_rpc_send_result_null(id);
#else
    return doorbell_rpc_send_error(id, DB_RPC_ERR_NOT_SUPPORT, "display disabled", NULL);
#endif
}

/* doorbell.lcd.turnOff */
bk_err_t doorbell_rpc_lcd_turn_off(cJSON *params, cJSON *id)
{
    (void)params;
    if (doorbell_display_turn_off() != BK_OK)
    {
        LOGE("doorbell_display_turn_off failed\n");
        return doorbell_rpc_send_error(id, DB_RPC_ERR_INTERNAL, "lcd turn off failed", NULL);
    }
    return doorbell_rpc_send_result_null(id);
}

/* doorbell.lcd.getStatus : lcd state is not tracked here. */
bk_err_t doorbell_rpc_lcd_get_status(cJSON *params, cJSON *id)
{
    (void)params;
    return doorbell_rpc_send_error(id, DB_RPC_ERR_NOT_SUPPORT, "not supported", NULL);
}

/* ---------------- image ---------------- */

/* doorbell.image.capture : snapshot request placeholder (no-op, as before). */
bk_err_t doorbell_rpc_image_capture(cJSON *params, cJSON *id)
{
    (void)params;
    return doorbell_rpc_send_result_null(id);
}
