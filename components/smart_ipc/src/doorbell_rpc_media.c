#include <common/bk_include.h>
#include <os/str.h>
#include <os/os.h>

#include "cJSON.h"

#include "doorbell_comm.h"
#include "doorbell_audio_device.h"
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

/* ---------------- audio ---------------- */

/* doorbell.audio.turnOn : open two-way voice. All params optional. */
bk_err_t doorbell_rpc_audio_turn_on(cJSON *params, cJSON *id)
{
    if (doorbell_rpc_privacy_enabled())
    {
        return doorbell_rpc_send_ctrl_status(id, IPC_DEVICE_CTRL_PRIVACY, NULL);
    }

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

    /* The capture pipeline is shared and fixed to onboard mic + 16 kHz PCM. */
    if (parameters.uac != 0 ||
        parameters.rmt_recorder_sample_rate != DB_SAMPLE_RARE_16K ||
        parameters.rmt_player_sample_rate != DB_SAMPLE_RARE_16K ||
        parameters.rmt_recorder_fmt != CODEC_FORMAT_PCM ||
        parameters.rmt_player_fmt != CODEC_FORMAT_PCM)
    {
        return doorbell_rpc_send_error(id, DB_RPC_ERR_PARAMS, "Unsupported audio params", NULL);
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
