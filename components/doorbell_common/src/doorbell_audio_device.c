#include <common/bk_include.h>
#include <os/mem.h>
#include <os/str.h>
#include <os/os.h>
#include <driver/gpio.h>
#include <driver/gpio_types.h>

#include "doorbell_comm.h"

#include "doorbell_cmd.h"
#include "doorbell_audio_device.h"
#include "audio_output.h"
#include "audio_param_hooks.h"


#include <components/bk_voice_service.h>
#include <components/bk_voice_service_types.h>
#include <components/bk_voice_read_service.h>
#include <components/bk_voice_read_service_types.h>
#include <components/bk_voice_write_service.h>
#include <components/bk_voice_write_service_types.h>

#if (CONFIG_ASR_SERVICE)
#include <components/bk_audio_asr_service.h>
#include <components/bk_audio_asr_service_types.h>
#include <components/bk_asr_service.h>
#include <components/bk_asr_service_types.h>
#endif

#if CONFIG_DOORBELL_AUDIO_SHARED_CAPTURE
#include <components/bk_audio/audio_pipeline/audio_pipeline.h>
#include <components/bk_audio/audio_streams/onboard_speaker_stream_v2.h>
#include <components/bk_audio/audio_streams/raw_stream.h>
#include <modules/aec_v3_1.h>
#endif

#define TAG "db-aud-dev"

#define LOGI(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGW(...) BK_LOGW(TAG, ##__VA_ARGS__)
#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)
#define LOGD(...) BK_LOGD(TAG, ##__VA_ARGS__)
#define LOGV(...) BK_LOGV(TAG, ##__VA_ARGS__)


extern const doorbell_service_interface_t *doorbell_current_service;

db_audio_device_info_t *gl_db_audio_device_info = NULL;

/* Speaker amplifier enable, driven only while a talk session is active. */
#define DB_AUDIO_PA_GPIO            GPIO_55

int doorbell_voice_send_callback(unsigned char *data, unsigned int len, void *args)
{
    audio_enc_type_t enc_type = 0;

    if (args != NULL)
    {
        enc_type = *(audio_enc_type_t *)args;
    }

    return ntwk_trans_audio_send(data, len, enc_type);
}


#if (CONFIG_ASR_SERVICE)
#if CONFIG_BEKEN_KWS
#include "bk_kws_asr.h"
#endif
static float g_audio_engine_asr_score      = 0.0f;
static const char *g_audio_engine_asr_text = NULL;

static uint8_t g_recog_en = 1;

void bk_audio_engine_asr_result_handle(void *p1, void *p2)
{
    if (!g_recog_en)
        return;

    const char *result = NULL;
    uint8_t asr_result = 0;

    /* BK7259 ASR callback passes result and score via p1/p2 pointers. */
    if (p1 != NULL) {
        result = *((char **)p1);
    }
    if (result == NULL) {
        LOGE("ASR result is NULL\n");
        return;
    }
    (void)p2;

#if CONFIG_BEKEN_KWS
    //LOGD("result : %s\n", result);
    if (os_strcmp(result, "nihaobotong") == 0)
    {
        LOGI("nihaobotong\r\n");
        asr_result = 1;
    } else if ((os_strcmp(result, "zaijianbotong") == 0))
    {
        LOGI("%s \n", "zaijianbotong");
        asr_result = 2;
    } else if (os_strcmp(result, "Play Music") == 0)
    {
        LOGI("play music\r\n");
        asr_result = 3;
    } else if (os_strcmp(result, "Stop Play") == 0)
    {
        LOGI("stop play\r\n");
        asr_result = 4;
    }else if (os_strcmp(result, "Next song") == 0)
    {
        LOGI("next song\r\n");
        asr_result = 5;
    } else if (os_strcmp(result, "Volume Up") == 0)
    {
        LOGI("volume up\r\n");
        asr_result = 6;
    } else if (os_strcmp(result, "Volume Down") == 0)
    {
        LOGI("volume down\r\n");
        asr_result = 7;
    }
#endif

#if CONFIG_BEKEN_KWS
    if ((asr_result < 0) || (asr_result > 7)) {
        LOGE("Invalid asr_result: %d, valid range is 0-7\n", asr_result);
        return;
    }
#else
    if ((asr_result == 0) || (asr_result > 2)) {
        LOGE("Invalid asr_result: %d, valid range is 1-2\n", asr_result);
        return;
    }
#endif
}

#if CONFIG_BEKEN_KWS
static int bk_doorbell_asr_recog(void *read_buf, uint32_t read_size, void *p1, void *p2)
{
    int16_t result = 0;

    if (g_recog_en) {
        result = bk_tflite_asr_recog((short *)read_buf, read_size, p1, p2);
    } else {
        result = 1;
    }

    return result;
}
#endif

#endif


#if (CONFIG_ASR_SERVICE_WITH_MIC)
audio_parameters_t g_aud_asr_parameters = {0};

void doorbell_asr_params_init(void)
{
    os_memset(&g_aud_asr_parameters, 0, sizeof(audio_parameters_t));
    g_aud_asr_parameters.aec = 1;
    g_aud_asr_parameters.uac = 0;
    g_aud_asr_parameters.rmt_recorder_sample_rate = DB_SAMPLE_RARE_16K;
    g_aud_asr_parameters.rmt_recorder_fmt = CODEC_FORMAT_PCM;
    g_aud_asr_parameters.asr = 1;
}

int doorbell_asr_turn_on(void)
{
    if (gl_db_audio_device_info == NULL) {
        LOGE("%s, invalid param!", __func__);
        return BK_FAIL;
    }

    if (gl_db_audio_device_info->asr_enable == BK_TRUE)
    {
        LOGD("%s already turn on\n", __func__);
        return BK_FAIL;
    }
#if (CONFIG_VOICE_SERVICE)
	if (gl_db_audio_device_info->audio_enable == BK_TRUE)
#endif
    {
        LOGD("%s, video/audio module open.", __func__);
        return BK_FAIL;
    }

    LOGD("%s entry\n", __func__);
    audio_parameters_t *parameters = &g_aud_asr_parameters;
    uint32_t mic_sample_rate = 8000;
    switch (parameters->rmt_recorder_sample_rate)
    {
        case DB_SAMPLE_RARE_8K:
            mic_sample_rate = 8000;
            break;

        case DB_SAMPLE_RARE_16K:
            mic_sample_rate = 16000;
            break;

        default:
            mic_sample_rate = 8000;
            break;
    }

    parameters->asr = 1;
    asr_cfg_t asr_cfg = {0};

    if (parameters->uac == 1)
    {
        asr_cfg_t asr_uac_cfg = ASR_BY_UAC_MIC_CFG_DEFAULT();
        asr_cfg = asr_uac_cfg;
        asr_cfg.mic_cfg.uac_mic_cfg.samp_rate      = mic_sample_rate;
        asr_cfg.mic_cfg.uac_mic_cfg.frame_size     = mic_sample_rate * 2 * 20 / 1000; //one frame size(20ms)
        asr_cfg.mic_cfg.uac_mic_cfg.out_block_size = asr_cfg.mic_cfg.uac_mic_cfg.frame_size;
        asr_cfg.mic_cfg.uac_mic_cfg.out_block_num  = 4;
    }
    else
    {
        asr_cfg_t asr_onboard_cfg = ASR_BY_ONBOARD_MIC_CFG_DEFAULT();
        asr_cfg = asr_onboard_cfg;
        asr_cfg.mic_cfg.onboard_mic_cfg.adc_cfg.sample_rate = mic_sample_rate;
        asr_cfg.mic_cfg.onboard_mic_cfg.frame_size          = mic_sample_rate * 2 * 20 / 1000; //one frame size(20ms)
        asr_cfg.mic_cfg.onboard_mic_cfg.out_block_size      = asr_cfg.mic_cfg.onboard_mic_cfg.frame_size;
        asr_cfg.mic_cfg.onboard_mic_cfg.out_block_num       = 4;

#if CONFIG_ADK_ONBOARD_MIC_STREAM_V2
        asr_cfg.mic_cfg.onboard_mic_cfg.ch_bitmap       = (1 << AUD_ADC_CHL_0);
        asr_cfg.mic_cfg.onboard_mic_cfg.adc_cfg.chl_num = 0;
        for(uint32_t j = 0; j < AUD_ADC_CHL_MAX; j++)
        {
            if(asr_cfg.mic_cfg.onboard_mic_cfg.ch_bitmap & (1 << j))
            {
                asr_cfg.mic_cfg.onboard_mic_cfg.adc_cfg.chl_num++;
            }
        }
        asr_cfg.mic_cfg.onboard_mic_cfg.adc_cfg.aec_en = parameters->aec;
#endif
    }

    if (parameters->asr == 1)
    {
        asr_cfg.asr_en = true;
        if (mic_sample_rate != asr_cfg.asr_sample_rate)
        {
#if CONFIG_ADK_RSP_ALGORITHM
            asr_cfg.asr_rsp_en = true;
            asr_cfg.rsp_cfg.rsp_alg_cfg.rsp_cfg.src_rate = mic_sample_rate;
#else
            asr_cfg.asr_rsp_en = false;
            LOGE("Need Open the aud resample Macro\n");
            goto error;
#endif
        } else
        {
            asr_cfg.asr_rsp_en = false;
        }
    }
    else
    {
        asr_cfg.asr_en     = false;
        asr_cfg.asr_rsp_en = false;
    }

    if (parameters->aec && !parameters->uac)
    {
        asr_cfg.aec_en = true;
        asr_cfg.aec_cfg.aec_alg_cfg.aec_cfg.mode                    = AEC_MODE_HARDWARE;
        asr_cfg.aec_cfg.aec_alg_cfg.aec_cfg.ns_type                 = NS_TRADITION;
        asr_cfg.aec_cfg.aec_alg_cfg.dual_ch                         = 0;
        asr_cfg.aec_cfg.aec_alg_cfg.multi_in_port_num               = 0;
        asr_cfg.aec_cfg.aec_alg_cfg.vad_cfg.vad_enable              = 0;
        asr_cfg.aec_cfg.aec_alg_cfg.aec_cfg.ec_only_output          = 1;
        asr_cfg.aec_cfg.aec_alg_cfg.aec_cfg.multi_output_use_ec_out = 1;
        asr_cfg.aec_cfg.aec_alg_cfg.out_block_num = 4;
    } else
    {
        asr_cfg.aec_en = false;
    }

    if (asr_cfg.asr_en == true)
    {
        asr_cfg.event_handle = NULL;
        asr_cfg.args         = NULL;
        gl_db_audio_device_info->asr_handle = bk_asr_create(&asr_cfg);
        if (!gl_db_audio_device_info->asr_handle)
        {
            LOGE("asr init fail\n");
            goto error;
        }

        if (mic_sample_rate == 16000) {
            asr_cfg.read_pool_size = mic_sample_rate * 2 * 20 / 1000;
        }
        else if (mic_sample_rate == 8000) {
            asr_cfg.read_pool_size = 2 * mic_sample_rate * 2 * 20 / 1000;
        }

        bk_asr_init_with_mic(&asr_cfg, gl_db_audio_device_info->asr_handle);

        {
            aud_asr_cfg_t aud_asr_cfg = AUDIO_ASR_CFG_DEFAULT();
            aud_asr_cfg.asr_handle    = gl_db_audio_device_info->asr_handle;

            aud_asr_cfg.aud_asr_result_handle = bk_audio_engine_asr_result_handle;
        #if CONFIG_BEKEN_KWS
            aud_asr_cfg.aud_asr_init   = bk_tflite_asr_init;
            aud_asr_cfg.aud_asr_deinit = bk_tflite_asr_deinit;
            aud_asr_cfg.aud_asr_recog  = bk_doorbell_asr_recog;
            aud_asr_cfg.max_read_size  = 1280;
            aud_asr_cfg.task_stack     = 25 * 1024;
            aud_asr_cfg.mem_type       = AUDIO_MEM_TYPE_PSRAM;
        #endif
            aud_asr_cfg.p1             = (void *)&g_audio_engine_asr_text;
            aud_asr_cfg.p2             = (void *)&g_audio_engine_asr_score;

            gl_db_audio_device_info->aud_asr_handle = bk_aud_asr_init(&aud_asr_cfg);
            if (!gl_db_audio_device_info->aud_asr_handle)
            {
                LOGE("aud asr init fail\n");
                goto error;
            }
        }
    }

    if (asr_cfg.asr_en == true)
    {
        if (BK_OK != bk_asr_start(gl_db_audio_device_info->asr_handle))
        {
            LOGE("asr start fail\n");
            goto error;
        }
        if (BK_OK != bk_aud_asr_start(gl_db_audio_device_info->aud_asr_handle))
        {
            LOGE("aud asr start fail\n");
            goto error;
        }
    }
    gl_db_audio_device_info->asr_enable = BK_TRUE;
    LOGD("%s out\n", __func__);

    return BK_OK;
error:
    if (gl_db_audio_device_info->aud_asr_handle)
    {
        bk_aud_asr_stop(gl_db_audio_device_info->aud_asr_handle);
    }
    if (gl_db_audio_device_info->asr_handle)
    {
        bk_asr_stop(gl_db_audio_device_info->asr_handle);
    }
    if (gl_db_audio_device_info->aud_asr_handle)
    {
        bk_aud_asr_deinit(gl_db_audio_device_info->aud_asr_handle);
    }

    gl_db_audio_device_info->aud_asr_handle = NULL;
    gl_db_audio_device_info->asr_handle     = NULL;
    gl_db_audio_device_info->asr_enable     = BK_FALSE;
    return BK_FAIL;
}

int doorbell_asr_turn_off(void)
{
    if (gl_db_audio_device_info == NULL) {
        LOGE("%s, invalid param!", __func__);
        return BK_FAIL;
    }

    if (gl_db_audio_device_info->asr_enable == BK_FALSE)
    {
        LOGD("%s already turn off\n", __func__);
        return BK_FAIL;
    }
    LOGD("%s entry\n", __func__);

    gl_db_audio_device_info->asr_enable = BK_FALSE;

    if (gl_db_audio_device_info->aud_asr_handle)
    {
        bk_aud_asr_stop(gl_db_audio_device_info->aud_asr_handle);
    }
    if (gl_db_audio_device_info->asr_handle)
    {
        bk_asr_stop(gl_db_audio_device_info->asr_handle);
    }

    if (gl_db_audio_device_info->aud_asr_handle)
    {
        bk_aud_asr_deinit(gl_db_audio_device_info->aud_asr_handle);
    }
    if (gl_db_audio_device_info->asr_handle)
    {
        bk_asr_deinit(gl_db_audio_device_info->asr_handle);
    }

    gl_db_audio_device_info->aud_asr_handle = NULL;
    gl_db_audio_device_info->asr_handle     = NULL;
    gl_db_audio_device_info->asr_enable     = BK_FALSE;

    LOGD("%s out\n", __func__);
    return BK_OK;
}

void doorbell_asr_arbitrate(void)
{
    bool busy;

#if CONFIG_NTWK_CLIENT_SERVICE_ENABLE
    /* Resource-constrained: any active media service (camera/audio/lcd) preempts ASR. */
    busy = (doorbell_mm_service_get_status() != 0);
#else
    busy = (gl_db_audio_device_info != NULL &&
            gl_db_audio_device_info->audio_enable == BK_TRUE);
#endif

    /* ASR is armed only once at boot/wakeup (see ap_main). At runtime we only ever
     * turn it OFF when a media service is active; the idle gap before keepalive
     * sleep is too short to be worth re-arming, so we never turn it back on here. */
    if (busy)
    {
        doorbell_asr_turn_off();
    }
}

void cli_doorbell_asr_turn_off(void)
{
    doorbell_asr_turn_off();
}

void cli_doorbell_asr_turn_on(uint32_t aec, uint32_t uac, uint32_t sample_rate, uint8_t asr_en)
{
    g_aud_asr_parameters.aec = aec;
    g_aud_asr_parameters.uac = uac;
    g_aud_asr_parameters.rmt_recorder_sample_rate = sample_rate;
    g_recog_en = asr_en;

    doorbell_asr_turn_on();
}

#endif


bk_err_t doorbell_audio_event_handle(voice_evt_t event, void *param, void *args)
{
    doorbell_msg_t msg;

    switch (event)
    {
        case VOC_EVT_MIC_NOT_SUPPORT:
        case VOC_EVT_SPK_NOT_SUPPORT:
        case VOC_EVT_ERROR_UNKNOW:
        case VOC_EVT_STOP:
            LOGD("%s, -->>event: %d\n", __func__, event);
            msg.event = DBEVT_VOICE_EVENT;
            msg.param = event;
            doorbell_send_msg(&msg);
            break;

        default:
            break;
    }

    return BK_OK;
}

#if CONFIG_DOORBELL_AUDIO_SHARED_CAPTURE
/*
 * Tuya-style split:
 *   - The microphone is captured continuously by the smart_ipc audio pump
 *     (audio_record) and never changes hands, so recording has no gaps.
 *   - The speaker is opened only for a talk session; prompt tones keep their
 *     own short-lived pipeline and are dropped while a talk session is active.
 *   - AEC is applied in software on the uplink, using the PCM sent to the DAC
 *     as the reference. The SDK voice service is not used at all here.
 */
#define DB_AUDIO_TALK_RATE            16000
#define DB_AUDIO_TALK_BITS            16
#define DB_AUDIO_TALK_CHANNELS        1
#define DB_AUDIO_TALK_FRAME_BYTES     (DB_AUDIO_TALK_RATE * (DB_AUDIO_TALK_BITS / 8) * 20 / 1000)
#define DB_AUDIO_TALK_FRAME_SAMPLES   (DB_AUDIO_TALK_FRAME_BYTES / 2)
#define DB_AUDIO_TALK_PA_ON_DELAY_MS  2
#define DB_AUDIO_TALK_ACQUIRE_MS      3000

/* AEC reference delay window and local ring (100 ms of 16 kHz mono). */
#define DB_AUDIO_AEC_MAX_DELAY        1000
#define DB_AUDIO_REF_RING_SAMPLES     1600
/* AEC tuning, same defaults the SDK element uses; only single-mic is forced. */
#define DB_AUDIO_AEC_MIC_DELAY        16
#define DB_AUDIO_AEC_EC_DEPTH         0x0a
#define DB_AUDIO_AEC_VOL              14
#define DB_AUDIO_AEC_NS_LEVEL         7
#define DB_AUDIO_AEC_NS_PARA          2
#define DB_AUDIO_AEC_FILTER           0x07

typedef struct
{
    audio_pipeline_handle_t pipeline;
    audio_element_handle_t raw_stream;
    audio_element_handle_t speaker;
    bool started;
} db_talk_speaker_t;

static db_talk_speaker_t s_talk_speaker;
static beken_mutex_t s_talk_lock;
static volatile bool s_talk_active;

static AECContext *s_talk_aec;
static int16_t *s_talk_aec_mic;
static int16_t *s_talk_aec_ref;
static int16_t *s_talk_aec_out;
static uint32_t s_talk_aec_samples;

static int16_t s_talk_ref_ring[DB_AUDIO_REF_RING_SAMPLES];
static volatile uint32_t s_talk_ref_wr;
static volatile uint32_t s_talk_ref_rd;

bool doorbell_audio_is_talking(void)
{
    return s_talk_active;
}

static void db_talk_apply_gain(void *arg, float gain_db)
{
    (void)arg;

    if (s_talk_lock == NULL || rtos_lock_mutex(&s_talk_lock) != BK_OK)
    {
        return;
    }
    /* Hold the lock so that db_talk_speaker_close() cannot release the element
     * while the gain is being written. */
    if (s_talk_speaker.speaker != NULL)
    {
        (void)onboard_speaker_stream_set_digital_gain(s_talk_speaker.speaker,
                                                      gain_db);
    }
    (void)rtos_unlock_mutex(&s_talk_lock);
}

static void db_talk_request_stop(void *arg)
{
    (void)arg;

    /* Only used by audio_output_stop_all(): tear the talk session down
     * synchronously.  TALK is never preempted by another speaker user. */
    (void)doorbell_audio_turn_off();
    /* Idempotent: also covers the already-closed early return above. */
    (void)audio_output_release(AUDIO_OUTPUT_USER_TALK);
}

static const audio_output_client_t s_talk_client = {
    .request_stop = db_talk_request_stop,
    .apply_gain = db_talk_apply_gain,
    .arg = NULL,
};

static void db_talk_ref_reset(void)
{
    s_talk_ref_wr = 0U;
    s_talk_ref_rd = 0U;
}

/* Drop the oldest sample on overflow: the network path must never block here. */
static void db_talk_ref_write(const int16_t *samples, uint32_t count)
{
    uint32_t i;

    for (i = 0U; i < count; i++)
    {
        uint32_t next = (s_talk_ref_wr + 1U) % DB_AUDIO_REF_RING_SAMPLES;

        if (next == s_talk_ref_rd)
        {
            s_talk_ref_rd = (s_talk_ref_rd + 1U) % DB_AUDIO_REF_RING_SAMPLES;
        }
        s_talk_ref_ring[s_talk_ref_wr] = samples[i];
        s_talk_ref_wr = next;
    }
}

static void db_talk_aec_close(void)
{
    if (s_talk_aec != NULL)
    {
        psram_free(s_talk_aec);
        s_talk_aec = NULL;
    }
    s_talk_aec_mic = NULL;
    s_talk_aec_ref = NULL;
    s_talk_aec_out = NULL;
    s_talk_aec_samples = 0U;
}

static bk_err_t db_talk_aec_open(void)
{
    uint32_t size;
    uint32_t value = 0U;
    uint32_t frame_samples = 0U;

    if (s_talk_aec != NULL)
    {
        return BK_OK;
    }

    size = aec_size(DB_AUDIO_AEC_MAX_DELAY);
    s_talk_aec = (AECContext *)psram_malloc(size);
    if (s_talk_aec == NULL)
    {
        LOGE("%s, no memory for aec (%u)\n", __func__, (unsigned int)size);
        return BK_FAIL;
    }
    os_memset(s_talk_aec, 0, size);

    s_talk_aec->fs = 0;
    aec_init(s_talk_aec, DB_AUDIO_TALK_RATE);

    /* Frame buffers owned by the algorithm itself. */
    aec_ctrl(s_talk_aec, AEC_CTRL_CMD_GET_TX_BUF, (uint32_t)(uintptr_t)&value);
    s_talk_aec_mic = (int16_t *)(uintptr_t)value;
    aec_ctrl(s_talk_aec, AEC_CTRL_CMD_GET_RX_BUF, (uint32_t)(uintptr_t)&value);
    s_talk_aec_ref = (int16_t *)(uintptr_t)value;
    aec_ctrl(s_talk_aec, AEC_CTRL_CMD_GET_OUT_BUF, (uint32_t)(uintptr_t)&value);
    s_talk_aec_out = (int16_t *)(uintptr_t)value;

    /* Single onboard mic: keep the default module set, disable dual-mic mode. */
    aec_ctrl(s_talk_aec, AEC_CTRL_CMD_SET_FLAGS, 0x1f & ~AEC_DM_FLAG_MSK);
    aec_ctrl(s_talk_aec, AEC_CTRL_CMD_SET_MIC_DELAY, DB_AUDIO_AEC_MIC_DELAY);
    aec_ctrl(s_talk_aec, AEC_CTRL_CMD_SET_EC_DEPTH, DB_AUDIO_AEC_EC_DEPTH);
    aec_ctrl(s_talk_aec, AEC_CTRL_CMD_SET_REF_SCALE, 0);
    aec_ctrl(s_talk_aec, AEC_CTRL_CMD_SET_VOL, DB_AUDIO_AEC_VOL);
    aec_ctrl(s_talk_aec, AEC_CTRL_CMD_SET_MAX_DELAY, DB_AUDIO_AEC_MAX_DELAY);
    aec_ctrl(s_talk_aec, AEC_CTRL_CMD_SET_DELAY_BUFF, (uint32_t)(uintptr_t)s_talk_aec->refbuff);
    aec_ctrl(s_talk_aec, AEC_CTRL_CMD_SET_NS_LEVEL, DB_AUDIO_AEC_NS_LEVEL);
    aec_ctrl(s_talk_aec, AEC_CTRL_CMD_SET_NS_PARA, DB_AUDIO_AEC_NS_PARA);
    aec_ctrl(s_talk_aec, AEC_CTRL_CMD_SET_NS_FILTER, DB_AUDIO_AEC_FILTER);
    aec_ctrl(s_talk_aec, AEC_CTRL_CMD_SET_EC_FILTER, DB_AUDIO_AEC_FILTER);
    aec_ctrl(s_talk_aec, AEC_CTRL_CMD_GET_FRAME_SAMPLE, (uint32_t)(uintptr_t)&frame_samples);

    if (frame_samples != DB_AUDIO_TALK_FRAME_SAMPLES ||
        s_talk_aec_mic == NULL || s_talk_aec_ref == NULL || s_talk_aec_out == NULL)
    {
        LOGE("%s, unexpected aec frame: %u\n", __func__, (unsigned int)frame_samples);
        db_talk_aec_close();
        return BK_FAIL;
    }
    s_talk_aec_samples = frame_samples;
    LOGI("%s, aec ready, %u samples/frame\n", __func__, (unsigned int)frame_samples);
    return BK_OK;
}

int doorbell_audio_talk_process(const int16_t *mic, int16_t *out, uint32_t samples)
{
    uint32_t i;

    if (!s_talk_active || mic == NULL || out == NULL || samples == 0U)
    {
        return 0;
    }
    if (s_talk_lock == NULL || rtos_lock_mutex(&s_talk_lock) != BK_OK)
    {
        return 0;
    }

    if (s_talk_aec == NULL || s_talk_aec_samples != samples)
    {
        /* No echo canceller: the raw microphone frame still goes upstream. */
        os_memcpy(out, mic, samples * sizeof(int16_t));
        (void)rtos_unlock_mutex(&s_talk_lock);
        return (int)(samples * sizeof(int16_t));
    }

    /* The reference is the PCM handed to the DAC, played back 0..40 ms later. */
    for (i = 0U; i < samples; i++)
    {
        if (s_talk_ref_rd != s_talk_ref_wr)
        {
            s_talk_aec_ref[i] = s_talk_ref_ring[s_talk_ref_rd];
            s_talk_ref_rd = (s_talk_ref_rd + 1U) % DB_AUDIO_REF_RING_SAMPLES;
        }
        else
        {
            s_talk_aec_ref[i] = 0;
        }
    }
    os_memcpy(s_talk_aec_mic, mic, samples * sizeof(int16_t));
    aec_proc(s_talk_aec, s_talk_aec_ref, s_talk_aec_mic, s_talk_aec_out);
    os_memcpy(out, s_talk_aec_out, samples * sizeof(int16_t));

    (void)rtos_unlock_mutex(&s_talk_lock);
    return (int)(samples * sizeof(int16_t));
}

static void db_talk_speaker_close(void)
{
    if (s_talk_speaker.pipeline != NULL)
    {
        if (s_talk_speaker.started)
        {
            (void)audio_pipeline_stop(s_talk_speaker.pipeline);
            (void)audio_pipeline_wait_for_stop(s_talk_speaker.pipeline);
            s_talk_speaker.started = false;
        }
        (void)audio_pipeline_unlink(s_talk_speaker.pipeline);
        if (s_talk_speaker.speaker != NULL)
        {
            (void)audio_pipeline_unregister(s_talk_speaker.pipeline, s_talk_speaker.speaker);
        }
        if (s_talk_speaker.raw_stream != NULL)
        {
            (void)audio_pipeline_unregister(s_talk_speaker.pipeline, s_talk_speaker.raw_stream);
        }
        (void)audio_pipeline_deinit(s_talk_speaker.pipeline);
        s_talk_speaker.pipeline = NULL;
    }

    if (s_talk_speaker.speaker != NULL)
    {
        (void)audio_element_deinit(s_talk_speaker.speaker);
        s_talk_speaker.speaker = NULL;
    }
    if (s_talk_speaker.raw_stream != NULL)
    {
        (void)audio_element_deinit(s_talk_speaker.raw_stream);
        s_talk_speaker.raw_stream = NULL;
    }
}

static bk_err_t db_talk_speaker_open(void)
{
    audio_pipeline_cfg_t pipeline_cfg = DEFAULT_AUDIO_PIPELINE_CONFIG();
    raw_stream_cfg_t raw_cfg = RAW_STREAM_CFG_DEFAULT();
    onboard_speaker_stream_cfg_t speaker_cfg = ONBOARD_SPEAKER_STREAM_CFG_DEFAULT();
    const char *link_tag[] = {"talk_raw", "talk_speaker"};
    int i;

    os_memset(&s_talk_speaker, 0, sizeof(s_talk_speaker));

    s_talk_speaker.pipeline = audio_pipeline_init(&pipeline_cfg);
    if (s_talk_speaker.pipeline == NULL)
    {
        LOGE("%s, pipeline init failed\n", __func__);
        return BK_FAIL;
    }

    raw_cfg.type = AUDIO_STREAM_WRITER;
    raw_cfg.output_port_type = PORT_TYPE_RB;
    raw_cfg.out_block_size = DB_AUDIO_TALK_FRAME_BYTES;
    raw_cfg.out_block_num = 2;
    s_talk_speaker.raw_stream = raw_stream_init(&raw_cfg);
    if (s_talk_speaker.raw_stream == NULL)
    {
        LOGE("%s, raw stream init failed\n", __func__);
        goto fail;
    }

    speaker_cfg.chl_num = DB_AUDIO_TALK_CHANNELS;
    for (i = 0; i < AUD_DAC_SOURCE_MAX; i++)
    {
        speaker_cfg.sample_rate[i] = DB_AUDIO_TALK_RATE;
        speaker_cfg.frame_size[i] = DB_AUDIO_TALK_FRAME_BYTES;
    }
    speaker_cfg.dac_source_bitmap = (1U << AUD_DAC_SOURCE_CALL);
    speaker_cfg.main_dac_source = AUD_DAC_SOURCE_CALL;
    speaker_cfg.bits = DB_AUDIO_TALK_BITS;
    speaker_cfg.dig_gain = audio_output_get_dig_gain_db();
    speaker_cfg.ana_gain = AUDIO_OUTPUT_ANA_GAIN_DB;
    speaker_cfg.pa_ctrl_en = true;
    speaker_cfg.pa_ctrl_gpio = DB_AUDIO_PA_GPIO;
    speaker_cfg.pa_on_level = 1;
    speaker_cfg.pa_on_delay = DB_AUDIO_TALK_PA_ON_DELAY_MS;
    speaker_cfg.pa_off_delay = 0;
    speaker_cfg.multi_in_port_num = 0;
    speaker_cfg.multi_out_port_num = 0;

    s_talk_speaker.speaker = onboard_speaker_stream_init(&speaker_cfg);
    if (s_talk_speaker.speaker == NULL)
    {
        LOGE("%s, speaker stream init failed\n", __func__);
        goto fail;
    }

    if (audio_pipeline_register(s_talk_speaker.pipeline, s_talk_speaker.raw_stream, "talk_raw") != BK_OK ||
        audio_pipeline_register(s_talk_speaker.pipeline, s_talk_speaker.speaker, "talk_speaker") != BK_OK)
    {
        LOGE("%s, pipeline register failed\n", __func__);
        goto fail;
    }

    if (audio_pipeline_link(s_talk_speaker.pipeline, link_tag, 2) != BK_OK)
    {
        LOGE("%s, pipeline link failed\n", __func__);
        goto fail;
    }

    if (audio_pipeline_run(s_talk_speaker.pipeline) != BK_OK)
    {
        LOGE("%s, pipeline run failed\n", __func__);
        goto fail;
    }

    s_talk_speaker.started = true;
    return BK_OK;

fail:
    db_talk_speaker_close();
    return BK_FAIL;
}
#endif /* CONFIG_DOORBELL_AUDIO_SHARED_CAPTURE */


int doorbell_audio_turn_off(void)
{
#if CONFIG_DOORBELL_AUDIO_SHARED_CAPTURE
    const char *service_name;
#endif

    if (gl_db_audio_device_info == NULL)
    {
        LOGE("%s, invalid param!\n", __func__);
        return BK_FAIL;
    }
    if (gl_db_audio_device_info->audio_enable == BK_FALSE)
    {
        /* Idempotent: a repeated request must not fail the RPC caller. */
        LOGD("%s already turn off, nothing to do\n", __func__);

        return BK_OK;
    }

    LOGD("%s entry\n", __func__);

    gl_db_audio_device_info->audio_enable = BK_FALSE;

#if CONFIG_DOORBELL_AUDIO_SHARED_CAPTURE
    /* Stop consuming microphone frames first, then release the speaker. */
    s_talk_active = false;
    if (s_talk_lock != NULL && rtos_lock_mutex(&s_talk_lock) == BK_OK)
    {
        db_talk_speaker_close();
        db_talk_ref_reset();
        (void)rtos_unlock_mutex(&s_talk_lock);
    }
    bk_gpio_set_output_low(DB_AUDIO_PA_GPIO);
    /* Speaker pipeline is closed and the PA is off: give the DAC back. */
    (void)audio_output_release(AUDIO_OUTPUT_USER_TALK);

    service_name = ntwk_trans_get_service_name();

    ntwk_trans_chan_abort(NTWK_TRANS_CHAN_AUDIO, true);

    /* NULL service_name just means the network layer is already released;
     * don't abort local audio teardown, or the voice loop leaks. */
    if (service_name != NULL && strcmp(service_name, "cs2_service") == 0)
    {
        ntwk_trans_chan_stop(NTWK_TRANS_CHAN_AUDIO);
    }
#else
    const char *service_name = ntwk_trans_get_service_name();

    ntwk_trans_chan_abort(NTWK_TRANS_CHAN_AUDIO, true);

    /* NULL service_name just means the network layer is already released;
     * don't abort local audio teardown, or the voice loop leaks. */
    if (service_name != NULL && strcmp(service_name, "cs2_service") == 0)
    {
        ntwk_trans_chan_stop(NTWK_TRANS_CHAN_AUDIO);
    }

    if (gl_db_audio_device_info->voice_read_handle)
    {
        bk_voice_read_stop(gl_db_audio_device_info->voice_read_handle);
    }

    if (gl_db_audio_device_info->voice_write_handle)
    {
        bk_voice_write_stop(gl_db_audio_device_info->voice_write_handle);
    }

    if (gl_db_audio_device_info->voice_handle)
    {
#if CONFIG_AUD_PARAM_CTRL
        media_audio_param_unbind_voc_handle();
#endif
        bk_voice_stop(gl_db_audio_device_info->voice_handle);
    }

    if (gl_db_audio_device_info->voice_read_handle)
    {
        bk_voice_read_deinit(gl_db_audio_device_info->voice_read_handle);
    }

    if (gl_db_audio_device_info->voice_write_handle)
    {
        bk_voice_write_deinit(gl_db_audio_device_info->voice_write_handle);
    }

    if (gl_db_audio_device_info->voice_handle)
    {
        bk_voice_deinit(gl_db_audio_device_info->voice_handle);
    }
    gl_db_audio_device_info->voice_read_handle = NULL;
    gl_db_audio_device_info->voice_write_handle = NULL;
    gl_db_audio_device_info->voice_handle = NULL;
#endif

    LOGD("%s out\n", __func__);
    return BK_OK;
}

int doorbell_audio_turn_on(audio_parameters_t *parameters)
{
    if (gl_db_audio_device_info == NULL || parameters == NULL)
    {
        LOGE("%s, invalid param!\n", __func__);
        return BK_FAIL;
    }

    if (gl_db_audio_device_info->audio_enable == BK_TRUE)
    {
        /* Idempotent: a repeated request must not fail the RPC caller. */
        LOGD("%s already turn on, keep current session\n", __func__);

        return BK_OK;
    }

    LOGD("%s, AEC: %d, UAC: %d, sample rate: %d, %d, fmt: %d, %d\n", __func__,
         parameters->aec, parameters->uac, parameters->rmt_recorder_sample_rate,
         parameters->rmt_player_sample_rate, parameters->rmt_recorder_fmt, parameters->rmt_player_fmt);

#if CONFIG_DOORBELL_AUDIO_SHARED_CAPTURE
    const char *service_name;

    /*
     * The microphone is captured continuously by the smart_ipc audio pump and
     * is fixed to the onboard mic at 16 kHz PCM. Only the speaker is opened
     * here, so the capture stream never changes hands.
     */
    if (parameters->uac != 0 ||
        parameters->rmt_recorder_sample_rate != DB_SAMPLE_RARE_16K ||
        parameters->rmt_player_sample_rate != DB_SAMPLE_RARE_16K ||
        parameters->rmt_recorder_fmt != CODEC_FORMAT_PCM ||
        parameters->rmt_player_fmt != CODEC_FORMAT_PCM)
    {
        LOGE("%s, unsupported params, uac: %d, rate: %d, %d, fmt: %d, %d\n", __func__,
             parameters->uac, parameters->rmt_recorder_sample_rate,
             parameters->rmt_player_sample_rate, parameters->rmt_recorder_fmt,
             parameters->rmt_player_fmt);
        return BK_FAIL;
    }

    /* Without a network session the captured frames have no sink. */
    service_name = ntwk_trans_get_service_name();
    if (service_name == NULL)
    {
        LOGE("%s, service_name is NULL\n", __func__);
        return BK_FAIL;
    }

    /* Talk has the highest priority: tones are dropped, a siren loop is
     * preempted and finishes its teardown before the DAC is taken over. */
    if (audio_output_acquire(AUDIO_OUTPUT_USER_TALK, &s_talk_client,
                             DB_AUDIO_TALK_ACQUIRE_MS) != BK_OK)
    {
        LOGE("%s, speaker busy\n", __func__);
        return BK_FAIL;
    }

    if (s_talk_lock == NULL || rtos_lock_mutex(&s_talk_lock) != BK_OK)
    {
        LOGE("%s, talk lock unavailable\n", __func__);
        (void)audio_output_release(AUDIO_OUTPUT_USER_TALK);
        return BK_FAIL;
    }

    db_talk_ref_reset();
    if (db_talk_aec_open() != BK_OK)
    {
        /* Degrade to the raw microphone path: talking still works. */
        LOGW("%s, aec unavailable, uplink stays raw\n", __func__);
    }
    if (db_talk_speaker_open() != BK_OK)
    {
        (void)rtos_unlock_mutex(&s_talk_lock);
        (void)audio_output_release(AUDIO_OUTPUT_USER_TALK);
        LOGE("%s, speaker open fail\n", __func__);
        return BK_FAIL;
    }

    s_talk_active = true;
    gl_db_audio_device_info->audio_enable = BK_TRUE;
    (void)rtos_unlock_mutex(&s_talk_lock);

    ntwk_trans_chan_abort(NTWK_TRANS_CHAN_AUDIO, false);

    if (strcmp(service_name, "cs2_service") == 0)
    {
        ntwk_trans_chan_start(NTWK_TRANS_CHAN_AUDIO, NULL);
    }

    LOGD("%s out\n", __func__);
    return BK_OK;
#else
    /* Legacy per-session pipeline: configure and start everything here. */
    voice_cfg_t voice_cfg = {0};
    uint32_t mic_sample_rate = 8000;
    uint32_t spk_sample_rate = 8000;

    switch (parameters->rmt_recorder_sample_rate)
    {
        case DB_SAMPLE_RARE_8K:
            mic_sample_rate = 8000;
            break;

        case DB_SAMPLE_RARE_16K:
            mic_sample_rate = 16000;
            break;

        default:
            mic_sample_rate = 8000;
            break;
    }

    switch (parameters->rmt_player_sample_rate)
    {
        case DB_SAMPLE_RARE_8K:
            spk_sample_rate = 8000;
            break;

        case DB_SAMPLE_RARE_16K:
            spk_sample_rate = 16000;
            break;

        default:
            spk_sample_rate = 8000;
            break;
    }

    if (parameters->uac == 1)
    {
        voice_cfg_t voice_uac_cfg = VOICE_BY_UAC_MIC_SPK_CFG_DEFAULT();
        voice_cfg = voice_uac_cfg;
        voice_cfg.mic_cfg.uac_mic_cfg.samp_rate = mic_sample_rate;
        voice_cfg.mic_cfg.uac_mic_cfg.frame_size = mic_sample_rate * 2 * 20 / 1000; /* 20ms */
        voice_cfg.mic_cfg.uac_mic_cfg.out_block_size = voice_cfg.mic_cfg.uac_mic_cfg.frame_size;
        voice_cfg.mic_cfg.uac_mic_cfg.out_block_num = 2;

        voice_cfg.spk_cfg.uac_spk_cfg.samp_rate = spk_sample_rate;
        voice_cfg.spk_cfg.uac_spk_cfg.frame_size = spk_sample_rate * 2 * 20 / 1000; /* 20ms */
    }
    else
    {
        voice_cfg_t voice_onboard_cfg = VOICE_BY_ONBOARD_MIC_SPK_CFG_DEFAULT();
        voice_cfg = voice_onboard_cfg;
        voice_cfg.mic_cfg.onboard_mic_cfg.adc_cfg.sample_rate = mic_sample_rate;
        voice_cfg.mic_cfg.onboard_mic_cfg.frame_size = mic_sample_rate * 2 * 20 / 1000; /* 20ms */
        voice_cfg.mic_cfg.onboard_mic_cfg.out_block_size = voice_cfg.mic_cfg.onboard_mic_cfg.frame_size;
        voice_cfg.mic_cfg.onboard_mic_cfg.out_block_num = 2;

        #if CONFIG_ADK_ONBOARD_SPEAKER_STREAM_V2
        if (spk_sample_rate == 8000)
        {
            voice_cfg.spk_cfg.onboard_spk_cfg.dac_source_bitmap = ONBOARD_SPEAKER_STREAM_DAC_SOURCE_CALL_BIT;
            voice_cfg.spk_cfg.onboard_spk_cfg.main_dac_source = AUD_DAC_SOURCE_CALL;
            voice_cfg.spk_cfg.onboard_spk_cfg.sample_rate[AUD_DAC_SOURCE_CALL] = spk_sample_rate;
            voice_cfg.spk_cfg.onboard_spk_cfg.frame_size[AUD_DAC_SOURCE_CALL] = spk_sample_rate * 2 * 20 / 1000; /* 20ms */
        }
        else
        {
            voice_cfg.spk_cfg.onboard_spk_cfg.dac_source_bitmap = ONBOARD_SPEAKER_STREAM_DAC_SOURCE_A2DP_BIT;
            voice_cfg.spk_cfg.onboard_spk_cfg.main_dac_source = AUD_DAC_SOURCE_A2DP;
            voice_cfg.spk_cfg.onboard_spk_cfg.sample_rate[AUD_DAC_SOURCE_A2DP] = spk_sample_rate;
            voice_cfg.spk_cfg.onboard_spk_cfg.frame_size[AUD_DAC_SOURCE_A2DP] = spk_sample_rate * 2 * 20 / 1000; /* 20ms */
        }
        voice_cfg.spk_cfg.onboard_spk_cfg.dig_gain = -16.0f;
        voice_cfg.spk_cfg.onboard_spk_cfg.ana_gain = 4;

        voice_cfg.spk_cfg.onboard_spk_cfg.dac_chl    = AUD_DAC_CHL_L;
        voice_cfg.spk_cfg.onboard_spk_cfg.pa_ctrl_en = true;
        voice_cfg.spk_cfg.onboard_spk_cfg.pa_ctrl_gpio = GPIO_55;
        voice_cfg.spk_cfg.onboard_spk_cfg.pa_on_level  = 1;
        voice_cfg.spk_cfg.onboard_spk_cfg.pa_on_delay  = 0;
        voice_cfg.spk_cfg.onboard_spk_cfg.pa_off_delay = 0;
        #else
        voice_cfg.spk_cfg.onboard_spk_cfg.sample_rate = spk_sample_rate;
        voice_cfg.spk_cfg.onboard_spk_cfg.frame_size = spk_sample_rate * 2 * 20 / 1000; /* 20ms */
        #endif
        #if CONFIG_ADK_ONBOARD_MIC_STREAM_V2
        voice_cfg.mic_cfg.onboard_mic_cfg.ch_bitmap = (1 << AUD_ADC_CHL_0);
        voice_cfg.mic_cfg.onboard_mic_cfg.adc_cfg.chl_num = 0;
        for (uint32_t j = 0; j < AUD_ADC_CHL_MAX; j++)
        {
            if (voice_cfg.mic_cfg.onboard_mic_cfg.ch_bitmap & (1 << j))
            {
                voice_cfg.mic_cfg.onboard_mic_cfg.adc_cfg.chl_num++;
            }
        }
        voice_cfg.mic_cfg.onboard_mic_cfg.adc_cfg.aec_en = parameters->aec;
        #endif
    }

#if CONFIG_VOICE_SERVICE_EQ
    voice_cfg.eq_en = true;
    if (voice_cfg.eq_en)
    {
        eq_algorithm_cfg_t eq_cfg = DEFAULT_EQ_ALGORITHM_CONFIG();
        eq_cfg.eq_mode = EQ_MODE_SOFTWARE;
        voice_cfg.eq_cfg.eq_alg_cfg = eq_cfg;
    }
#endif

    if (parameters->aec == 1)
    {
        voice_cfg.aec_en = true;
        voice_cfg.aec_cfg.aec_alg_cfg.aec_cfg.fs = mic_sample_rate;

        if (parameters->uac == 1)
        {
            voice_cfg.aec_cfg.aec_alg_cfg.aec_cfg.mode = AEC_MODE_SOFTWARE;
            voice_cfg.aec_cfg.aec_alg_cfg.dual_ch = 0;
            voice_cfg.aec_cfg.aec_alg_cfg.multi_in_port_num = 1;
        }
        else
        {
            #if CONFIG_SOC_BK7259
            voice_cfg.aec_cfg.aec_alg_cfg.dual_ch = 0;
            voice_cfg.aec_cfg.aec_alg_cfg.aec_cfg.mode = AEC_MODE_HARDWARE;
            voice_cfg.aec_cfg.aec_alg_cfg.multi_in_port_num = 0;
            #endif
        }
    }
    else
    {
        voice_cfg.aec_en = false;
    }

    switch (parameters->rmt_recorder_fmt)
    {
        case CODEC_FORMAT_G711A:
        case CODEC_FORMAT_G711U:
        {
            g711_encoder_cfg_t g711_encoder_cfg = DEFAULT_G711_ENCODER_CONFIG();
            voice_cfg.enc_cfg.g711_enc_cfg = g711_encoder_cfg;
            if (parameters->rmt_recorder_fmt == CODEC_FORMAT_G711A)
            {
                voice_cfg.enc_type = AUDIO_ENC_TYPE_G711A;
                voice_cfg.enc_cfg.g711_enc_cfg.enc_mode = G711_ENC_MODE_A_LOW;
            }
            else
            {
                voice_cfg.enc_type = AUDIO_ENC_TYPE_G711U;
                voice_cfg.enc_cfg.g711_enc_cfg.enc_mode = G711_ENC_MODE_U_LOW;
            }
            voice_cfg.enc_cfg.g711_enc_cfg.buf_sz = mic_sample_rate * 2 * 20 / 1000; /* 20ms */
            voice_cfg.enc_cfg.g711_enc_cfg.out_block_size = voice_cfg.enc_cfg.g711_enc_cfg.buf_sz >> 1;
            voice_cfg.read_pool_size = voice_cfg.enc_cfg.g711_enc_cfg.out_block_size;

            g711_decoder_cfg_t g711_decoder_cfg = DEFAULT_G711_DECODER_CONFIG();
            voice_cfg.dec_cfg.g711_dec_cfg = g711_decoder_cfg;
            if (parameters->rmt_recorder_fmt == CODEC_FORMAT_G711A)
            {
                voice_cfg.dec_type = AUDIO_DEC_TYPE_G711A;
                voice_cfg.dec_cfg.g711_dec_cfg.dec_mode = G711_DEC_MODE_A_LOW;
            }
            else
            {
                voice_cfg.dec_type = AUDIO_DEC_TYPE_G711U;
                voice_cfg.dec_cfg.g711_dec_cfg.dec_mode = G711_DEC_MODE_U_LOW;
            }
            voice_cfg.dec_cfg.g711_dec_cfg.out_block_size = spk_sample_rate * 2 * 20 / 1000; /* 20ms */
            voice_cfg.dec_cfg.g711_dec_cfg.buf_sz = voice_cfg.dec_cfg.g711_dec_cfg.out_block_size >> 1;
            voice_cfg.write_pool_size = voice_cfg.dec_cfg.g711_dec_cfg.buf_sz;
        }
        break;

        case CODEC_FORMAT_PCM:
        {
            voice_cfg.enc_type = AUDIO_ENC_TYPE_PCM;
            voice_cfg.enc_cfg.pcm_enc_cfg = 0;
            voice_cfg.dec_type = AUDIO_DEC_TYPE_PCM;
            voice_cfg.dec_cfg.pcm_dec_cfg = 0;

            voice_cfg.read_pool_size = mic_sample_rate * 2 * 20 / 1000; /* 20ms */
            voice_cfg.write_pool_size = spk_sample_rate * 2 * 20 / 1000; /* 20ms */
        }
        break;

        default:
        {
            LOGE("not support encoder format\n");
            goto error;
        }
        break;
    }

    voice_cfg.event_handle = NULL;
    voice_cfg.args = NULL;
    gl_db_audio_device_info->voice_handle = bk_voice_init(&voice_cfg);
    if (!gl_db_audio_device_info->voice_handle)
    {
        LOGE("voice init fail\n");
        goto error;
    }

    {
        voice_read_cfg_t voice_read_cfg = VOICE_READ_CFG_DEFAULT();
        voice_read_cfg.voice_handle = gl_db_audio_device_info->voice_handle;
        voice_read_cfg.max_read_size = 1280;
        voice_read_cfg.voice_read_callback = doorbell_voice_send_callback;
        voice_read_cfg.args = NULL;
        voice_read_cfg.task_stack = 1024 * 4;
        voice_read_cfg.mem_type = AUDIO_MEM_TYPE_PSRAM;
        gl_db_audio_device_info->voice_read_handle = bk_voice_read_init(&voice_read_cfg);
        if (!gl_db_audio_device_info->voice_read_handle)
        {
            LOGE("voice read init fail\n");
            goto error;
        }
    }

    {
        voice_write_cfg_t voice_write_cfg = VOICE_WRITE_CFG_DEFAULT();
        voice_write_cfg.voice_handle = gl_db_audio_device_info->voice_handle;
        voice_write_cfg.mem_type = AUDIO_MEM_TYPE_PSRAM;
        gl_db_audio_device_info->voice_write_handle = bk_voice_write_init(&voice_write_cfg);
        if (!gl_db_audio_device_info->voice_write_handle)
        {
            LOGE("voice write init fail\n");
            goto error;
        }
    }

    if (BK_OK != bk_voice_start(gl_db_audio_device_info->voice_handle))
    {
        LOGE("voice start fail\n");
        goto error;
    }

    if (BK_OK != bk_voice_read_start(gl_db_audio_device_info->voice_read_handle))
    {
        LOGE("voice read start fail\n");
        goto error;
    }

    if (BK_OK != bk_voice_write_start(gl_db_audio_device_info->voice_write_handle))
    {
        LOGE("voice write start fail\n");
        goto error;
    }

#if CONFIG_AUD_PARAM_CTRL
    media_audio_param_bind_voc_handle(gl_db_audio_device_info->voice_handle, spk_sample_rate);
#endif

    gl_db_audio_device_info->audio_enable = BK_TRUE;

    {
        const char *service_name = ntwk_trans_get_service_name();

        /* On failure the pipeline is already started, so a bare return would
         * leak the voice handles and leave the mic loop running. */
        if (service_name == NULL)
        {
            LOGE("%s, service_name is NULL\n", __func__);
            goto error;
        }

        ntwk_trans_chan_abort(NTWK_TRANS_CHAN_AUDIO, false);

        if (strcmp(service_name, "cs2_service") == 0)
        {
            ntwk_trans_chan_start(NTWK_TRANS_CHAN_AUDIO, NULL);
        }
    }

    return BK_OK;

error:
    gl_db_audio_device_info->audio_enable = BK_FALSE;

    if (gl_db_audio_device_info->voice_read_handle)
    {
        bk_voice_read_stop(gl_db_audio_device_info->voice_read_handle);
    }

    if (gl_db_audio_device_info->voice_write_handle)
    {
        bk_voice_write_stop(gl_db_audio_device_info->voice_write_handle);
    }

    if (gl_db_audio_device_info->voice_handle)
    {
#if CONFIG_AUD_PARAM_CTRL
        media_audio_param_unbind_voc_handle();
#endif
        bk_voice_stop(gl_db_audio_device_info->voice_handle);
    }

    if (gl_db_audio_device_info->voice_read_handle)
    {
        bk_voice_read_deinit(gl_db_audio_device_info->voice_read_handle);
    }

    if (gl_db_audio_device_info->voice_write_handle)
    {
        bk_voice_write_deinit(gl_db_audio_device_info->voice_write_handle);
    }

    if (gl_db_audio_device_info->voice_handle)
    {
        bk_voice_deinit(gl_db_audio_device_info->voice_handle);
    }
    gl_db_audio_device_info->voice_read_handle = NULL;
    gl_db_audio_device_info->voice_write_handle = NULL;
    gl_db_audio_device_info->voice_handle = NULL;

    return BK_FAIL;
#endif /* CONFIG_DOORBELL_AUDIO_SHARED_CAPTURE */
}

void cli_doorbell_audio_turn_on(uint32_t aec, uint32_t uac, uint32_t sample_rate, uint32_t fmt)
{
    LOGD("%s, aec: %u, uac: %u, sample_rate: %u, fmt: %u\n", __func__, aec, uac, sample_rate, fmt);
    audio_parameters_t parameters = {0};
    parameters.aec = aec;
    parameters.uac = uac;
    switch (sample_rate)
    {
        case 8000:
            parameters.rmt_recorder_sample_rate = DB_SAMPLE_RARE_8K;
            parameters.rmt_player_sample_rate   = DB_SAMPLE_RARE_8K;
            break;
        case 16000:
            parameters.rmt_recorder_sample_rate = DB_SAMPLE_RARE_16K;
            parameters.rmt_player_sample_rate   = DB_SAMPLE_RARE_16K;
            break;
        default:
            parameters.rmt_recorder_sample_rate = DB_SAMPLE_RARE_16K;
            parameters.rmt_player_sample_rate   = DB_SAMPLE_RARE_16K;
            break;
    }
    switch (fmt)
    {
        case 1:
        case 3:
            parameters.rmt_recorder_fmt = CODEC_FORMAT_G711A;
            parameters.rmt_player_fmt   = CODEC_FORMAT_G711A;
            break;
        case 2:
            parameters.rmt_recorder_fmt = CODEC_FORMAT_PCM;
            parameters.rmt_player_fmt   = CODEC_FORMAT_PCM;
            break;
        default:
            parameters.rmt_recorder_fmt = CODEC_FORMAT_G711A;
            parameters.rmt_player_fmt   = CODEC_FORMAT_G711A;
            break;
    }

    doorbell_audio_turn_on(&parameters);
}

void cli_doorbell_audio_turn_off(void)
{
    LOGD("%s, entry\n", __func__);
    doorbell_audio_turn_off();
}

int doorbell_audio_acoustics(uint32_t index, uint32_t param)
{
    LOGD("%s, %u, %u\n", __func__, index, param);
#if 0
    bk_err_t ret = BK_FAIL;

    switch (index)
    {
        case AA_ECHO_DEPTH:
            ret = bk_aud_intf_set_aec_para(AUD_INTF_VOC_AEC_EC_DEPTH, param);
            break;
        case AA_MAX_AMPLITUDE:
            ret = bk_aud_intf_set_aec_para(AUD_INTF_VOC_AEC_TXRX_THR, param);
            break;
        case AA_MIN_AMPLITUDE:
            ret = bk_aud_intf_set_aec_para(AUD_INTF_VOC_AEC_TXRX_FLR, param);
            break;
        case AA_NOISE_LEVEL:
            ret = bk_aud_intf_set_aec_para(AUD_INTF_VOC_AEC_NS_LEVEL, param);
            break;
        case AA_NOISE_PARAM:
            ret = bk_aud_intf_set_aec_para(AUD_INTF_VOC_AEC_NS_PARA, param);
            break;
    }

    return ret;
#endif
    return -1;
}

void doorbell_audio_data_callback(uint8_t *data, uint32_t length)
{
#if CONFIG_DOORBELL_AUDIO_SHARED_CAPTURE
    int ret;

    if (data == NULL || length == 0U || !s_talk_active)
    {
        return;
    }
    if (s_talk_lock == NULL || rtos_lock_mutex(&s_talk_lock) != BK_OK)
    {
        return;
    }

    /* The same PCM fed to the DAC is the echo-canceller reference. */
    db_talk_ref_write((const int16_t *)data, length / sizeof(int16_t));

    if (s_talk_speaker.raw_stream != NULL)
    {
        ret = raw_stream_write(s_talk_speaker.raw_stream, (char *)data, (int)length);
        if (ret != (int)length)
        {
            LOGV("write speaker data fail, need_write: %u, ret: %d\n",
                 (unsigned int)length, ret);
        }
    }

    (void)rtos_unlock_mutex(&s_talk_lock);
#else
    bk_err_t ret = BK_OK;

    if (gl_db_audio_device_info->audio_enable)
    {
        ret = bk_voice_write_frame_data(gl_db_audio_device_info->voice_write_handle, (char *)data, length);
        if (ret != length)
        {
            LOGV("write speaker data fail, need_write: %d, ret: %d\n", length, ret);
        }
    }
#endif
}

int doorbell_audio_device_init(void)
{
    if (gl_db_audio_device_info == NULL)
    {
        gl_db_audio_device_info = os_malloc(sizeof(db_audio_device_info_t));
    }

    if (gl_db_audio_device_info == NULL)
    {
        LOGE("malloc gl_db_audio_device_info failed\n");
        return  BK_FAIL;
    }

    os_memset(gl_db_audio_device_info, 0, sizeof(db_audio_device_info_t));

#if CONFIG_DOORBELL_AUDIO_SHARED_CAPTURE
    if (s_talk_lock == NULL && rtos_init_mutex(&s_talk_lock) != BK_OK)
    {
        LOGE("talk mutex init failed\n");
        os_free(gl_db_audio_device_info);
        gl_db_audio_device_info = NULL;
        return BK_FAIL;
    }

    (void)audio_output_init();
    (void)audio_output_register_client(AUDIO_OUTPUT_USER_TALK, &s_talk_client);
#endif

#if (CONFIG_ASR_SERVICE)
    doorbell_asr_params_init();
#endif

    return BK_OK;
}

void doorbell_audio_device_deinit(void)
{
    if (gl_db_audio_device_info)
    {
#if CONFIG_DOORBELL_AUDIO_SHARED_CAPTURE
        (void)doorbell_audio_turn_off();
        db_talk_aec_close();
        if (s_talk_lock != NULL)
        {
            (void)rtos_deinit_mutex(&s_talk_lock);
            s_talk_lock = NULL;
        }
#endif

        os_free(gl_db_audio_device_info);
        gl_db_audio_device_info = NULL;
    }
}
