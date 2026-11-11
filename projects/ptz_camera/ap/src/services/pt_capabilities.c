#include "pt_capabilities.h"

#include <components/log.h>

#include "device_cloud.h"
#include "doorbell_capabilities.h"

#define TAG "pt_cap"

#define LOGE(...) BK_LOGE(TAG, ##__VA_ARGS__)

/* Static capability table: supported decides the bit, options_json is emitted
 * only when supported is true. Capabilities that are not implemented yet keep
 * their target options, so they can later be enabled by flipping supported
 * alone. */
static const doorbell_capability_t s_capabilities[] = {
    { DOORBELL_CAP_PREVIEW,              true,  NULL },
    { DOORBELL_CAP_PLAYBACK,             true,  NULL },
    { DOORBELL_CAP_PLAYBACK_SPEED,       true,  "{\"values\":[0.5,1,2,4]}" },
    { DOORBELL_CAP_PLAYBACK_AUDIO,       true,  NULL },
    { DOORBELL_CAP_TWO_WAY_AUDIO,        true,  NULL },
    { DOORBELL_CAP_RECORD_ENABLE,        true,  NULL },
    { DOORBELL_CAP_RECORD_MODE,          true,  "{\"values\":[\"event\",\"continuous\"]}" },
    { DOORBELL_CAP_EVENT_CLIP_DURATION,  false, "{\"values\":[10,20,30],\"unit\":\"s\"}" },
    { DOORBELL_CAP_STORAGE_INFO,         true,  NULL },
    { DOORBELL_CAP_STORAGE_FORMAT,       true,  NULL },
    { DOORBELL_CAP_STORAGE_EJECT,        false, NULL },
    { DOORBELL_CAP_STORAGE_DELETE_CLIP,  true,  "{\"maxPerRequest\":300}" },
    { DOORBELL_CAP_PTZ_MOVE,             true,
      "{\"directions\":[\"up\",\"down\",\"left\",\"right\"],"
      "\"panSteps\":4050,\"tiltSteps\":1100,"
      "\"durationMinMs\":100,\"durationMaxMs\":5000}" },
    { DOORBELL_CAP_PTZ_FOLLOW,           true,  NULL },
    { DOORBELL_CAP_PTZ_PRESET,           true,  "{\"maxCount\":4,\"goto\":true}" },
    { DOORBELL_CAP_PTZ_CRUISE,           true,
      "{\"modes\":[\"panorama\",\"preset\"],\"maxWindows\":4}" },
    { DOORBELL_CAP_PTZ_CALIBRATION,      true,  NULL },
    { DOORBELL_CAP_IMAGE_OSD,            true,  NULL },
    { DOORBELL_CAP_IMAGE_NIGHT_VISION,   true,  "{\"values\":[\"auto\",\"on\",\"off\"]}" },
    { DOORBELL_CAP_IMAGE_FLIP,           true,  "{\"modes\":[\"off\",\"flip180\",\"mirror\"]}" },
    { DOORBELL_CAP_IMAGE_ANTI_FLICKER,   true,  "{\"values\":[\"off\",\"50hz\",\"60hz\"]}" },
    { DOORBELL_CAP_MOTION_DETECTION,     true,  NULL },
    { DOORBELL_CAP_MOTION_AREA,          false, NULL },
    { DOORBELL_CAP_SOUND_DETECTION,      false, "{\"sensitivityValues\":[0,1]}" },
    { DOORBELL_CAP_SIREN,                false, NULL },
    { DOORBELL_CAP_ALARM_SOUND,          true,  NULL },
    { DOORBELL_CAP_LIGHT_CONTROL,        false, "{\"values\":[\"auto\",\"on\",\"off\"]}" },
    { DOORBELL_CAP_SPEAKER_VOLUME,       false, "{\"min\":0,\"max\":100,\"step\":10}" },
    { DOORBELL_CAP_DEVICE_REBOOT,        true,  NULL },
    { DOORBELL_CAP_STORAGE_DOWNLOAD,     false, NULL },
    { DOORBELL_CAP_IMAGE_PRIVACY,        true,  NULL },
};

bk_err_t pt_capabilities_register(void)
{
    bk_err_t ret;

    ret = doorbell_capabilities_register(s_capabilities,
                                         sizeof(s_capabilities) / sizeof(s_capabilities[0]));
    if (ret != BK_OK) {
        LOGE("register capability table failed: %d\r\n", ret);
        return ret;
    }

    ret = device_cloud_register_capabilities_cb(doorbell_capabilities_fragment);
    if (ret != BK_OK) {
        LOGE("register capability callback failed: %d\r\n", ret);
    }

    return ret;
}
