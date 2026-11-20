set(incs
    .
    include
    src
    src/services
    src/modules
)

set(srcs
    ap_main.c
    ap_cli.c
    src/services/pt_state_machine.c
    src/services/pt_device_control.c
    src/services/pt_settings.c
    src/services/pt_privacy_service.c
    src/services/pt_hardware_service.c
    src/services/pt_light_service.c
    src/services/pt_monitor_service.c
    src/services/pt_siren.c
    src/services/pt_sound_service.c
    src/services/pt_qr_provision_service.c
    src/services/pt_sd_storage_service.c
    src/services/pt_record_service.c
    src/services/pt_playback_service.c
    src/services/pt_download_service.c
    src/services/pt_ptz_session.c
    src/services/pt_state_store.c
    src/services/pt_command_core.c
    src/modules/pt_motor.c
    src/modules/pt_person_follow.c
)

if (CONFIG_AUD_PARAM_CTRL)
    list(APPEND incs ./audio_param)
    list(APPEND srcs audio_param/audio_para.c)
endif()

set(priv_req
    multimedia_device_service
    avdk_utils
    avdk_driver
    media_service
    smart_ipc
    avdk_nn_module
    bk_tflite_micro
    bk_network_transfer
    lwip_intf_v2_1
    bk_frame_buffer
    bk_peripheral
    bk_cli
    device_cloud
    bk_wifi_backup
    easy_flash
    prompt_tone
    audio_output
    bk_vfs
    bk_video_recorder
    video_osd
    webclient
    psa_mbedtls
    json
)

# 3DNR framework: line-interrupt assembler + HPDMA copy + frame-mode bring-up.
# The ACTIVE pipeline is still chosen at runtime via the RAM mode flag
# (pt_3dnr_mode_enabled), read once per camera turn-on.
if (CONFIG_PTZ_CAMERA_3DNR_SUPPORT)
    list(APPEND srcs
        src/3dnr/pt_dma_copy.c
        src/3dnr/pt_frame_dnr_line.c
        src/3dnr/pt_3dnr_bringup.c
    )
    list(APPEND priv_req
        # Frame-mode encoder and the ISP flexa ring the NDR assembler reads from.
        bk_camera
        bk_encoder
    )
endif()

armino_component_register(SRCS "${srcs}" INCLUDE_DIRS "${incs}" PRIV_REQUIRES "${priv_req}")
