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
    src/services/pt_hardware_service.c
    src/services/pt_light_service.c
    src/services/pt_monitor_service.c
    src/services/pt_qr_provision_service.c
    src/modules/pt_motor.c
    src/modules/pt_person_detect.cc
    src/modules/pt_person_follow.c
)

if (CONFIG_PT_TRACKING)
    list(APPEND srcs
        src/modules/pt_face_detect.cc
    )
endif()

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
    prompt_tone
    video_osd
    webclient
    psa_mbedtls
    json
)
armino_component_register(SRCS "${srcs}" INCLUDE_DIRS "${incs}" PRIV_REQUIRES "${priv_req}")
