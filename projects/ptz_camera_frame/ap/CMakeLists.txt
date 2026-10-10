# ptz_camera_frame is ptz_camera plus the line-interrupt 3DNR video path. Every
# source file that is not part of that path is compiled straight out of
# ../../ptz_camera so the two projects can never drift apart; only ap_main.c is
# local, because it has to register the extra NDR CLI.
set(PTZ_AP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../ptz_camera/ap)

set(incs
    .
    include
    src
    ${PTZ_AP_DIR}
    ${PTZ_AP_DIR}/include
    ${PTZ_AP_DIR}/src/services
    ${PTZ_AP_DIR}/src/modules
)

set(srcs
    ap_main.c
    src/pt_dma_copy.c
    src/pt_frame_dnr_line.c
    src/ptz_frame_bringup.c
    ${PTZ_AP_DIR}/ap_cli.c
    ${PTZ_AP_DIR}/src/services/pt_state_machine.c
    ${PTZ_AP_DIR}/src/services/pt_device_control.c
    ${PTZ_AP_DIR}/src/services/pt_hardware_service.c
    ${PTZ_AP_DIR}/src/services/pt_light_service.c
    ${PTZ_AP_DIR}/src/services/pt_monitor_service.c
    ${PTZ_AP_DIR}/src/services/pt_qr_provision_service.c
    ${PTZ_AP_DIR}/src/modules/pt_motor.c
    ${PTZ_AP_DIR}/src/modules/pt_person_detect.cc
    ${PTZ_AP_DIR}/src/modules/pt_person_follow.c
)

if (CONFIG_AUD_PARAM_CTRL)
    list(APPEND incs ${PTZ_AP_DIR}/audio_param)
    list(APPEND srcs ${PTZ_AP_DIR}/audio_param/audio_para.c)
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
    # Added on top of ptz_camera for the frame-mode encoder and the ISP flexa
    # ring the NDR assembler reads from.
    bk_camera
    bk_encoder
)
armino_component_register(SRCS "${srcs}" INCLUDE_DIRS "${incs}" PRIV_REQUIRES "${priv_req}")
