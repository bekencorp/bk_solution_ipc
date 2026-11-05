set(incs include .)
set(srcs)

if (CONFIG_SMART_IPC)

if (CONFIG_INTEGRATION_DOORBELL_KVS)
	list(APPEND srcs
		src/doorbell_devices.c
		src/doorbell_cmd.c
	)
elseif (CONFIG_INTEGRATION_DOORBELL)
	list(APPEND srcs
		src/doorbell_network_transfer.c
		src/doorbell_devices.c
		src/doorbell_cmd.c
		src/doorbell_jsonrpc.c
		src/doorbell_capabilities.c
		src/doorbell_rpc_core.c
		src/doorbell_rpc_preview.c
		src/doorbell_rpc_media.c
		src/doorbell_rpc_device.c
		src/doorbell_rpc_system.c
		src/doorbell_rpc_image.c
		src/doorbell_rpc_playback.c
		src/bk_smart_config.c
		src/h264_stream_hub.c
		src/h264_frame_pump.c
		src/audio_stream_hub.c
		src/audio_frame_pump.c
	)
endif()

if (CONFIG_INTEGRATION_DOORBELL AND CONFIG_NTWK_CLIENT_SERVICE_ENABLE)
	list(APPEND srcs
		src/doorbell_keepalive.c
	)
endif()

endif() # CONFIG_SMART_IPC

# audio_record only provides sources when CONFIG_AUDIO_RECORD is enabled; it
# registers as an interface library otherwise. Listed unconditionally because
# CONFIG_* values are not reliably visible while component CMake files run.
set(req doorbell_common media_utils bk_network_transfer avdk_utils lwip_intf_v2_1 bk_wifi_driver cs2p2p bk_bluetooth multimedia_device_service bk_peripheral media_service bk_asr_service bk_vfs bk_encoder bk_frame_buffer json audio_record)

if (CONFIG_VIDEO_OSD)
	list(APPEND req video_osd)
endif()

armino_component_register(SRCS "${srcs}" INCLUDE_DIRS "${incs}" REQUIRES "${req}"
)
