set(incs include .)
set(srcs)

if (CONFIG_INTEGRATION_DOORBELL_KVS)
	list(APPEND srcs
		src/doorbell_core.c
		src/doorbell_kvs_boarding_stubs.c
		src/doorbell_network.c
		src/doorbell_kvs_network_transfer.c
	)
elseif (CONFIG_INTEGRATION_DOORBELL)
	if (CONFIG_BLE_BOARDING_JSON_PROFILE)
		list(APPEND srcs
			src/doorbell_core_v2.c
			src/doorbell_boarding_v2.c
			src/doorbell_network.c
		)
	else()
		list(APPEND srcs
			src/doorbell_core.c
			src/doorbell_boarding.c
			src/doorbell_network.c
		)
	endif()
	if (CONFIG_MDS_SNAPSHOT)
		list(APPEND srcs src/doorbell_snapshot_sd.c)
	endif()
endif()

if (CONFIG_INTEGRATION_DOORBELL AND CONFIG_NTWK_CLIENT_SERVICE_ENABLE)
	list(APPEND srcs
		src/doorbell_ipc_msg.c
	)
endif()

if (CONFIG_VOICE_SERVICE)
	list(APPEND srcs
		src/doorbell_audio_device.c
	)
endif()

set(req media_utils bk_network_transfer avdk_utils lwip_intf_v2_1 bk_wifi_driver cs2p2p bk_bluetooth multimedia_device_service bk_peripheral media_service bk_asr_service bk_vfs audio_output)

armino_component_register(SRCS "${srcs}" INCLUDE_DIRS "${incs}" REQUIRES "${req}"
)
