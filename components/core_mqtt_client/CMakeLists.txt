set(incs .)

set(srcs)
if (CONFIG_COREMQTT_CLIENT)
    list(APPEND srcs
        core_mqtt_client.c
    )
endif()

set(req
    app
    bk_wifi_driver
    lwip_intf_v2_1
)

armino_component_register(SRCS "${srcs}" INCLUDE_DIRS "${incs}" REQUIRES "${req}")
