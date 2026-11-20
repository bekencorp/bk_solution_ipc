set(incs include)

set(srcs)
if (CONFIG_DEVICE_CLOUD)
    list(APPEND srcs
        src/device_cloud_core.c
        src/device_cloud_store.c
        src/device_cloud_wifi.c
        src/device_cloud_cs2.c
    )
endif()

set(req
    webclient
    json
    psa_mbedtls
    core_mqtt_client
    doorbell_common
    bk_bluetooth
    bk_wifi_driver
    lwip_intf_v2_1
    easy_flash
    bk_wifi_backup
)

armino_component_register(SRCS "${srcs}" INCLUDE_DIRS "${incs}" REQUIRES "${req}")
