# The CP side is identical to ptz_camera: 3DNR lives entirely on the AP. Compile
# it straight out of the other project rather than keeping a copy.
set(PTZ_CP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../ptz_camera/cp)

set(incs ${PTZ_CP_DIR}
         ${PTZ_CP_DIR}/db_ipc_msg
         ${PTZ_CP_DIR}/keepalive
         ${PTZ_CP_DIR}/powerctrl
         ${PTZ_CP_DIR}/db_pack
    )

set(srcs
    ${PTZ_CP_DIR}/cp_main.c
    )

list(APPEND srcs
    ${PTZ_CP_DIR}/db_ipc_msg/db_ipc_msg.c
    ${PTZ_CP_DIR}/db_pack/db_pack.c
    ${PTZ_CP_DIR}/keepalive/db_keepalive.c
    ${PTZ_CP_DIR}/powerctrl/powerctrl.c
)

if (CONFIG_VND_CAL)
if (CONFIG_OVERRIDE_VND_CAL)
    list(APPEND srcs
        ${PTZ_CP_DIR}/vnd_cal.c
    )
endif()
endif()

set(priv_req controller_if lwip_intf_v2_1 bk_bluetooth)

armino_component_register(SRCS "${srcs}" INCLUDE_DIRS "${incs}" PRIV_REQUIRES "${priv_req}")
