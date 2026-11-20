set(incs include)
set(srcs
    src/audio_output.c
)

set(reqs
    avdk_driver
    bk_peripheral
)

armino_component_register(
    SRCS "${srcs}"
    INCLUDE_DIRS "${incs}"
    REQUIRES "${reqs}"
)
