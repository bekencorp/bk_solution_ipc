set(incs include)
set(srcs)

if (CONFIG_PROMPT_TONE)
    list(APPEND srcs
        src/prompt_tone.c
        src/prompt_tone_data.c
    )
endif()

set(reqs
    avdk_driver
    bk_peripheral
    audio_output
)

armino_component_register(
    SRCS "${srcs}"
    INCLUDE_DIRS "${incs}"
    REQUIRES "${reqs}"
)
