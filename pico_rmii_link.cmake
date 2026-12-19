# Include this file from a Pico SDK project (after pico_sdk_init()) to get the
# `pico_rmii_link` INTERFACE library:
#
#   include(path/to/pico-raw-rmii-link/pico_rmii_link.cmake)
#   target_link_libraries(my_app pico_rmii_link)
#
# The .pio headers in src/ are pre-generated (pioasm -v 1) so the Arduino
# build works too. Regenerate them if you change the .pio sources.

if (NOT TARGET pico_rmii_link)
    add_library(pico_rmii_link INTERFACE)
    target_sources(pico_rmii_link INTERFACE
        ${CMAKE_CURRENT_LIST_DIR}/src/PicoRawRMII_Driver.c
        ${CMAKE_CURRENT_LIST_DIR}/src/PicoRawRMII_MDIO.c
    )
    target_include_directories(pico_rmii_link INTERFACE
        ${CMAKE_CURRENT_LIST_DIR}/src
    )
    target_link_libraries(pico_rmii_link INTERFACE
        pico_stdlib
        pico_unique_id
        hardware_pio
        hardware_dma
        hardware_clocks
        hardware_irq
        hardware_vreg
    )
endif()
