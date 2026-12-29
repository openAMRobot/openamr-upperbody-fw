# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)
project(oamr_host_lift_node_tests LANGUAGES C)

option(OAMR_SANITIZE "Enable AddressSanitizer and UndefinedBehaviorSanitizer" ON)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
if(OAMR_SANITIZE)
    add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address,undefined)
endif()
add_compile_options(-Wall -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes -Wpedantic)

enable_testing()
set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../..")
set(FW "${REPO_ROOT}/firmware")

add_library(lift STATIC
    ${FW}/lift_core/src/lift_core.c ${FW}/lift_core/src/lift_config.c ${FW}/lift_core/src/lift_duty.c
    ${FW}/lift_node/src/lift_node.c ${FW}/lift_node/src/lift_permit_rx.c
    ${FW}/lift_hw/ifx007t/src/ifx007t.c ${FW}/lift_hw/hall2/src/hall2.c ${FW}/lift_hw/internal_cutoff/src/internal_cutoff.c)
target_include_directories(lift PUBLIC ${FW}/lift_core/include ${FW}/lift_hw/include ${FW}/lift_node/include
    ${FW}/lift_hw/ifx007t/include ${FW}/lift_hw/hall2/include ${FW}/lift_hw/internal_cutoff/include
    ${REPO_ROOT}/boards/stm32/nucleo_g491re/Config ${REPO_ROOT}/tests/host/common)

foreach(t test_lift_node test_lift_system)
    add_executable(${t} ${t}.c)
    target_link_libraries(${t} PRIVATE lift)
    add_test(NAME ${t} COMMAND ${t})
endforeach()
