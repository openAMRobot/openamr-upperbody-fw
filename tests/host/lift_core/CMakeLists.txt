# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)
project(oamr_host_lift_core_tests LANGUAGES C)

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

# The core sees only its own headers and the lift_hw interfaces.
add_library(lift_core STATIC ${FW}/lift_core/src/lift_core.c ${FW}/lift_core/src/lift_config.c ${FW}/lift_core/src/lift_duty.c)
target_include_directories(lift_core PUBLIC ${FW}/lift_core/include ${FW}/lift_hw/include)

add_executable(test_lift_core test_lift_core.c)
target_include_directories(test_lift_core PRIVATE ${REPO_ROOT}/tests/host/common
    ${REPO_ROOT}/boards/stm32/nucleo_g491re/Config
    ${FW}/lift_hw/ifx007t/include ${FW}/lift_hw/internal_cutoff/include ${FW}/lift_node/include)
target_link_libraries(test_lift_core PRIVATE lift_core)
add_test(NAME test_lift_core COMMAND test_lift_core)

add_test(NAME lift_core_include_guard
         COMMAND ${CMAKE_COMMAND} -DREPO_ROOT=${REPO_ROOT} -P ${CMAKE_CURRENT_SOURCE_DIR}/include_guard.cmake)
