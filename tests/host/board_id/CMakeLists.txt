# SPDX-License-Identifier: MIT
# The image identity check of the CTL-017 board layer, once per device macro.
cmake_minimum_required(VERSION 3.16)
project(oamr_host_board_id_tests LANGUAGES C)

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
set(BOARD_APP "${REPO_ROOT}/boards/stm32/nucleo_g491re/App")

foreach(DEV G474 G491)
    string(TOLOWER "${DEV}" dev)
    add_executable(test_board_id_${dev} test_board_id.c)
    target_include_directories(test_board_id_${dev} PRIVATE ${REPO_ROOT}/tests/host/common ${BOARD_APP})
    target_compile_definitions(test_board_id_${dev} PRIVATE STM32${DEV}xx)
    add_test(NAME test_board_id_${dev} COMMAND test_board_id_${dev})
endforeach()

# Neither or both device macros: board_id.h must stop the build.
add_test(NAME board_id_needs_one_device
         COMMAND ${CMAKE_COMMAND} -DCC=${CMAKE_C_COMPILER} -DAPP=${BOARD_APP} -P ${CMAKE_CURRENT_SOURCE_DIR}/one_device.cmake)
