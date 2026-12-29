# SPDX-License-Identifier: MIT
# The image identity check of the CTL-017 board layer.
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

add_executable(test_board_id test_board_id.c)
target_include_directories(test_board_id PRIVATE ${REPO_ROOT}/tests/host/common ${REPO_ROOT}/boards/stm32/nucleo_g491re/App)
add_test(NAME test_board_id COMMAND test_board_id)
