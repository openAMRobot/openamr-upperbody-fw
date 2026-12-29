# SPDX-License-Identifier: MIT
# The tests of the shared modules copied from platform-fw (tools/sync/shared_modules.txt).
cmake_minimum_required(VERSION 3.16)
project(oamr_host_shared_tests LANGUAGES C)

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

add_executable(test_tick_clock test_tick_clock.c ${REPO_ROOT}/firmware/timebase/src/tick_clock.c)
target_include_directories(test_tick_clock PRIVATE ${REPO_ROOT}/tests/host/common ${REPO_ROOT}/firmware/timebase/include)
add_test(NAME test_tick_clock COMMAND test_tick_clock)

add_executable(test_can_tx_tracker test_can_tx_tracker.c ${REPO_ROOT}/firmware/transport/src/can_tx_tracker.c)
target_include_directories(test_can_tx_tracker PRIVATE ${REPO_ROOT}/tests/host/common ${REPO_ROOT}/firmware/transport/include)
add_test(NAME test_can_tx_tracker COMMAND test_can_tx_tracker)

add_test(NAME shared_modules_unchanged COMMAND sh ${REPO_ROOT}/tools/sync/check_shared_modules.sh)
