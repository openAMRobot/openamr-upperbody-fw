# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)
project(oamr_host_lift_hw_tests LANGUAGES C)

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
set(HW "${REPO_ROOT}/firmware/lift_hw")

add_executable(test_lift_hw test_lift_hw.c
    ${HW}/ifx007t/src/ifx007t.c ${HW}/hall2/src/hall2.c ${HW}/internal_cutoff/src/internal_cutoff.c)
target_include_directories(test_lift_hw PRIVATE ${REPO_ROOT}/tests/host/common ${HW}/include
    ${HW}/ifx007t/include ${HW}/hall2/include ${HW}/internal_cutoff/include)
add_test(NAME test_lift_hw COMMAND test_lift_hw)
