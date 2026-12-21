# SPDX-License-Identifier: MIT
# lift_core_include_guard: the portable core and the lift_hw interfaces include nothing but each
# other and the C standard headers. No HAL, no board header, no concrete implementation
# (ifx007t, hall2, internal_cutoff), no node. Run: cmake -DREPO_ROOT=<repo> -P include_guard.cmake
set(allowed
    "<stdbool.h>" "<stdint.h>" "<stddef.h>" "<string.h>"
    "\"oamr/lift_core.h\"" "\"oamr/lift_config.h\"" "\"oamr/lift_duty.h\""
    "\"oamr/lift_motor.h\"" "\"oamr/lift_position.h\"" "\"oamr/lift_supply.h\"" "\"oamr/lift_end_stop.h\"")

file(GLOB_RECURSE files
    "${REPO_ROOT}/firmware/lift_core/*.c" "${REPO_ROOT}/firmware/lift_core/*.h"
    "${REPO_ROOT}/firmware/lift_hw/include/*.h")
list(LENGTH files n)
if(n LESS 8)
    message(FATAL_ERROR "include guard: only ${n} files found under ${REPO_ROOT}")
endif()

set(bad "")
foreach(f IN LISTS files)
    file(STRINGS "${f}" lines REGEX "^[ \t]*#[ \t]*include")
    foreach(line IN LISTS lines)
        string(REGEX REPLACE "^[ \t]*#[ \t]*include[ \t]*" "" inc "${line}")
        string(REGEX REPLACE "[ \t]*(/[*/].*)?$" "" inc "${inc}")
        list(FIND allowed "${inc}" i)
        if(i EQUAL -1)
            string(APPEND bad "\n  ${f}: ${inc}")
        endif()
    endforeach()
endforeach()
if(NOT bad STREQUAL "")
    message(FATAL_ERROR "lift_core_include_guard: not allowed in the core or its interfaces:${bad}")
endif()
message(STATUS "lift_core_include_guard: ${n} files, only core, interface and standard headers")
