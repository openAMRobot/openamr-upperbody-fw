# SPDX-License-Identifier: MIT
# board_id_needs_one_device: board_id.h refuses to compile without a device macro and with both.
# Run: cmake -DCC=<c compiler> -DAPP=<board App dir> -P one_device.cmake
foreach(defs "" "-DSTM32G474xx;-DSTM32G491xx")
    execute_process(COMMAND ${CC} -fsyntax-only -x c ${defs} "${APP}/board_id.h"
                    RESULT_VARIABLE rc ERROR_VARIABLE err OUTPUT_QUIET)
    if(rc EQUAL 0 OR NOT err MATCHES "board_id.h: define")
        message(FATAL_ERROR "board_id.h compiled with device macros '${defs}' (rc ${rc}): ${err}")
    endif()
endforeach()
foreach(defs "-DSTM32G474xx" "-DSTM32G491xx")
    execute_process(COMMAND ${CC} -fsyntax-only -x c ${defs} "${APP}/board_id.h" RESULT_VARIABLE rc ERROR_VARIABLE err)
    if(NOT rc EQUAL 0)
        message(FATAL_ERROR "board_id.h failed with ${defs}: ${err}")
    endif()
endforeach()
message(STATUS "board_id_needs_one_device: neither and both refused, each single device accepted")
