# SPDX-License-Identifier: MIT
# Runs EXE, hashes its stdout and compares with the GOLDEN file
# (first non-comment line: "<sha256> <lines>").
execute_process(COMMAND ${EXE} OUTPUT_FILE ${OUT} RESULT_VARIABLE rc)
if(NOT rc EQUAL 0)
  message(FATAL_ERROR "equiv_trace exited with ${rc}")
endif()
file(SHA256 ${OUT} got)
file(STRINGS ${OUT} lines)
list(LENGTH lines n)
file(STRINGS ${GOLDEN} g REGEX "^[0-9a-f]")
string(REGEX MATCH "^([0-9a-f]+) ([0-9]+)" _ "${g}")
if(NOT got STREQUAL CMAKE_MATCH_1 OR NOT n EQUAL CMAKE_MATCH_2)
  message(FATAL_ERROR "no-motion trace differs from base 176d0e1: got ${got} ${n}, want ${CMAKE_MATCH_1} ${CMAKE_MATCH_2}. Trace: ${OUT}")
endif()
message(STATUS "no-motion trace equals base 176d0e1 (${n} lines)")
