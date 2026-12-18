# SPDX-License-Identifier: MIT
# Host unit tests for the CTL-017 CANopen and application layers (ctest).
# The lift is replaced by the test double in lift_double.c (never moves).

add_library(ctl017_lift_double STATIC lift_double.c)
target_include_directories(ctl017_lift_double PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(ctl017_lift_double PUBLIC ctl017_iface)

function(ctl017_test name)
  add_executable(${name} ${name}.c)
  target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_link_libraries(${name} PRIVATE ctl017_app ctl017_lift_double)
  add_test(NAME ${name} COMMAND ${name})
endfunction()

ctl017_test(test_canopen)
ctl017_test(test_co_robust)
if(CTL017_PERMIT_OD)
  ctl017_test(test_permit)
endif()

ctl017_test(test_monitor)
ctl017_test(test_aux_outputs)
ctl017_test(test_node)

# No-motion equivalence (brief v3 Tests): with every lane H option off the
# node must behave exactly like the base branch 176d0e1. equiv_trace.c drives
# a fixed scenario through the base public API; its output hash was taken
# from the base sources (golden/no_motion_176d0e1.sha256).
if(NOT CTL017_PERMIT_OD AND NOT CTL017_LIFT_MOTION)
  add_executable(equiv_trace equiv_trace.c)
  target_link_libraries(equiv_trace PRIVATE ctl017_app)
  add_test(NAME test_no_motion_equiv
    COMMAND ${CMAKE_COMMAND} -DEXE=$<TARGET_FILE:equiv_trace> -DOUT=${CMAKE_CURRENT_BINARY_DIR}/no_motion.trace
            -DGOLDEN=${CMAKE_CURRENT_SOURCE_DIR}/golden/no_motion_176d0e1.sha256
            -P ${CMAKE_CURRENT_SOURCE_DIR}/check_trace.cmake)
endif()

# Review item 1: the spec's opcode table, the OD description and the EDS
# must match lift_iface.h.
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  add_test(NAME test_spec_opcodes
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/check_spec_opcodes.py)
endif()
