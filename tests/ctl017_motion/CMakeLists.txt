# SPDX-License-Identifier: MIT
# Lane H draft: lift motion core, permit transport and clock tests (host).
function(ctl017_motion_test name)
  add_executable(${name} ${name}.c)
  target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_SOURCE_DIR}/tests/ctl017)
  target_link_libraries(${name} PRIVATE ctl017_motion)
  add_test(NAME ${name} COMMAND ${name})
endfunction()

ctl017_motion_test(test_motion_core)
ctl017_motion_test(test_permit_transport)

# End-to-end on the frame level: only in the lane H build.
if(CTL017_LIFT_MOTION)
  ctl017_motion_test(test_motion_node)
endif()

add_executable(test_board_iwdg test_board_iwdg.c)
target_include_directories(test_board_iwdg PRIVATE ${CMAKE_SOURCE_DIR}/tests/ctl017
                                                   ${CMAKE_SOURCE_DIR}/firmware/ctl017/board/nucleo_g474re)
add_test(NAME test_board_iwdg COMMAND test_board_iwdg)
