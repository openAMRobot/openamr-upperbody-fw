# SPDX-License-Identifier: MIT
# Lane H draft: lift motion core, permit transport and clock tests (host).
function(ctl017_motion_test name)
  add_executable(${name} ${name}.c)
  target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_SOURCE_DIR}/tests/ctl017)
  target_link_libraries(${name} PRIVATE ctl017_motion)
  add_test(NAME ${name} COMMAND ${name})
endfunction()

ctl017_motion_test(test_motion_core)
