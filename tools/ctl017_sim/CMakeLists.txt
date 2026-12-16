# SPDX-License-Identifier: MIT
# SocketCAN harness of the CTL-017 application layer (Linux only) and the
# vcan pytest. Without lane H: no motion module, inputs from stdin. With
# CTL017_LIFT_MOTION: motion core and the plant model (sim_plant.c).
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  add_executable(ctl017_sim ctl017_sim.c)
  target_compile_definitions(ctl017_sim PRIVATE _DEFAULT_SOURCE)
  if(CTL017_LIFT_MOTION)
    # Lane H build: motion core plus the kinematic plant (test hook, from #15).
    target_sources(ctl017_sim PRIVATE sim_plant.c)
    target_link_libraries(ctl017_sim PRIVATE ctl017_motion)
  else()
    target_link_libraries(ctl017_sim PRIVATE ctl017_app)
  endif()

  find_package(Python3 COMPONENTS Interpreter)
  if(Python3_FOUND AND NOT CTL017_PERMIT_OD)
    # Reported as SKIPPED (exit 77) when no vcan interface, python-can or
    # pytest is available (see tools/ctl017_sim/setup_vcan.sh).
    add_test(NAME vcan_pytest
      COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tests/ctl017_vcan/run_vcan_tests.py)
    set_tests_properties(vcan_pytest PROPERTIES
      SKIP_RETURN_CODE 77
      ENVIRONMENT "CTL017_SIM=$<TARGET_FILE:ctl017_sim>")
  endif()
  if(Python3_FOUND AND CTL017_LIFT_MOTION)
    # Lane H motion over vcan with the plant. The permit COB-ID is passed
    # in from the build so the test uses the same TODO(Evans) test value.
    add_test(NAME vcan_motion_pytest
      COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tests/ctl017_vcan/run_vcan_tests.py motion)
    set(_cob "")
    foreach(_d ${CTL017_PERMIT_DEFS})
      if(_d MATCHES "^CTL017_PERMIT_COB_ID=(.*)$")
        set(_cob "${CMAKE_MATCH_1}")
      endif()
    endforeach()
    set_tests_properties(vcan_motion_pytest PROPERTIES
      SKIP_RETURN_CODE 77
      ENVIRONMENT "CTL017_SIM=$<TARGET_FILE:ctl017_sim>;CTL017_PERMIT_COB_ID=${_cob}")
  endif()
endif()
