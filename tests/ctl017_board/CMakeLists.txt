# SPDX-License-Identifier: MIT
# Board level on the host (review items U21-1, U21-2, U21-5, U21-6):
# firmware/ctl017/board/nucleo_g474re/board_main.c against the fake HAL in
# fake_hal/. Host evidence only, not a hardware test.

set(_board_dir ${PROJECT_SOURCE_DIR}/firmware/ctl017/board/nucleo_g474re)

function(ctl017_board_test name)
  add_executable(${name} test_board_startup.c fake_hal/fake_hal.c ${_board_dir}/board_main.c)
  target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/fake_hal
                                             ${_board_dir} ${PROJECT_SOURCE_DIR}/tests/ctl017)
  target_link_libraries(${name} PRIVATE ctl017_app)
  if(CTL017_LIFT_MOTION)
    target_link_libraries(${name} PRIVATE ctl017_motion)
  endif()
  target_compile_definitions(${name} PRIVATE ${ARGN})
  # board_main.c's main() becomes board_main_entry() in this build.
  set_source_files_properties(${_board_dir}/board_main.c TARGET_DIRECTORY ${name}
                              PROPERTIES COMPILE_DEFINITIONS main=board_main_entry)
  add_test(NAME ${name} COMMAND ${name})
endfunction()

ctl017_board_test(test_board_fixture BOARD_PROFILE_MONITOR_FIXTURE)
ctl017_board_test(test_board_deploy BOARD_PROFILE_DEPLOY BOARD_TEST_DEPLOY_HEADER)
if(CTL017_LIFT_MOTION)
  # Review item 9: the lamp on each bridge pad must halt before GPIO setup.
  foreach(alias "inh_u|GPIOB,GPIO_PIN_10" "inh_v|GPIOB,GPIO_PIN_4" "in_u|GPIOA,GPIO_PIN_7" "in_v|GPIOB,GPIO_PIN_6")
    string(REPLACE "|" ";" parts "${alias}")
    list(GET parts 0 aname)
    list(GET parts 1 apin)
    ctl017_board_test(test_board_pin_alias_${aname} BOARD_PROFILE_DEPLOY BOARD_TEST_DEPLOY_HEADER
                      BOARD_TEST_PIN_ALIAS "BOARD_HEAD_LIGHT={${apin}}")
  endforeach()
endif()

# Negative configuration checks (U21-1, U21-5, U21-6): each must stop the
# preprocessor with the named #error. tools/check_board_config.sh runs the
# compiler on board_main.c with the given defines.
set(_chk ${PROJECT_SOURCE_DIR}/tools/check_board_config.sh)
foreach(case
    "no_profile|No board profile|"
    "both_profiles|exactly one board profile|BOARD_PROFILE_MONITOR_FIXTURE BOARD_PROFILE_DEPLOY"
    "deploy_empty|BOARD_CO_BASE_NODE|BOARD_PROFILE_DEPLOY"
    "deploy_missing_stops|BOARD_STOP0|BOARD_PROFILE_DEPLOY BOARD_CO_BASE_NODE=1 BOARD_CO_HB_MS=100 BOARD_CO_HBC_MS=300 BOARD_CO_INHIBIT_100US=100 BOARD_CO_EVENT_MS=100 BOARD_CO_RPDO1_MS=300 BOARD_CO_PRODUCT=1 BOARD_CO_REVISION=1"
    "hb_pin_defined|lane H|BOARD_PROFILE_MONITOR_FIXTURE BOARD_HB_IN_A={GPIOA,GPIO_PIN_8}"
    "supply_without_design|explicit divider design|BOARD_PROFILE_MONITOR_FIXTURE BOARD_SUPPLY_ADC_CHANNEL=ADC_CHANNEL_1 BOARD_SUPPLY_PIN={GPIOA,GPIO_PIN_0}"
    "supply_without_pin|needs BOARD_SUPPLY_PIN|BOARD_PROFILE_MONITOR_FIXTURE BOARD_SUPPLY_ADC_CHANNEL=ADC_CHANNEL_1"
    "design_without_ratio|BOARD_SUPPLY_DIV_RATIO_PPM and BOARD_SUPPLY_DIV_TOL_PPM are required|BOARD_PROFILE_MONITOR_FIXTURE BOARD_SUPPLY_DIVIDER_DESIGN=1"
    "shield_divider_5v12|not below 3.3 V|BOARD_PROFILE_MONITOR_FIXTURE BOARD_SUPPLY_DIVIDER_DESIGN=1 BOARD_SUPPLY_DIV_RATIO_PPM=175342 BOARD_SUPPLY_DIV_TOL_PPM=0"
    "divider_tolerance_pushes_over|not below 3.3 V|BOARD_PROFILE_MONITOR_FIXTURE BOARD_SUPPLY_DIVIDER_DESIGN=1 BOARD_SUPPLY_DIV_RATIO_PPM=112000 BOARD_SUPPLY_DIV_TOL_PPM=10000"
    "divider_ok|OK|BOARD_PROFILE_MONITOR_FIXTURE BOARD_SUPPLY_DIVIDER_DESIGN=1 BOARD_SUPPLY_DIV_RATIO_PPM=100000 BOARD_SUPPLY_DIV_TOL_PPM=10000"
    "fixture_ok|OK|BOARD_PROFILE_MONITOR_FIXTURE")
  string(REPLACE "|" ";" parts "${case}")
  list(GET parts 0 cname)
  list(GET parts 1 expect)
  list(GET parts 2 defs)
  separate_arguments(defs UNIX_COMMAND "${defs}") # one -D per define
  add_test(NAME board_config_${cname}
           COMMAND sh ${_chk} ${CMAKE_C_COMPILER} "${expect}" ${defs})
endforeach()
