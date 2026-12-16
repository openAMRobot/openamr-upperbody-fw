# SPDX-License-Identifier: MIT
# Copyright (c) 2026 OpenAMRobot (Botshare LTD)
#
# CTL-017 firmware image for the NUCLEO-G474RE (build-verified only).
#   firmware/ctl017/board/nucleo_g474re/fetch_hal.sh
#   cmake -S firmware/ctl017/board/nucleo_g474re -B build-g474 \
#         -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake
#   cmake --build build-g474
# Board profile (board_config.h), required:
#   -DCTL017_BOARD_PROFILE=monitor_fixture   no-motion monitor fixture, CI, NOT deployable
#   -DCTL017_BOARD_PROFILE=deploy -DCTL017_BOARD_DEFS="BOARD_CO_BASE_NODE=...;..."
#     every required value given (TODO(Evans)); a missing one stops the build.
cmake_minimum_required(VERSION 3.16)
project(ctl017_nucleo_g474re C ASM)

set(CMAKE_C_STANDARD 11)
set(REPO ${CMAKE_CURRENT_SOURCE_DIR}/../../../..)
set(FW ${REPO}/firmware/ctl017)
set(VENDOR ${CMAKE_CURRENT_SOURCE_DIR}/vendor CACHE PATH "Output of fetch_hal.sh")
set(CTL017_BOARD_DEFS "" CACHE STRING "Board configuration defines (board_config.h)")
set(CTL017_BOARD_PROFILE "" CACHE STRING "monitor_fixture or deploy (board_config.h)")
if(CTL017_BOARD_PROFILE STREQUAL "monitor_fixture")
  set(_profile_def BOARD_PROFILE_MONITOR_FIXTURE)
elseif(CTL017_BOARD_PROFILE STREQUAL "deploy")
  set(_profile_def BOARD_PROFILE_DEPLOY)
else()
  message(FATAL_ERROR "CTL017_BOARD_PROFILE must be monitor_fixture (CI, not deployable) or deploy")
endif()
set(HAL ${VENDOR}/stm32g4xx_hal_driver)
set(DEV ${VENDOR}/cmsis_device_g4)
set(CORE ${VENDOR}/cmsis_core)

if(NOT EXISTS ${HAL}/Inc/stm32g4xx_hal.h)
  message(FATAL_ERROR "ST HAL not found in ${VENDOR}: run fetch_hal.sh")
endif()

# HAL configuration: the ST template unchanged; HSE_VALUE is set below to
# the 24 MHz crystal X3 of the NUCLEO-G474RE (UM2505 Rev 7 section 7.5.1).
configure_file(${HAL}/Inc/stm32g4xx_hal_conf_template.h ${CMAKE_BINARY_DIR}/conf/stm32g4xx_hal_conf.h COPYONLY)

set(HAL_SRC)
foreach(m hal hal_cortex hal_rcc hal_rcc_ex hal_pwr hal_pwr_ex hal_gpio hal_fdcan hal_tim hal_tim_ex
          hal_adc hal_adc_ex hal_iwdg hal_flash hal_flash_ex hal_dma hal_exti ll_adc)
  list(APPEND HAL_SRC ${HAL}/Src/stm32g4xx_${m}.c)
endforeach()

add_library(st_hal STATIC ${HAL_SRC} ${DEV}/Source/Templates/system_stm32g4xx.c)
target_include_directories(st_hal PUBLIC ${CMAKE_BINARY_DIR}/conf ${HAL}/Inc ${DEV}/Include ${CORE}/Include)
target_compile_definitions(st_hal PUBLIC STM32G474xx USE_HAL_DRIVER HSE_VALUE=24000000UL)
target_compile_options(st_hal PRIVATE -O2 -w)

add_library(ctl017_fw STATIC
  ${FW}/canopen/src/co_node.c
  ${FW}/iface/src/lift_iface.c
  ${FW}/monitor/src/debounce.c
  ${FW}/monitor/src/lift_monitor.c
  ${FW}/outputs/src/aux_outputs.c
  ${FW}/app/src/ctl017_app.c
  ${FW}/app/src/ctl017_od.c
  ${FW}/app/src/lift_pdo.c
  ${FW}/app/src/lift_motion_none.c
  ${FW}/app/src/ctl017_node.c
  ${FW}/app/src/permit_transport.c
)
target_include_directories(ctl017_fw PUBLIC
  ${FW}/canopen/include ${FW}/iface/include ${FW}/monitor/include ${FW}/outputs/include ${FW}/app/include
  ${FW}/motion/include)
# Lane H draft motion image: -DCTL017_LIFT_MOTION=ON, needs the permit object
# (CTL017_PERMIT_OD=ON and CTL017_PERMIT_DEFS as in the host build). Never
# built on hardware in this work package (no arm-none-eabi-gcc on the runner).
option(CTL017_LIFT_MOTION "Lane H draft lift motion image" OFF)
option(CTL017_PERMIT_OD "Permit object" OFF)
set(CTL017_PERMIT_DEFS "" CACHE STRING "Permit contract parameters")
if(CTL017_LIFT_MOTION)
  if(NOT CTL017_PERMIT_OD)
    message(FATAL_ERROR "CTL017_LIFT_MOTION=ON needs CTL017_PERMIT_OD=ON")
  endif()
  target_sources(ctl017_fw PRIVATE ${FW}/motion/src/lift_motion_core.c)
  target_compile_definitions(ctl017_fw PUBLIC CTL017_LIFT_MOTION)
endif()
if(CTL017_PERMIT_OD)
  target_compile_definitions(ctl017_fw PUBLIC CTL017_PERMIT_OD ${CTL017_PERMIT_DEFS})
endif()
target_compile_options(ctl017_fw PRIVATE -Os -Wall -Wextra -Werror)

add_executable(ctl017.elf board_main.c syscalls.c ${DEV}/Source/Templates/gcc/startup_stm32g474xx.s)
target_include_directories(ctl017.elf PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(ctl017.elf PRIVATE ${_profile_def} ${CTL017_BOARD_DEFS})
target_compile_options(ctl017.elf PRIVATE $<$<COMPILE_LANGUAGE:C>:-Os -Wall -Wextra -Werror>)
target_link_libraries(ctl017.elf PRIVATE ctl017_fw st_hal)
target_link_options(ctl017.elf PRIVATE -T${CMAKE_CURRENT_SOURCE_DIR}/stm32g474re_flash.ld -Wl,-Map=ctl017.map)
add_custom_command(TARGET ctl017.elf POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O binary ctl017.elf ctl017.bin
  COMMAND ${CMAKE_SIZE} ctl017.elf)
