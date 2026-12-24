# SPDX-License-Identifier: MIT
# CTL-017 image for NUCLEO-G491RE or NUCLEO-G474RE, one image per board. CMSIS only (no HAL); run
# fetch_cmsis.sh first.
#   cmake -S boards/stm32/nucleo_g491re -B build/g491re -DCTL017_BOARD=g491re -DCMAKE_TOOLCHAIN_FILE=$PWD/boards/stm32/nucleo_g491re/cmake/arm-none-eabi.cmake
#   cmake -S boards/stm32/nucleo_g491re -B build/g474re -DCTL017_BOARD=g474re -DCMAKE_TOOLCHAIN_FILE=...
# Output ctl017-<board>.{elf,hex,bin,map}. Each image halts with the bridge off on the other device
# (App/board_id.h).
cmake_minimum_required(VERSION 3.16)
project(ctl017 LANGUAGES C ASM)

set(CTL017_BOARD "g491re" CACHE STRING "Target board: g491re (NUCLEO-G491RE) or g474re (NUCLEO-G474RE)")
set_property(CACHE CTL017_BOARD PROPERTY STRINGS g491re g474re)
if(CTL017_BOARD STREQUAL "g491re")
    set(DEVICE STM32G491xx)
elseif(CTL017_BOARD STREQUAL "g474re")
    set(DEVICE STM32G474xx)
else()
    message(FATAL_ERROR "CTL017_BOARD=${CTL017_BOARD}: use g491re or g474re")
endif()
string(TOLOWER "${DEVICE}" DEVICE_FILE)
set(IMAGE ctl017-${CTL017_BOARD})

set(OAMR_LIFT_END_STOP "internal_cutoff" CACHE STRING "End-stop variant (build profile)")
if(NOT OAMR_LIFT_END_STOP STREQUAL "internal_cutoff")
    message(FATAL_ERROR "OAMR_LIFT_END_STOP=${OAMR_LIFT_END_STOP}: only internal_cutoff is implemented (ref_sensor is reserved)")
endif()

set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../..")
set(FW "${REPO_ROOT}/firmware")
set(VENDOR "${CMAKE_CURRENT_SOURCE_DIR}/vendor" CACHE PATH "Output of fetch_cmsis.sh")
if(NOT EXISTS "${VENDOR}/cmsis_device_g4/Include/${DEVICE_FILE}.h")
    message(FATAL_ERROR "CMSIS not found in ${VENDOR}: run fetch_cmsis.sh")
endif()

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CPU -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)

add_executable(${IMAGE}.elf
    App/main.c App/board_early.c App/board_clock.c App/board_bridge.c App/board_hall.c App/board_adc.c
    App/board_can.c App/board_iwdg.c
    ${FW}/lift_core/src/lift_core.c ${FW}/lift_core/src/lift_config.c ${FW}/lift_core/src/lift_duty.c
    ${FW}/lift_node/src/lift_node.c ${FW}/lift_node/src/lift_permit_rx.c
    ${FW}/lift_hw/ifx007t/src/ifx007t.c ${FW}/lift_hw/hall2/src/hall2.c ${FW}/lift_hw/internal_cutoff/src/internal_cutoff.c
    ${FW}/timebase/src/tick_clock.c ${FW}/transport/src/can_tx_tracker.c
    ${VENDOR}/cmsis_device_g4/Source/Templates/gcc/startup_${DEVICE_FILE}.s)
target_include_directories(${IMAGE}.elf PRIVATE App Config
    ${FW}/lift_core/include ${FW}/lift_hw/include ${FW}/lift_node/include
    ${FW}/lift_hw/ifx007t/include ${FW}/lift_hw/hall2/include ${FW}/lift_hw/internal_cutoff/include
    ${FW}/timebase/include ${FW}/transport/include
    ${VENDOR}/cmsis_device_g4/Include ${VENDOR}/cmsis_core/Include)
target_compile_definitions(${IMAGE}.elf PRIVATE ${DEVICE} OAMR_LIFT_END_STOP_INTERNAL_CUTOFF)
target_compile_options(${IMAGE}.elf PRIVATE ${CPU} -Os -g -ffunction-sections -fdata-sections
    $<$<COMPILE_LANGUAGE:C>:-Wall -Wextra -Werror -Wshadow -Wstrict-prototypes>)
target_link_options(${IMAGE}.elf PRIVATE ${CPU} -L${CMAKE_CURRENT_SOURCE_DIR}
    -T${CMAKE_CURRENT_SOURCE_DIR}/stm32${CTL017_BOARD}_flash.ld
    -nostartfiles -Wl,--gc-sections -Wl,-Map=${IMAGE}.map --specs=nano.specs --specs=nosys.specs)

add_custom_command(TARGET ${IMAGE}.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex ${IMAGE}.elf ${IMAGE}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary ${IMAGE}.elf ${IMAGE}.bin
    COMMAND ${CMAKE_SIZE} ${IMAGE}.elf)
