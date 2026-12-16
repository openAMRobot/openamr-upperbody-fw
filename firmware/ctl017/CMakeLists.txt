# SPDX-License-Identifier: MIT
# Portable CTL-017 layers: no HAL, no registers, no allocation. They build
# for the host and, as object libraries, for the Cortex-M4 of the G474RE.

set(CTL017_FW_DIR ${CMAKE_CURRENT_SOURCE_DIR} CACHE INTERNAL "")
set(CTL017_IFACE_SRC ${CMAKE_CURRENT_SOURCE_DIR}/iface/src/lift_iface.c CACHE INTERNAL "")
set(CTL017_CANOPEN_SRC ${CMAKE_CURRENT_SOURCE_DIR}/canopen/src/co_node.c CACHE INTERNAL "")
set(CTL017_APP_SRC
  ${CMAKE_CURRENT_SOURCE_DIR}/app/src/ctl017_app.c
  ${CMAKE_CURRENT_SOURCE_DIR}/app/src/ctl017_od.c
  ${CMAKE_CURRENT_SOURCE_DIR}/app/src/lift_pdo.c
  ${CMAKE_CURRENT_SOURCE_DIR}/app/src/lift_motion_none.c
  ${CMAKE_CURRENT_SOURCE_DIR}/app/src/ctl017_node.c
  ${CMAKE_CURRENT_SOURCE_DIR}/app/src/permit_transport.c
  CACHE INTERNAL "")
set(CTL017_MOTION_SRC ${CMAKE_CURRENT_SOURCE_DIR}/motion/src/lift_motion_core.c CACHE INTERNAL "")
set(CTL017_MONITOR_SRC
  ${CMAKE_CURRENT_SOURCE_DIR}/monitor/src/debounce.c
  ${CMAKE_CURRENT_SOURCE_DIR}/monitor/src/lift_monitor.c
  CACHE INTERNAL "")
set(CTL017_OUTPUTS_SRC ${CMAKE_CURRENT_SOURCE_DIR}/outputs/src/aux_outputs.c CACHE INTERNAL "")

if(CMAKE_CROSSCOMPILING)
  set(_kind OBJECT)
else()
  set(_kind STATIC)
endif()

add_library(ctl017_iface ${_kind} ${CTL017_IFACE_SRC})
target_include_directories(ctl017_iface PUBLIC iface/include)

add_library(ctl017_canopen ${_kind} ${CTL017_CANOPEN_SRC})
target_include_directories(ctl017_canopen PUBLIC canopen/include)

add_library(ctl017_monitor ${_kind} ${CTL017_MONITOR_SRC})
target_include_directories(ctl017_monitor PUBLIC monitor/include)
target_link_libraries(ctl017_monitor PUBLIC ctl017_iface)

add_library(ctl017_outputs ${_kind} ${CTL017_OUTPUTS_SRC})
target_include_directories(ctl017_outputs PUBLIC outputs/include)
target_link_libraries(ctl017_outputs PUBLIC ctl017_iface)

add_library(ctl017_app ${_kind} ${CTL017_APP_SRC})
target_include_directories(ctl017_app PUBLIC app/include)
target_link_libraries(ctl017_app PUBLIC ctl017_canopen ctl017_iface ctl017_monitor ctl017_outputs)

if(CTL017_PERMIT_OD)
  if(CTL017_PERMIT_DEFS STREQUAL "")
    message(FATAL_ERROR "CTL017_PERMIT_OD=ON needs CTL017_PERMIT_DEFS (TODO(Evans), see docs/ctl017_permit_contract.md)")
  endif()
  target_compile_definitions(ctl017_app PUBLIC CTL017_PERMIT_OD ${CTL017_PERMIT_DEFS})
  # ctl017_iface is an OBJECT library on the M4: PUBLIC defines do not
  # reach its users, so every library that includes lift_iface.h gets it.
  target_compile_definitions(ctl017_iface PUBLIC CTL017_PERMIT_OD)
  target_compile_definitions(ctl017_monitor PUBLIC CTL017_PERMIT_OD)
  target_compile_definitions(ctl017_outputs PUBLIC CTL017_PERMIT_OD)
endif()

# Lift motion core (lane H draft, docs/safety/lift-motion.md). Always built
# on the host so its tests run; linked into an image only with
# CTL017_LIFT_MOTION=ON, which also needs the permit object.
add_library(ctl017_motion ${_kind} ${CTL017_MOTION_SRC})
target_include_directories(ctl017_motion PUBLIC motion/include)
target_link_libraries(ctl017_motion PUBLIC ctl017_app)

if(CTL017_LIFT_MOTION)
  if(NOT CTL017_PERMIT_OD)
    message(FATAL_ERROR "CTL017_LIFT_MOTION=ON needs CTL017_PERMIT_OD=ON: the permit gate cannot be switched off")
  endif()
  foreach(_t ctl017_iface ctl017_monitor ctl017_outputs ctl017_app ctl017_motion)
    target_compile_definitions(${_t} PUBLIC CTL017_LIFT_MOTION)
  endforeach()
endif()
