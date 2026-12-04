# CTL-017 lift node for rc.2: monitor, outputs, motion slot

Status: built and tested on the host. The vcan suite needs a `vcan0` interface. Where none existed, the vcan result is NOT RUN, not PASS (the 4 Dec 2026 run had one; see the PR body). The G474 image is cross-built, and its start-up path runs on the host against a fake HAL. Never run on hardware. Owner and approver: Evans.

Scope: **no lift motion.** This image has no half-bridge pins, PWM, INH output, homing, move state machine, permit or watchdog. `lift_motion_none.c` answers motion commands "not available" and accepts STOP as a no-op. `hbridge_apply()` drives nothing. Nothing here was exercised on hardware. Lift motion, permit, stopping behaviour and the watchdog are lane H, human-owned (Evans).

This document covers what the CTL-017 lift node does in rc.2 without lift motion, which parameters it needs, which hardware facts are still open, and what lane H (PR 4) adds for motion. The wire protocol is in `ctl017_object_dictionary.md`.

## 1. What the node does in rc.2

| Part | Code | What it does |
|---|---|---|
| CANopen | `firmware/ctl017/canopen`, `app/ctl017_app.c`, `app/ctl017_od.c` | NMT, heartbeat producer and consumer, SDO, TPDO1/2, RPDO1/2/3, EMCY, the object dictionary (from #17, unchanged except the objects below) |
| Node | `app/ctl017_node.c` | ties everything together each 1 ms tick; command rules that do not need motion; status assembly |
| Monitor | `monitor/lift_monitor.c`, `monitor/debounce.c` | debounced inputs, Hall count, position, velocity, cross-check faults, current and supply plausibility |
| Outputs | `outputs/aux_outputs.c` | head light bar and Getac enable |
| Motion slot | `app/lift_motion.h`, `app/lift_motion_none.c` | interface PR 4 fills; until then "no motion" |
| Board port | `board/nucleo_g474re` | clocks, FDCAN1, bus-off recovery, TIM5 Hall counter, ADC1, GPIO, 1 kHz tick. No half-bridge pins, PWM, INH, homing or watchdog (lane H) |

### 1.1 Commands without motion

| Command | Result in rc.2 |
|---|---|
| STOP | 0, always. Nothing drives. |
| MOVE_TO_STOP, stop_id > 2 | 1 |
| MOVE_TO_STOP, valid stop_id | 13 (motion not available) |
| START_HOMING | 13 |
| CLEAR_FAULT | 0 without a fault (D9); otherwise clears every monitor fault whose condition is gone, 7 if any remain |
| unknown op | 9 |
| same seq, other content | 10, nothing else changes |
| same seq, same content | keep-alive, the previous result is kept |

Code 13 is a proposal (TODO(Evans) with D11). A received move is never silently ignored: TPDO1 echoes the seq and 13.

### 1.2 Position

- The Hall count comes from TIM5 (32 bits, extended in software, wrap-safe). Direction from `hall_direction`, edges from `hall_edge_mode`.
- The position is valid only when all of these hold: the Hall configuration is complete (edge mode, direction, nm per count, jump limit, three increasing stop positions), the Hall supply is reported good, no monitor fault is latched, and a reference mark has been taken.
- Reference marks: see the reference contract in 1.2.1. A stop sensor that is already active at start-up is not a reference.
- With a reference, each later qualifying stop edge is a cross-check: if the position differs from the mark by more than `xcheck_tol_um`, F02 is raised and the position becomes invalid. Within tolerance, the reference is renewed only when `rereference_on_sensor` = 1. A non-qualifying edge is neither a cross-check nor a new reference; it is counted for diagnostics only.
- A change of the Hall scale, direction or edge mode drops the reference.
- `at_stop`: position valid, not moving, the stop sensor active and within `stop_tol_um` of the stop.
- Velocity: Hall count over 100 ms, in 0.1 mm/s; 0 without a complete config. `moving` = a Hall change within `standstill_quiet_ms` (100 ms if unset).

### 1.2.1 Reference contract (answers review item U21-3)

1. A reference needs a directional edge with Hall movement. A debounced activation edge of stop sensor k is a reference mark only if, at that edge, the Hall count has moved at least `CTL017_REF_MIN_RUN_COUNTS` (3) counts in one direction since the last reversal, and the last count change is within the standstill window (`standstill_quiet_ms`, 100 ms if unset). The mark is `stop_pos_um[k]` plus `sensor_edge_offset_up_um` or `_down_um` for that direction.
2. A stationary transition is never a reference. A sensor that changes while the Hall count stands still, a sensor already active at start-up, and a chattering contact (including chatter together with single-count Hall dither) create no reference and no cross-check. A wiring or contact change is never motion evidence.
3. Every position-invalidating fault clears the reference: F01, F02 (count jump, impossible stop sequence, cross-check failure), F05 and F09. Clearing the fault (CLEAR_FAULT) never restores the old reference; the position stays invalid until a new qualifying mark (rule 1).
4. The same holds without a fault for a Hall supply loss at standstill and for a change of the Hall scale, direction or edge mode.
5. `CTL017_REF_MIN_RUN_COUNTS` is a firmware design value that rejects single-count dither. TODO(Evans): confirm it against the DOLD Hall resolution and the sensor debounce time.

Tests: `tests/ctl017/test_monitor.c` (`test_stationary_edge_no_reference`, `test_stationary_chatter_no_reference`, `test_static_sensor_at_start_no_reference`, `test_f09_clear_needs_fresh_mark`, `test_f01_clear_needs_fresh_mark`, `test_f05_clear_needs_fresh_mark`, `test_f02_paths_need_fresh_mark`, `test_supply_loss_and_config_change_need_fresh_mark`), `tests/ctl017/test_node.c` (`test_stationary_edge_no_position_on_the_wire`) and the vcan test `test_stationary_edge_no_reference`.

In practice the lift gets its reference when it is moved onto a stop sensor. In rc.2 the node does not move the lift, so the position stays invalid unless the lift is moved by other means; homing is lane H.

### 1.3 Faults raised by the monitor

| Fault | Condition | Clear |
|---|---|---|
| F09 | two or more stop sensors active (debounced) | when fewer than two are active |
| F02 | stop sequence impossible (a sensor skipped, or a sensor that contradicts the Hall direction), Hall count jump above `hall_jump_max_counts` in one tick, or cross-check failure | always clearable (it is an event); the position stays invalid until the next qualifying reference mark |
| F01 | both end switches active (only when `end_switches_wired`) | when not both are active |
| F05 | Hall supply lost while the Hall count changes or the motion module drives | when the supply is good |

Each fault drops the position and the reference; clearing it never restores them (1.2.1). A Hall supply loss at standstill drops the position without a fault. The last cause of F02 is in `0x2300:04` (bits 8 to 10); counters are in `0x2300:06..08`. The EMCY and error-register behaviour is the one of #17 (`0xFF0n`, bit 7).

### 1.4 Current and supply

- Current: PC1 (ADC1_IN7) voltage, converted with VDDA measured from VREFINT. `motor_current_ma = (mV - isense_offset_mv) x isense_ma_per_v / 1000`. Above `isense_max_ma` or at the ADC rail the value is 0xFFFF and a diagnostic flag is set. Without scale parameters it is 0xFFFF.
- Supply: no analog supply channel is assigned on the G474 (section 3). The code supports one, configured as in section 2.1 (pin mV x `supply_divider_x1000` / 1000, plausible between `supply_min_mv` and `supply_max_mv`, motor power present at or above `supply_present_mv`). A digital motor supply comparator (`BOARD_MOTOR_SENSE`) takes precedence when assigned.

### 1.5 Head light and Getac (NOT SAFETY FUNCTIONS)

The head light bar (low-side switch, dim by PWM) and the Getac ZX80 power enable are comfort and convenience outputs. Neither protects a person and no safety function may rely on them.

| Situation | Light | Getac |
|---|---|---|
| boot | off | on |
| link up, request received | as requested (on only with on = 1 and dim > 0) | as requested |
| CAN loss (heartbeat consumer not ACTIVE, or bus-off) | off | on |
| link back | stays at the defaults until a new request arrives | |

Requests come from RPDO2 (0x310) or an SDO write of 0x2011; out-of-range values are refused by the application layer. The actual state is in TPDO2 byte 7 bits 1 and 2.

### 1.6 Bus-off

The board port reads FDCAN1 PSR.BO each tick. On bus-off it waits 100 ms (TODO(Evans)), clears CCCR.INIT and lets the controller rejoin after 128 x 11 recessive bits. While bus-off the node reports CAN loss (outputs to defaults) and stops queueing frames. Bus-off events are counted in `0x2300:09`.

## 2. Parameters

All monitor values are volatile, written by SDO in PRE-OPERATIONAL, and 0 = not set. There are no defaults: every DOLD-dependent value is TODO(Evans). With values missing the node runs, reports `0x2300:04` flags and never shows a valid position.

| Object | Name | Meaning | Unit |
|---|---|---|---|
| 0x2100:01..03 | stop_pos_um | L1000, L1175, L1350 above the lower end; strictly increasing | um |
| 0x2101:01 | hall_nm_per_count | Hall scale (DOLD data) | nm/count |
| 0x2101:03 | stop_tol_um | at-stop tolerance | um |
| 0x2101:04 | xcheck_tol_um | cross-check tolerance at a reference mark | um |
| 0x2101:05, 06 | sensor_edge_offset_up/down_um | position of the debounced edge relative to the stop, per direction | um |
| 0x2101:26 | sensor_debounce_ms | debounce of every digital input; 0 = inputs never settle | ms |
| 0x2101:27 | standstill_quiet_ms | no Hall change for this long = standstill | ms |
| 0x2101:32 | rereference_on_sensor | renew the reference at each mark within tolerance | 0/1 |
| 0x2101:29 | end_switches_wired | end switches are fitted | 0/1 |
| 0x2102:01 | hall_edge_mode | 1 = x1, 2 = x2, 4 = x4 (TIM5 encoder mode) | |
| 0x2102:02 | hall_direction | 1 = count increases going up, 2 = decreases | |
| 0x2102:03 | hall_jump_max_counts | most counts plausible in one 1 ms tick | counts |
| 0x2102:04 | isense_ma_per_v | current sense scale | mA/V |
| 0x2102:05 | isense_offset_mv | PC1 voltage at zero current | mV |
| 0x2102:06 | isense_max_ma | plausibility limit | mA |
| 0x2102:07 | supply_divider_x1000 | supply mV per pin mV, x1000 | |
| 0x2102:08, 09 | supply_min_mv, supply_max_mv | plausible supply range | mV |
| 0x2102:10 | supply_present_mv | motor power present threshold | mV |

The full 0x2101 table is generated in `ctl017_object_dictionary.md` section 10.

Overlap, decision for Evans: `0x2101:02 hall_count_up_positive` (from #17) is a BOOLEAN whose 0 also means "down positive", so it cannot say "not set". The monitor uses `0x2102:02 hall_direction` instead (0 = not set) and ignores 0x2101:02. Keep one: either drop 0x2101:02 in PR 4, or give it an unset state and drop 0x2102:02.

Diagnostics `0x2300:04` (flags): bit 0 Hall config incomplete, 1 current implausible, 2 current at the rail, 3 supply implausible, 4 supply at the rail, 5 inputs not settled, 6 analog config incomplete, 7 Hall supply pin not assigned, 8 last F02 from the stop sequence, 9 from a Hall jump, 10 from the cross-check. `0x2300:05` supply mV, `:06` Hall jumps, `:07` sequence errors, `:08` cross-check errors, `:09` bus-off events.

### 2.1 Board configuration (answers review items U21-1, U21-5, U21-6)

Every value of the G474 image that the board does not fix is in `firmware/ctl017/board/nucleo_g474re/board_config.h`. There are no silent defaults. One profile is required: CMake `-DCTL017_BOARD_PROFILE=...`. Without it, configuration stops.

| Profile | Use | Values |
|---|---|---|
| `monitor_fixture` | no-motion monitor fixture for development and CI. **Not deployable.** | Named `BOARD_FIXTURE_*` constants. CANopen values are the proposals of `ctl017_object_dictionary.md`: base node 0x01, heartbeat 100 ms, consumer 300 ms, inhibit 10 ms, event 100 ms, RPDO1 timer 300 ms. Product code 0xF1C70017 and revision 1 are fixture markers. All sensor and output pins are unassigned. No analog supply channel. |
| `deploy` | a real board | Every `BOARD_CO_*`, stop sensor, end switch, Hall supply, motor sense, E-stop NO, spare, head light, Getac, light PWM and Hall input value must be given with `-DCTL017_BOARD_DEFS="...;..."`. A missing value stops the build with `#error` naming it. All values are TODO(Evans). An unwired optional pin is written explicitly as `BOARD_PIN_NONE`. |

Fixed, checked at compile time: node ID 0x10 and 500 kbit/s (P-03 item 29, D-11). Defining a half-bridge pin (`BOARD_HB_*`) stops the build: those pins belong to lane H.

Optional analog supply channel. Two separate things are needed:
1. The software channel. `BOARD_SUPPLY_ADC_CHANNEL` and `BOARD_SUPPLY_PIN` (its GPIO) are set together. `HAL_ADC_MspInit` configures that GPIO as analog with no pull. A channel without its pin stops the build.
2. The divider design. `BOARD_SUPPLY_DIVIDER_DESIGN`, `BOARD_SUPPLY_DIV_RATIO_PPM` (nominal Vpin/Vpack) and `BOARD_SUPPLY_DIV_TOL_PPM` (worst-case ratio error). There is no default. The build checks `29.2 V x ratio x (1 + tol) < 3.3 V`. The 3.3 V limit is nominal VDDA. It is also below the 3.6 V operating limit (DS12288 Rev 6 Table 20) and the 4.0 V absolute maximum (Table 14). The shield's ratio (about 5.12 V at 29.2 V) is rejected by the check, and so is a ratio whose tolerance pushes it over. A channel without a design stops the build.

Tests: `tests/ctl017_board/` builds the real `board_main.c` against a fake HAL and runs `main()`, twice. `test_board_fixture` uses the fixture profile. `test_board_deploy` uses the deploy profile with the test-only values of `board_test_deploy.h`, which are not assignments. The scenarios cover start-up order, reaching the monitor loop, the TIM5 first init and re-init (U21-2), the CAN status and command exchange, NMT reset, the aux outputs, the analog channel pin, and a position after a Hall-moved mark but not after a stationary edge. The `board_config_*` ctest cases compile `board_main.c` with missing or bad values and expect the named `#error`. This is host evidence only. It is not a hardware test.

## 3. Hardware facts

Checked:

| Fact | Source |
|---|---|
| FDCAN1 RX PA11, TX PA12, AF9 | ST open pin data (commit 45c04599, GPIO-STM32G47x_gpio_v1_0_Modes.xml) |
| TIM5_CH1 PB2 AF2, TIM5_CH2 PC12 AF1 | same |
| PC1 = ADC1_IN7 / ADC2_IN7, TT_a pin | DS12288 Rev 6 p.59 |
| PC1 is Arduino A4 through SB35 on the Nucleo | UM2505 Rev 7 |
| A0 PA0, A1 PA1, A2 PA4, A3 PB0, all TT_a | UM2505 Rev 7, DS12288 Rev 6 |
| TT_xx pins: 4.0 V absolute maximum, VDD + 0.3 V in operation | DS12288 Rev 6 Table 14 (p.82), Table 20 (p.84) |
| HSE 24 MHz crystal X3 on the Nucleo | UM2505 Rev 7 |
| Base controller FDCAN3 at 500 kbit/s (48 MHz / 6, 16 tq) | platform-fw OpenAMRobot.ioc |

**Analog input limit.** On the IFX007T shield, A0 to A3 carry divided voltages that reach about 5.12 V at a 29.2 V pack. That is 1.1 V above the 4.0 V absolute maximum and 1.5 V above the 3.6 V operating limit of those pins. This figure is a calculation from the shield documentation, not a measurement. Do not power the Nucleo on that shield from the 29.2 V pack until the electrical correction (changed dividers or cut pins) has been reviewed. Firmware cannot protect the pins: no build setting changes the voltage on the pin. The image assigns no analog supply channel. A configured one needs an explicit divider design that passes the check in section 2.1.

Open (TODO(Evans)): stop sensor, end switch, Hall supply, motor supply comparator, E-stop spare NO, spare input pins and levels; head light and Getac pins, polarity, PWM period; DOLD Hall output type, pull-ups, input filter, counts per mm, edge mode, direction; current sense scale and offset of the shield; a supply measurement within limits; bus-off recovery pause; whether CAN may run on HSI16 if the HSE fails; reset cause encoding.

Lane H (human-owned, not in this image): IFX007T IN and INH pins, PWM, homing motion, the independent watchdog and its timeout.

## 4. What lane H (PR 4) adds for motion

PR 4 adds one implementation of `ctl017_motion_ops_t` (`firmware/ctl017/app/include/ctl017/lift_motion.h`) and passes it to `ctl017_node_init()`. Nothing else in the node changes.

### 4.1 Interface

| Call | When | Contract |
|---|---|---|
| `reset(ctx, now)` | node init | start state: INIT/UNHOMED, drive off |
| `command(ctx, op, stop_id, in)` | a new seq that passed the node checks (op known; stop_id valid for MOVE_TO_STOP) | returns the cmd_result; for STOP the result is ignored (always 0) and the module must stop |
| `keepalive(ctx, in)` | same seq, same content | refresh the command deadline (RPDO1 timer) |
| `clear_faults(ctx, in)` | CLEAR_FAULT when no move is in progress | clear motion faults whose condition is gone; return those that remain |
| `step(ctx, in, out)` | every 1 ms tick, after the monitor | fill `ctl017_motion_out_t` |

Inputs (`ctl017_motion_in_t`): the monitor view (position, validity, stop sensors, end switches, velocity, moving, current, motor power, faults), the parameters, the raw rx records (permit record from RPDO3, link state, command), `link_ok` and the time.

Outputs (`ctl017_motion_out_t`): `state` (CTL017_STATE_*), `target_stop_id`, motion faults (F03, F04, F06, F07, F08), `homed`, `recovery_required`, `busy`, `async_result` (to change cmd_result after acceptance, e.g. a move that ends in a fault), and `drive` (enable, dir, duty_permille, brake). The node sets the monitor's `driving` flag from `drive.enable`, so F05 is raised when the Hall supply is lost while driving. The board port drives INH/IN only from `drive`; PR 4 adds the PWM in `hbridge_apply()`.

### 4.2 Lane H list

1. Move state machine (MOVE_TO_STOP, homing as in section 6 of the object dictionary document, STOP, stop mode brake/coast).
2. Command checks in the documented order: 3, 5, 12, 6, 2, already at the stop, 11, 4; homing 3, 5, 12, 8, 11, 4.
3. Drive gate and the permit check (RPDO3, `ctl017_permit_contract.md`).
4. F07 supervision (heartbeat and RPDO1 deadline), F03/F04 (motion timeouts, end switch hit), F06 (overcurrent from `motor_current_ma`), F08.
5. PWM on the IFX007T IN pins and the INH sequencing in the board port; the IN/INH pin assignment.
6. Lift parameters for motion in 0x2101 (duties, ramps, timeouts).

### 4.3 Test vectors PR 4 must pass

Through the node (`tests/ctl017/test_node.c` shows the harness; the same inputs through `tools/ctl017_sim` on vcan):

| Given | Command | Expected |
|---|---|---|
| no stop sensor, unreferenced | MOVE_TO_STOP 1 | 6, drive off |
| reference at L1000, motor power present, heartbeat active | MOVE_TO_STOP 2 | 0, drive up; at L1350 edge within xcheck tolerance: stop, at_stop, state IDLE |
| at L1175 | MOVE_TO_STOP 1 | 0, no motion, at_stop stays |
| heartbeat timed out | MOVE_TO_STOP 0 | 12 |
| motor power absent | MOVE_TO_STOP 0 | 11 |
| F09 latched | MOVE_TO_STOP 0 | 3 |
| moving up | STOP | 0, drive off within one tick |
| moving up, Hall supply lost | none | F05, drive off, position invalid |
| moving up, Hall jump | none | F02, drive off |
| moving up, a stop sensor skipped | none | F02, drive off |
| moving | CLEAR_FAULT | 5 |
| moving | same seq, other stop | 10, motion unchanged |
| moving, RPDO1 deadline passed | none | F07, drive off |
| START_HOMING, one stop sensor active | | 0, reference without motion |
| START_HOMING, two stop sensors | | 8 |

## 5. Tests

| Suite | What |
|---|---|
| `tests/ctl017/test_monitor.c` | debounce, reference contract (1.2.1: no start-up or stationary reference, fresh mark after every invalidation), edge reference with offsets, cross-check, re-reference, F09, F01, F05, stop sequence (skip and wrong direction), Hall jump, Hall noise, counter wrap 16/32 bit, direction, config change, analog plausibility, parameter rules, analog pin limits, 50 000 random steps |
| `tests/ctl017/test_aux_outputs.c` | boot states, requests, CAN loss and fresh request |
| `tests/ctl017/test_node.c` | status on the wire, 13 for moves, 1, 9, 10, keep-alive, short RPDO, position on TPDO1/2, EMCY and CLEAR_FAULT, aux over CAN and heartbeat loss, bus-off, 0x2102 SDO rules, reset, 20 000 random frames |
| `tests/ctl017_board/test_board_startup.c` | real `board_main.c` against a fake HAL, fixture and deploy profiles: start-up order, monitor loop, TIM5 first init and re-init, CAN exchange, NMT reset, aux pins, analog channel pin, reference through the board |
| `board_config_*` (ctest) | each required or bad board value stops the build with its `#error` |
| `tests/ctl017_vcan/test_ctl017_monitor_vcan.py` (NOT RUN without `vcan0`) | the base controller over SocketCAN: reference and position, sensor sequence, impossible sequence, F09 and clear, Hall noise and jump, 13 and seq rules, aux and CAN loss, bus-off |

Host tests run with ASan and UBSan (`CMAKE_BUILD_TYPE=Debug`).
