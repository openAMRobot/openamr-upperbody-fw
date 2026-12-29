# CTL-017 lift controller on NUCLEO-G491RE

Status: **draft, lane H**. Built and tested on the host and in CI only. Not released for powered lift motion: that needs the bench evidence below and two human lane-H approvals, one of them Evans. The hardwired stop chain (PNOZ s3 and two contactors) removes lift motor power on its own; nothing here is part of it.

This branch replaces the stacked drafts #25 (motion core), #26 (verification), #27 (PB4 reset and review answers) and #28 (FW10 fixes), and takes from #21/#22 what still applies (node ID, COB-IDs, TPDO1 layout, opcodes, the Hall-moved rule for references). It follows the platform-fw layering.

## 1. Structure

| Layer | Path | Role |
|---|---|---|
| core | `firmware/lift_core/` | state machine, homing, moves, stops, supervision, duty, configuration check. C11, no HAL |
| interfaces | `firmware/lift_hw/include/oamr/lift_{motor,position,end_stop,supply}.h` | what the core sees of the hardware |
| implementations | `firmware/lift_hw/{ifx007t,hall2,internal_cutoff}/` | IFX007T bridge and IS/VS sense, two-Hall counter, end stop from the internal cut-off |
| node | `firmware/lift_node/` | CAN3 frames: NMT, heartbeat, permit consumer, LiftCommand, status |
| shared | `firmware/timebase/`, `firmware/transport/` | platform-fw `tick_clock` and `can_tx_tracker`, unchanged copies (section 8) |
| board | `boards/stm32/nucleo_g491re/` | clocks, pins, TIM1 Hall counter, ADC1, FDCAN1, IWDG, early boot and device check. CMSIS registers, no HAL |
| configuration | `boards/stm32/nucleo_g491re/Config/oamr_lift_config.h` | every measured or data-sheet value, with its source |

### Image

One image, for the NUCLEO-G491RE only: `ctl017-g491re.{elf,hex,bin,map}`.

```
boards/stm32/nucleo_g491re/fetch_cmsis.sh
cmake -S boards/stm32/nucleo_g491re -B build/g491re -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE=$PWD/boards/stm32/nucleo_g491re/cmake/arm-none-eabi.cmake
cmake --build build/g491re
```

**Device check.** `SystemInit` reads `DBGMCU_IDCODE` DEV_ID (RM0440 47.6.1) after the pin set-up has driven the six bridge inputs low. If it is not 0x479 (STM32G491), the image stays there (`board_wrong_device`): no clock, CAN or `main`, all six inputs low, no boot-up frame on CAN3. A debugger halt shows that function. DEV_ID names the device category, not the board: also check the board label. The image never erases or programs flash and writes no option bytes.

CI (`image`) checks the vector table at 0x08000000, the initial SP 0x20018000 and DEV_ID 0x479 in `SystemInit`, and publishes `ctl017-g491re-<sha>` with `SHA256SUMS`. The host test `tests/host/board_id` checks that every other DEV_ID is refused.

The end stop is a build profile (`OAMR_LIFT_END_STOP`): `internal_cutoff` is the only one implemented; `ref_sensor` is reserved. `lift_core_include_guard` fails if the core or an interface header includes anything but the core, the four interfaces and C standard headers.

## 2. Pins (Alex, solderless decision of 20 Dec 2026, section 3; DFR0060 screw shield, the fallback there, chosen on 28 Dec 2026)

| Function | Arduino | G491RE | Use |
|---|---|---|---|
| IN U / V / W | D11 / D10 / D9 | PA7 / PB6 / PC7 | GPIO; W always low |
| INH U / V / W | D6 / D5 / D3 | PB10 / PB4 / PB3 | GPIO; W always low |
| Hall 1 / 2 | D7 / D8 | PA8 / PA9 | TIM1 CH1 / CH2 AF6, encoder mode, no internal pull. Wired to the DFR0060 screw terminals; the IFX007T shield leaves D7 and D8 open |
| VS | A0 | PA0 | ADC1_IN1 through the shield divider |
| IS | A4 | PC1 | ADC1_IN7 (shipped bridges: A4 on PC1, not PB9) |
| CAN RX / TX | D15 / D14 | PB8 / PB9 | FDCAN1 AF9 (H723 FDCAN3 to G491 FDCAN1). Screws SCL / SDA of the DFR0060; the IFX007T shield leaves D14 and D15 open |
| high impedance | | PA15; PB9 until the CAN set-up | analog, no pull |

**Boot pin.** PB8 is also BOOT0, and the CAN transceiver holds RX high at rest. The option bytes must therefore hold nSWBOOT0 = 0 and nBOOT0 = 1 (RM0440 2.6.1, table 5, and 4.7.8; UM2505 table 16, note 2). Otherwise the chip can start its system memory instead of this image: no boot-up on CAN3 and no `SystemInit`. The six bridge inputs then have only their pull-downs; what the system memory does with these pins is not verified. JP7 stays open.

All six bridge inputs have 4.7 kOhm pull-downs on the shield terminals. They hold the inputs low from reset until the first instruction of `SystemInit`, and through a reset, a reflash or a watchdog reset.

**Hall levels.** PA8 and PA9 are 5 V tolerant (FT, DS13122 table 12) as digital inputs of a powered MCU with the internal pulls off. **Never 5 V into an unpowered MCU.** With VDD = 0 the data sheet allows 3.6 V in operation (table 17) and 4.0 V as absolute maximum (table 14).

**Hall pull-ups.** Every lift has an external 10 kOhm pull-up from each Hall line to 3.3 V, fitted from the start (electrical lead, 29 Dec 2026). The Hall outputs are taken as open collector, based on two pin lists of the maker (Baumeister & Schack catalogue, August 2022, PDF page 73). The list of the round plug MAS80S says so: "8 = Hall Transmitter 1 open collector output (green)", "6 = Hall Transmitter 2 open collector output (blue)". The list of the Molex plug, which this column has, gives the same wire colours without the output type: "4 = green Hallsignal 1", "5 = blue Hallsignal 2". So for this column, open collector is our reading of the lists, not a printed value.

The levels are measured at PA8 and PA9 in the first approved lift run: about 0 V and about 3.3 V. More than 3.6 V on a line means that the output drives the line or has its own pull-up to 5 V. Then stop: the wiring must change (a divider or a level shifter) before the lift is used. The Hall +5 V and the board share one 5 V feed (screw 5V of the DFR0060), and the board makes its 3.3 V from it. A line driven to 5 V while the board has lost its 3.3 V would put PA8 and PA9 outside the data sheet, so the order at power-up and power-down stays open until that run.

**PA9 and IN V.** From reset until `SystemInit` sets `UCPD1_DBDIS`, a high PA9 (UCPD1_DBCC1) can switch a 5.1 kOhm pull-down onto PB6 (IN V), in parallel with the fitted 4.7 kOhm: only a stronger low. PB4 (INH V) has its own control pin, PA10, which is not wired.

The motor is between half-bridges U (M1, connector pin 1) and V (M2, pin 8). UP drives pin 1 positive (19 Dec). The bridge is driven fully on or off: no PWM, so the IS reading is never an off-phase sample.

| Command | INH U V W | IN U V W |
|---|---|---|
| OFF | 0 0 0 | 0 0 0 |
| UP | 1 1 0 | 1 0 0 |
| DOWN | 1 1 0 | 0 1 0 |
| BRAKE | 1 1 0 | 0 0 0 |

A change is written as: every INH low, then the IN levels, then the INH levels. An unchanged command writes nothing.

## 3. CAN3 interface (node 0x10, classic CAN, 500 kbit/s)

The full layout is in `firmware/lift_node/include/oamr/lift_node.h`.

| Frame | COB-ID | Direction | Content |
|---|---|---|---|
| NMT | 0x000 | H723 to CTL-017 | start, stop, pre-operational, reset node, reset communication. A real state change withdraws the permit; a repeated START does nothing. Both resets withdraw it and restart the heartbeat consumer |
| heartbeat consumed | 0x701 | H723 to CTL-017 | fresh = state 0x05 within 300 ms. A heartbeat after the old deadline, or after a non-operational one, is a link loss for the next step even if it is good. Boot-up (0x00) withdraws the permit and forgets its session |
| permit | 0x410 | H723 to CTL-017 | section 5 |
| LiftCommand | 0x210 | host to CTL-017 | 3 bytes: seq, op (0 STOP, 1 MOVE_TO_STOP, 2 CLEAR_FAULT, 3 START_HOMING), stop id |
| heartbeat | 0x710 | CTL-017 to H723 | boot-up once, then the NMT state every 100 ms |
| TPDO1 LiftStatus | 0x190 | CTL-017 to H723 | state, flags, position (0.1 mm, 0xFFFF unhomed), stop id, last seq, cmd_result, counter |
| TPDO2 LiftDiag | 0x290 | CTL-017 to H723 | layout version 2 (not v1 LiftStatus2): version, latched faults, current, permit generation, permit reason, live flags, reset cause. Sent after each TPDO1; without a free transmit slot it takes the next free slot before any new TPDO1 |

LiftCommand handling (in the core):

| Frame | Effect |
|---|---|
| op STOP, any sequence | always acts (brakes a healthy run, discards the target); answers 0 |
| first frame after a reset | baseline: only STOP acts, anything else answers 14 and needs a new seq |
| equal to the running command (seq, op, stop), while it runs or stops | keep-alive of that run only |
| same seq as the last frame, same content | duplicate, ignored |
| same seq as the last frame, other content | cmd_result 10 |
| sequence 1..127 ahead of the last frame (modulo 256) | a new command |
| sequence behind the last frame | stale (14): an earlier command never runs again after a later one; the host increments the sequence for every new command |

The outcome of the accepted command (completion, missed stop, a loss or a fault) is published once under its own sequence number, even if other frames came in between.

Compared with the OD proposal v1 of #21/#22, this build has no SDO server, no EMCY and no AuxCommand (RPDO2). The configuration is fixed at build time. TPDO1 keeps the v1 layout; flag bits 3 and 4 (end switches) are always 0 because the column has none readable. TPDO2 is a new, versioned layout; the H723 `lift_link` at `029ae61` only counts it. Agreeing the TPDO2 layout with the host is open.

### cmd_result

| Code | Meaning |
|---|---|
| 0 | accepted, or completed at the target |
| 1 | invalid stop id |
| 3 | fault latched or live |
| 5 | busy |
| 6 | not homed: START_HOMING first |
| 7 | CLEAR_FAULT refused: the driver fault is still live |
| 8 | homing precondition: the position sensor is not valid |
| 9 | unknown op |
| 10 | sequence conflict |
| 11 | no switched driver supply (also as the result of a run stopped by its loss) |
| 12 | link, clock or keep-alive (also as the result of a run stopped by them; link and keep-alive also latch F07) |
| 13 | not available: uncommissioned or invalid configuration, or the duty budget |
| 14 | stale command: the first frame after a reset |
| 15 | stop missed: final Hall position outside the tolerance |
| 0x80 | no valid permit (also as the result of a run stopped by its loss) |
| 0xFF | no command since start-up |

## 4. Behaviour

**Commissioning.** The shipped profile (`Config/oamr_lift_config.h`) has `commissioned = false`: HOME and MOVE answer 13 and the bridge stays off, whatever else is healthy. A commissioned profile is a reviewed change of that file with the bench values measured; host tests use their own fixture (`tests/host/lift_core/lift_test_profile.h`), never the release file.

**Step order.** Each core step samples position and supply first, accounts the duty of the output applied since the last step, applies what the samples show, supervises the active run and an energized stop against their deadlines as they stood before this step, and only then handles the command. A Hall edge or a bad sensor in the same step as a command is therefore seen before the command is admitted, and a late keep-alive finds its run already expired. The first step is the time origin of the core (and of its duty rest).

**Homing on the internal cut-off.** The column's end switches open the motor circuit; there is no switch signal. START_HOMING drops the reference (unless refused BUSY) and drives down, at most the stroke in Hall counts. The end stop reports REACHED when there has been no Hall edge for `silence_ms` and the current has been at or below `cutoff_ma` for the last `silence_ms`, with the driver supply present (otherwise it is a supply loss, not a cut-off). This works from mid-stroke and when the lift already stands at the bottom. CTL-017 then drives OFF and waits for standstill (any Hall edge in this pause discards the candidate: STANDSTILL), then drives up: it needs `backoff_um` of upward Hall travel **and** a valid current sample above `cutoff_ma` (the circuit conducts, so the cut-off was the end switch and not an open lead). The back-off may not exceed `backoff_um` + `wrong_dir_counts`, and the OFF to UP step needs a readable current. It then brakes; the cut-off point becomes 0 only when the brake has reached standstill with no loss on that sample (supply, link, permit, current), about 5 mm above the cut-off. Standstill always means a quiet interval of valid Hall samples. A refused, aborted (in any phase, the final brake included), failed or power-lost homing leaves the lift unhomed. Normal current with a frozen Hall is STALL; current above `jam_ma` for `jam_ms` is OVERCURRENT (jam), and STALL is not reported before that; Hall travel without current on the back-off is CUTOFF.

**Moves.** MOVE_TO_STOP needs a homed lift. It drives towards the stop, starts braking `brake_lead_um` before it, and after standstill compares the Hall position (brake travel included) with the target: within `stop_tol_um` the status reports `at_stop` and the stop id; otherwise cmd_result 15 with the Hall position. A cut-off during a move is the CUTOFF fault (the reference was wrong). Travel back against the drive by more than `wrong_dir_counts` from the furthest point reached is a HALL fault. Every travel has a timeout from `speed_min_um_s` (TRAVEL).

**Every motion** needs a commissioned valid profile, no fault, a readable current sample, the permit, the link and the clock before it energizes.

**Supervision of an active run (move and every homing phase) and of every energized stop.** Every step needs: no fault, the clock, a valid permit of the generation the run was accepted under, the link (OPERATIONAL, the H723 heartbeat fresh, no reported bus or overrun loss), a command frame within 300 ms (repeats of the accepted command, or STOP frames while braking), the switched driver supply and duty budget. A loss drives OFF at once, discards the target or home candidate and publishes the loss once as the result of the accepted command. A loss on the sample that completes an arrival or homing brake wins over the completion. A link or keep-alive loss also latches LINK (F07); a permit withdrawal does not. After a reported bus-off or receive overrun the old heartbeat and grant are retired: motion needs a fresh heartbeat and a fresh grant. A restored link, heartbeat or permit never restarts anything; only a new command under a valid permit does.

**STOP** is never refused. It brakes a healthy run (both low sides on) until standstill, then OFF. It does not extend the stop timeout.

**Faults** are latched. Every fault drives OFF and drops the reference, so after any fault, including a stall, the only motion possible is homing. CLEAR_FAULT clears the latch only when nothing moves (no Hall edge for `standstill_ms`), the current is readable and the driver fault is no longer live; it never restores the reference.

| Bit | Fault | Condition |
|---|---|---|
| 0 | HALL | position sensor invalid while driven or stopping, or travel back against the drive |
| 1 | STALL | normal current flows, no Hall edges |
| 2 | OVERCURRENT | current above the jam limit for the jam time (jam) |
| 3 | TRAVEL | travel longer than its timeout, or homing further down than the stroke |
| 4 | STANDSTILL | no standstill within `stop_timeout_ms` after the drive went off, or motion in the homing pause |
| 5 | CUTOFF | motor circuit open where it must conduct (a move, the homing back-off) |
| 6 | DRIVE | the IFX007T reports a fault on IS, or the current cannot be read while driven |
| 7 | LINK (F07) | link or command keep-alive lost while energized |

**Live and latched drive faults (Alex, 21 Dec): kept distinct.** *Live* is the IS fault level of this sample (TPDO2 byte 6 bit 0). *Latched* is the DRIVE bit: set on the first live sample, cleared only by CLEAR_FAULT. They are not identical: the IFX007T clears its own fault when INH goes low, so the live signal disappears as soon as the bridge is off, while the latch keeps the event until someone clears it. Both refuse motion. CLEAR_FAULT is refused (7) while the live signal is present or IS cannot be read.

**A Hall edge while the applied output is OFF** (idle, coast after an abort, the homing pause) drops the reference.

**Duty (60 s on / 540 s off).** One counter: energized time, driving and braking alike, counts against a 60 s budget per cycle; a new cycle starts only after 540 s without energized time, so no 600 s window holds more than 60 s. A run is admitted only if its energized reserve fits: travel timeout plus stop timeout for a move; down and back-off travel timeouts plus one stop timeout for homing (the unenergized pause needs none). If the budget runs out while energized, the output goes OFF (not brake). The history is not kept over a reset: every start counts as if the budget had just been used, so the first homing after any reset waits 540 s from the first step. The profile must keep the column's absolute rating (at most 60 s on, at least 540 s off). There is no runtime parameter write path.

**After a reset:** unhomed, no permit, no run, the duty rest pending, and the first LiftCommand frame is a baseline only. Motion needs a new command, a fresh permit and every guard clear.

## 5. Permit (CTL-017 side of the contract)

`firmware/lift_node/include/oamr/lift_permit_rx.h` implements `docs/ctl017_permit_contract.md` (#29) for the consumer: 0x410, exactly 6 bytes `[flag, boot_lo, boot_hi, seq_lo, seq_hi, reason]`, only flag 1 grants, expiry 200 ms after the last valid grant received, checked before the frame is used. The first frame of a session or of a new boot identity is a baseline; a repeated sequence never refreshes; a backwards sequence or any length other than 6 withdraws. Each grant after a withdrawal or expiry is a new generation. Withdrawal also on every NMT transition and on the H723 boot-up heartbeat. The permit code of platform-fw (`firmware/lift_link`) is not copied.

## 6. Safe outputs

- `SystemInit`, the first code after reset (before `.data` and `.bss`), drives INH U/V/W then IN U/V/W low as push-pull outputs (PB4 loses its NJTRST pull-up), sets PB9 (CAN TX) and PA15 analog, disables the UCPD1 dead-battery pull-downs, then checks the device (section 1, Image): on the wrong device it stops there with all six low.
- Clock start-up (`board_clock.c`, RM0440 6.1.5 and 7.2.7): AHB /2 before range 1 boost (R1MODE cleared), then 4 wait states, PLL, at least 1 us, AHB /1.
- From then on the outputs change only through the core; at init and in every idle, fault and loss state the command is OFF (all six low). There is no PWM timer and no output toggling before a deliberate, admitted command.
- Clock, ADC, CAN or end-stop configuration failure at start-up: outputs off and the board halts before the watchdog starts. An invalid lift configuration refuses every motion command (13).
- IWDG on LSI, nominal 100 ms, refreshed only when the platform-fw tick clock reports measured progress. It is not frozen in debug: a halt longer than the timeout resets the MCU, and the pull-downs keep the inputs low.

## 7. Configuration and geometry

`oamr_lift_config.h` holds: stroke 350 mm (documented for the HM240G350530 column), 0.2092 mm per Hall count (data sheet), 5 mm end margins, stop tolerance 2 mm, duty 60 s / 540 s, permit 200 ms, heartbeat 100 / 300 ms, the shield divider and IS values. `lift_config_valid()` refuses motion (13) unless every named height lies within 5 to 345 mm, the heights increase and the duty is at most 10 %.

The configured prototype target centres are **5 / 175 / 345 mm above the lower cut-off**. The stroke is the documented 350 mm (HM240G350530); the 5 mm margins keep normal stops off the internal end switches, so the named shoulder heights L1000 / L1175 / L1350 map to about 1005 / 1175 / 1345 mm until the mechanical measurements (shoulder datum, braking, backlash, reference repeatability). That mapping is an owner and mechanical decision.

Values marked "bench" in the file (braking lead, minimum speed, cut-off and jam currents, silence time, Hall direction, IS calibration and fault level, VS ratio) are placeholders until measured; that is why the profile is uncommissioned.

## 8. Shared modules

`tools/sync/shared_modules.txt` lists the files copied from openamr-platform-fw at commit `029ae610f6df1669a96b79c32fb9e3ad31310577` (`tick_clock`, `can_tx_tracker`, their tests and the test harness) with the SHA-256 of each. `tools/sync/check_shared_modules.sh` checks the copies; with `--source` it also checks the hashes against that commit. CI runs both, with `pipefail`, so a mismatch fails the job. The sync is manual with normal review for now (the design of openAMRobot/.github #127). Fixes go to platform-fw first.

## 9. Requirements and tests

Host test projects: `tests/host/shared`, `tests/host/lift_core`, `tests/host/lift_hw`, `tests/host/lift_node`.

| Requirement | Code | Tests |
|---|---|---|
| 1 structure, include guard, values in configuration | sections 1, 7 | `lift_core_include_guard`, `test_geometry_and_duty_limits`, `test_invalid_config_refuses_motion`, `test_shipped_profile_uncommissioned`, `test_shipped_profile_refuses_motion` |
| 2 shared modules pinned | section 8 | `shared_modules_unchanged`, CI job "Shared modules match platform-fw" (`pipefail`), `test_tick_clock`, `test_can_tx_tracker` |
| 3 homing on the internal cut-off | `lift_core.c` `run_drive`, `internal_cutoff.c` | `test_home_mid_stroke`, `test_home_bottom_start`, `test_home_open_lead_no_home`, `test_home_zero_backoff_current_no_home`, `test_home_backoff_needs_upward_travel`, `test_home_down_count_ceiling`, `test_wrong_way_after_progress`, `test_motion_needs_valid_current`, `test_home_refused_leaves_unhomed`, `test_busy_home_keeps_the_move`, `test_home_aborted_in_every_phase`, `test_home_power_off_no_home`, `test_home_stall_is_fault`, `test_off_drive_edges_drop_reference`, `test_standstill_fault_needs_standstill`, `test_cutoff_verdicts`; plant: `test_bottom_start`, `test_mid_stroke_home_and_moves`, `test_jam`, `test_broken_lead`, `test_lost_hall`, `test_lost_supply` |
| 4 live and latched drive fault; no move unhomed; no restart; fresh command after reset | `lift_core.c` `command`, `lift_node.c` | `test_drive_fault_live_and_latched`, `test_no_move_after_stall_without_home`, `test_every_fault_drops_reference`, `test_restored_link_never_restarts`, `test_after_reset_needs_fresh_command_and_guards`, `test_first_frame_after_reset_is_baseline`, `test_baseline_stop_acts`, `test_accepted_command_never_restarts`, `test_accepted_repeat_after_other_frame`, `test_stop_frames`, `test_conflict_and_wrap`, `test_old_accepted_home_after_regrant` |
| 5 permit per contract, link supervision | `lift_permit_rx.c`, `lift_node.c`, `loss()` | `test_p1` to `test_p12`, `test_p5_expiry_while_moving_rx_before_step`, `test_p5b_silence_stops_at_200ms`, `test_h723_bootup_withdraws`, `test_old_command_cannot_start_after_regrant`, `test_generation_change_stops_run`, `test_refused_command_repeat_after_regrant`, `test_permit_loss_in_every_active_phase`, `test_permit_withdraw_while_moving`, `test_heartbeat_deadline_receiver_order`, `test_non_operational_heartbeat_in_one_pass`, `test_reset_communication_needs_fresh_heartbeat`, `test_bus_loss_stops_run`, `test_repeated_nmt_start`, `test_keepalive_expiry_is_f07`, `test_brake_needs_command_frames`, `test_loss_during_arrival_brake` |
| 6 FW10 fixes | step order, `lift_duty.c`, `finish_stop` | `test_off_drive_edges_drop_reference`, `test_home_bad_hall_same_step`, `test_samples_before_command`, `test_keepalive_expiry_is_f07`, `test_keepalive_of_other_command_does_not_feed_run`, `test_reset_rest_from_first_step`, `test_stop_position_reported_from_hall`, `test_duty_includes_braking`, `test_duty_window_never_over_60s`, `test_duty_budget_trips_brake_to_off`, `test_home_reserve_is_drive_and_brake` |
| 7 safe outputs, status, image on the G491 only | `board_early.c`, `board_id.h`, `ifx007t.c`, `board_iwdg.c`, `lift_node.c` | `test_board_id`, `test_truth_table`, `test_write_order_and_no_toggle`, `test_init_applies_off`, `test_fault_off_same_step`, `test_loss_while_braking_goes_off`, `test_tx_frames`, `test_tpdo2_on_three_slots`; board: bench only |
| 8 geometry | `lift_config.c` | `test_geometry_and_duty_limits` |

## 10. What is host or simulation only

Everything above runs on the host or in CI: the core, the node and the hardware implementations against scripted inputs and a column model with placeholder speed and currents. The image is built in CI but has not run on a board. The board layer (clock tree, TIM1 counting, ADC scaling, FDCAN timing and filters, IWDG period, reset levels) is not tested on the host and needs the bench.

## 11. First check on the bench: lift motor electrically isolated, no motion

Alex approved this check only. The motor connector is out (or M1/M2 open), the switched stage supply is isolated and unqualified Hall leads are disconnected. **No HOME or MOVE command is sent** (the image refuses them anyway: uncommissioned profile, 13).

1. Program the board alone, on USB power (JP5 on 1-2): no shield, no external 5 V, no CAN transceiver. Before any erase: read the board label (NUCLEO-G491RE) and, over ST-LINK, DEV_ID (`0xE0042000` bits 11:0, 0x479), REV_ID and the option bytes; record them. Any other label or DEV_ID, or RDP not at level 0: stop, do not flash. Set nSWBOOT0 = 0 and nBOOT0 = 1 (section 2, Boot pin) if they differ, power-cycle, read all option bytes again: these two are right and nothing else has changed. Check the SHA-256 of `ctl017-g491re.hex` from the CI artifact `ctl017-g491re-<sha>` of the last PR run (`<sha>` is the merge commit) against its `SHA256SUMS` and the PR, then flash only that file. Unplug USB.
2. With power off, move JP5 to 5-6 and fit the stack. Never feed the 5 V screw with JP5 on 1-2. The DFR0060 seats and passes the six bridge nets; SCL has continuity to PB8 (the pin of JP7 without the 10 kOhm to ground) and to CN10-3, SDA to PB9 (CN10-5); SCL to SDA, A4 to D14, A5 to D15 and A5 to PA15 (CN7-17) are open; JP7 is open; the six local 4.7 kOhm pull-downs, common logic ground, A0 to A3 trims, A4 clamp and A4 to PC1 / A5 to PC0 routing are as in Alex's section 3. CAN3 terminated, 500 kbit/s, with an active peer to acknowledge.
3. Cold-boot (external 5 V off and on) at least ten times, with USB unplugged and the CAN transceiver connected. Each time: boot-up 0x710, a heartbeat every 100 ms, CAN bit 2 us (170 MHz clock start) and the six bridge inputs low at the shield pins. No HOME or MOVE.
4. Scope INH U/V/W and IN U/V/W at the shield pins through logic power-up, NRST held and released, a reflash and a debug halt longer than 200 ms (the IWDG must reset: new boot-up, TPDO2 byte 7 bit 2 set; other reset bits may coexist). All six stay low; record the levels against the IFX007T input low threshold. For the reflash and the halt: external 5 V on first, LD3 lit, then plug in USB (UM2505 7.4.1). Measure the switched VS independently: TPDO1 bit 6 is a present bit, not a voltage.
5. On CAN3: boot-up 0x710 `00`, then a heartbeat every 100 ms; after NMT start, TPDO1 0x190 every 100 ms (UNHOMED, flag bit 7, bits 3 and 4 always 0) and **TPDO2 0x290 with every TPDO1** (byte 0 = 2). A missing TPDO2 is a recorded failure.
6. Permit: grants, deny, an observed H723 boot-up, 200 ms silence and a real NMT leave and re-enter. Watch TPDO2 byte 6 bit 3 (permit valid) and byte 4 (generation, +1 per grant after a withdrawal). After OPERATIONAL resumes, no valid permit before a fresh grant. A repeated NMT START must not clear the permit.
7. Commands, no motion: the first frame after a reset answers 14 (a STOP answers 0); fresh STOP and CLEAR_FAULT answer 0. TPDO2 byte 6 bit 2 (duty budget left) stays clear for 540 s after the reset; set earlier is a recorded failure. The six inputs stay low throughout.
8. Readbacks with the stage supply isolated: TPDO1 bit 6 clear, IS near 0 (TPDO2 bytes 2 and 3), no live drive fault.
9. Not in this check (need the motor, measured values and the approvals): A4/A5 transients with the motor running, current calibration, Hall direction and scale, cut-off current, braking distance, first homing.

## 12. Open items

- Named heights: 5 / 175 / 345 mm are prototype targets (section 7); the shoulder-height mapping is an owner and mechanical decision after measurement.
- Hall outputs: taken as open collector, which is not printed for the Molex plug (section 2, Hall pull-ups). The first approved lift run measures the levels at PA8 and PA9 and the order of the Hall +5 V and the 3.3 V at power-up and power-down.
- No sense of the Hall +5 V: a rail loss at rest without an edge is invisible; while driven, a frozen Hall with current is STALL after `silence_ms`. Not reported as rail health.
- An open lead that opens during the seek and remakes during the pause can still pass the back-off; characterize with an independent position check, otherwise keep homing uncommissioned (the `ref_sensor` profile is the fallback).
- A never-seen LiftCommand delayed across a withdrawal within one producer boot looks new; closing it needs an agreed boot/session and grant freshness with the command producer (OD-5, platform-sw #159).
- TPDO2 layout version 2 to be agreed with the host side.
- The no-motion golden trace of #26 stays with the #21/#22 node; it is not a gate for this node.
- HSE 24 MHz (UM2505: X3, SB25/26 on) on the delivered MB1367 board; FDCAN bit timing on the bus.
