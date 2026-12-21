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
| board | `boards/stm32/nucleo_g491re/` | clocks, pins, TIM20 Hall counter, ADC1, FDCAN1, IWDG, early boot. CMSIS registers, no HAL |
| configuration | `boards/stm32/nucleo_g491re/Config/oamr_lift_config.h` | every measured or data-sheet value, with its source |

The end stop is a build profile (`OAMR_LIFT_END_STOP`): `internal_cutoff` is the only one implemented; `ref_sensor` is reserved. `lift_core_include_guard` fails if the core or an interface header includes anything but the core, the four interfaces and C standard headers.

## 2. Pins (Alex, solderless decision of 20 Dec 2026, section 3)

| Function | Arduino | G491 | Use |
|---|---|---|---|
| IN U / V / W | D11 / D10 / D9 | PA7 / PB6 / PC7 | GPIO; W always low |
| INH U / V / W | D6 / D5 / D3 | PB10 / PB4 / PB3 | GPIO; W always low |
| Hall 1 / 2 | | PB2 / PC2 | TIM20 CH1 AF3 / CH2 AF6, encoder mode, internal pull-up |
| VS | A0 | PA0 | ADC1_IN1 through the shield divider |
| IS | A4 | PC1 | ADC1_IN7 (shipped bridges: A4 on PC1, not PB9) |
| CAN | | PA11 / PA12 | FDCAN1 AF9 (H723 FDCAN3 to G491 FDCAN1) |
| high impedance | | PB9, PA15 | analog, no pull |

All six bridge inputs have 4.7 kOhm pull-downs on the shield terminals. They hold the inputs low from reset until the first instruction of `SystemInit`, and through a reset, a reflash or a watchdog reset.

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
| NMT | 0x000 | H723 to CTL-017 | start, stop, pre-operational, reset node, reset communication. Every transition withdraws the permit |
| heartbeat consumed | 0x701 | H723 to CTL-017 | fresh = state 0x05 within 300 ms. Boot-up (0x00) withdraws the permit and forgets its session |
| permit | 0x410 | H723 to CTL-017 | section 5 |
| LiftCommand | 0x210 | host to CTL-017 | 3 bytes: seq, op (0 STOP, 1 MOVE_TO_STOP, 2 CLEAR_FAULT, 3 START_HOMING), stop id |
| heartbeat | 0x710 | CTL-017 to H723 | boot-up once, then the NMT state every 100 ms |
| TPDO1 LiftStatus | 0x190 | CTL-017 to H723 | state, flags, position (0.1 mm, 0xFFFF unhomed), stop id, last seq, cmd_result, counter |
| TPDO2 LiftDiag | 0x290 | CTL-017 to H723 | latched faults, current, permit generation, permit reason, live flags, reset cause |

LiftCommand classification:

| Frame | Kind | Effect |
|---|---|---|
| new seq | NEW | executed |
| same seq and content | REPEAT | keep-alive of the active run only, nothing else |
| same seq, other content | CONFLICT | cmd_result 10 |
| first frame after a reset | BASELINE | only STOP acts; anything else answers 14 and needs a new seq |

Compared with the OD proposal v1 of #21/#22, this build has no SDO server, no EMCY and no AuxCommand (RPDO2). The configuration is fixed at build time. TPDO1 flag bits 3 and 4, which were for end switches that the column does not have, now report permit valid and link ok. The H723 side (`firmware/lift_link`) decodes the same TPDO1 bytes and only counts TPDO2 and EMCY.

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
| 12 | link, clock or keep-alive (also as the result of a run stopped by them) |
| 13 | not available: invalid configuration or the duty budget |
| 14 | stale command: the first frame after a reset |
| 15 | stop missed: final Hall position outside the tolerance |
| 0x80 | no valid permit (also as the result of a run stopped by its loss) |
| 0xFF | no command since start-up |

## 4. Behaviour

**Step order.** Each core step samples position and supply first, accounts the duty of the output applied since the last step, applies what the samples show, supervises the active run against its deadlines as they stood before this step, and only then handles the command. A Hall edge or a bad sensor in the same step as a command is therefore always seen before the command is admitted, and a late keep-alive finds its run already expired.

**Homing on the internal cut-off.** The column's end switches open the motor circuit; there is no switch signal. START_HOMING drops the reference at once and drives down. The end stop reports REACHED when there has been no Hall edge for `silence_ms` and the current has been at or below `cutoff_ma` for the last `silence_ms`, with the driver supply present (otherwise it is a supply loss, not a cut-off). This works from mid-stroke and when the lift already stands at the bottom. CTL-017 then drives OFF, waits for standstill and drives up: it needs `backoff_um` of upward Hall travel (the circuit conducts through the end switch's bypass, so the cut-off was the end switch and not an open lead). Only then the cut-off point becomes 0 and the lift is homed; it brakes and stands about 5 mm above the cut-off. A refused, aborted, failed or power-lost homing leaves the lift unhomed. Hall silence with current is STALL; current above `jam_ma` for `jam_ms` is OVERCURRENT; no current on the back-off is CUTOFF.

**Moves.** MOVE_TO_STOP needs a homed lift. It drives towards the stop, starts braking `brake_lead_um` before it, and after standstill compares the Hall position with the target: within `stop_tol_um` the status reports `at_stop` and the stop id; otherwise cmd_result 15 with the Hall position. A cut-off during a move is the CUTOFF fault (the reference was wrong). Travel against the drive direction is a HALL fault. Every travel has a timeout from `speed_min_um_s`.

**Supervision of an active run (move and every homing phase).** Every step needs: no fault, the clock, a valid permit of the generation the run was accepted under, the link (OPERATIONAL and the H723 heartbeat fresh), a command repeat within 300 ms, the switched driver supply and duty budget. A loss drives OFF at once and discards the run. A loss is not a fault: the position stays valid. A restored link, heartbeat or permit never restarts anything; only a new command under a valid permit does.

**STOP** is never refused. It brakes a healthy run (both low sides on) until standstill, then OFF. A loss while braking drives OFF.

**Faults** are latched. Every fault drives OFF and drops the reference, so after any fault, including a stall, the only motion possible is homing. CLEAR_FAULT clears the latch when nothing moves and the driver fault is no longer live; it never restores the reference.

| Bit | Fault | Condition |
|---|---|---|
| 0 | HALL | position sensor invalid while driven or stopping, or travel against the drive |
| 1 | STALL | current flows, no Hall edges (jam or Hall failure) |
| 2 | OVERCURRENT | current above the jam limit for the jam time |
| 3 | TIMEOUT | travel longer than its timeout |
| 4 | STANDSTILL | no standstill within `stop_timeout_ms` after the drive went off |
| 5 | CUTOFF | motor circuit open where it must conduct (a move, the homing back-off) |
| 6 | DRIVE | the IFX007T reports a fault on IS, or the current cannot be read while driven |

**Live and latched drive faults (Alex, 21 Dec): kept distinct.** *Live* is the IS fault level of this sample (TPDO2 byte 6 bit 0). *Latched* is the DRIVE bit: set on the first live sample, cleared only by CLEAR_FAULT. They are not identical: the IFX007T clears its own fault when INH goes low, so the live signal disappears as soon as the bridge is off, while the latch keeps the event until someone clears it. Both refuse motion. CLEAR_FAULT is refused (7) while the live signal is present.

**A Hall edge while the drive is off and the lift idle** drops the reference without a fault.

**Duty (60 s on / 540 s off).** Energized time, driving and braking alike, counts against a 60 s budget per cycle; a new cycle starts only after 540 s without energized time. So no 600 s window holds more than 60 s. A run is admitted only if its worst-case energized time (travel timeout plus stop timeout) fits; if the budget runs out while energized, the output goes OFF (not brake). The history is not kept over a reset: every start counts as if the budget had just been used, so the first homing after a reset waits 540 s. There is no runtime parameter write path, so no order of settings can refund the budget.

**After a reset:** unhomed, no permit, no run, the duty rest pending, and the first LiftCommand frame is a baseline only. Motion needs a new command, a fresh permit and every guard clear.

## 5. Permit (CTL-017 side of the contract)

`firmware/lift_node/include/oamr/lift_permit_rx.h` implements `docs/ctl017_permit_contract.md` (#29) for the consumer: 0x410, exactly 6 bytes `[flag, boot_lo, boot_hi, seq_lo, seq_hi, reason]`, only flag 1 grants, expiry 200 ms after the last valid grant received, checked before the frame is used. The first frame of a session or of a new boot identity is a baseline; a repeated sequence never refreshes; a backwards sequence or any length other than 6 withdraws. Each grant after a withdrawal or expiry is a new generation. Withdrawal also on every NMT transition and on the H723 boot-up heartbeat. The permit code of platform-fw (`firmware/lift_link`) is not copied.

## 6. Safe outputs

- `SystemInit`, the first code after reset (before `.data` and `.bss`), drives INH U/V/W then IN U/V/W low as push-pull outputs (PB4 loses its NJTRST pull-up), sets PB9 and PA15 analog, and disables the UCPD1 dead-battery pull-downs.
- From then on the outputs change only through the core; at init and in every idle, fault and loss state the command is OFF (all six low). There is no PWM timer and no output toggling before a deliberate, admitted command.
- Clock, ADC, CAN or end-stop configuration failure at start-up: outputs off and the board halts before the watchdog starts. An invalid lift configuration refuses every motion command (13).
- IWDG on LSI, nominal 100 ms, refreshed only when the platform-fw tick clock reports measured progress. It is not frozen in debug: a halt longer than the timeout resets the MCU, and the pull-downs keep the inputs low.

## 7. Configuration and geometry

`oamr_lift_config.h` holds: stroke 350 mm (19 Dec), 0.2092 mm per Hall count (data sheet), 5 mm end margins, stop tolerance 2 mm, duty 60 s / 540 s, permit 200 ms, heartbeat 100 / 300 ms, the shield divider and IS values. `lift_config_valid()` refuses motion (13) unless every named height lies within 5 to 345 mm, the heights increase and the duty is at most 10 %.

The named heights L1000 / L1175 / L1350 span 350 mm and do not fit a 350 mm stroke with both margins. The configuration uses **5 / 175 / 345 mm above the cut-off as a proposal for Evans to approve**, or to replace by a mechanical change.

Values marked "bench" in the file (braking lead, minimum speed, cut-off and jam currents, silence time, Hall direction, IS calibration and fault level, VS ratio) are conservative placeholders until measured.

## 8. Shared modules

`tools/sync/shared_modules.txt` lists the files copied from openamr-platform-fw at commit `029ae610f6df1669a96b79c32fb9e3ad31310577` (`tick_clock`, `can_tx_tracker`, their tests and the test harness) with the SHA-256 of each. `tools/sync/check_shared_modules.sh` checks the copies; with `--source` it also checks the hashes against that commit. CI runs both. The sync is manual with normal review for now (the design of openAMRobot/.github #127). Fixes go to platform-fw first.

## 9. Requirements and tests

Host test projects: `tests/host/shared`, `tests/host/lift_core`, `tests/host/lift_hw`, `tests/host/lift_node`.

| Requirement | Code | Tests |
|---|---|---|
| 1 structure, include guard, values in configuration | sections 1, 7 | `lift_core_include_guard`, `test_geometry`, `test_invalid_config_refuses_motion` |
| 2 shared modules pinned | section 8 | `shared_modules_unchanged`, CI job "Shared modules match platform-fw", `test_tick_clock`, `test_can_tx_tracker` |
| 3 homing on the internal cut-off | `lift_core.c` `run_drive`, `internal_cutoff.c` | `test_home_mid_stroke`, `test_home_bottom_start`, `test_home_open_lead_no_home`, `test_home_backoff_needs_upward_travel`, `test_home_refused_leaves_unhomed`, `test_home_aborted_leaves_unhomed`, `test_home_power_off_no_home`, `test_home_stall_is_fault`, `test_cutoff_verdicts`; plant: `test_bottom_start`, `test_mid_stroke_home_and_moves`, `test_jam`, `test_broken_lead`, `test_lost_hall`, `test_lost_supply` |
| 4 live and latched drive fault; no move unhomed; no restart; fresh command after reset | `lift_core.c`, `lift_node.c` | `test_drive_fault_live_and_latched`, `test_no_move_after_stall_without_home`, `test_every_fault_drops_reference`, `test_restored_link_never_restarts`, `test_after_reset_needs_fresh_command_and_guards`, `test_first_frame_after_reset_is_baseline`, `test_baseline_stop_acts` |
| 5 permit per contract | `lift_permit_rx.c`, `lift_node.c`, `loss()` | `test_p1` to `test_p12`, `test_p5_expiry_while_moving_rx_before_step`, `test_p5b_silence_stops_at_200ms`, `test_h723_bootup_withdraws`, `test_old_command_cannot_start_after_regrant`, `test_generation_change_stops_run`, `test_refused_command_repeat_after_regrant`, `test_permit_loss_in_every_active_phase`, `test_permit_withdraw_while_moving` |
| 6 FW10 fixes | step order, `lift_duty.c`, `finish_stop` | `test_idle_hall_edge_same_step_as_move`, `test_home_bad_hall_same_step`, `test_samples_before_command`, `test_late_keepalive`, `test_keepalive_of_other_command_does_not_feed_run`, `test_reset_rest_whatever_the_config`, `test_stop_position_reported_from_hall`, `test_duty_includes_braking`, `test_duty_window_never_over_60s`, `test_duty_budget_trips_brake_to_off` |
| 7 safe outputs | `board_early.c`, `ifx007t.c`, `board_iwdg.c` | `test_truth_table`, `test_write_order_and_no_toggle`, `test_init_applies_off`, `test_fault_off_same_step_and_neutral`, `test_loss_while_braking_goes_off`; board: bench only |
| 8 geometry | `lift_config.c` | `test_geometry` |

## 10. What is host or simulation only

Everything above runs on the host or in CI: the core, the node and the hardware implementations against scripted inputs and a column model with placeholder speed and currents. The G491 image is built in CI but has not run on a board. The board layer (clock tree, TIM20 counting, ADC scaling, FDCAN timing and filters, IWDG period, reset levels) is not tested on the host and needs the bench.

## 11. First check on the bench: lift motor electrically isolated, no motion

Alex approved this check only. The motor connector is out (or M1/M2 open) and the lift stage supply is isolated. No HOME or MOVE command is sent.

1. Flash the CI image of the PR head (`ctl017-g491-<sha>` artifact); record the HEX SHA-256 from the job summary.
2. Scope INH U/V/W and IN U/V/W at the IFX007T pins through power-on, NRST held and released, a reflash and a debug halt longer than 200 ms (the IWDG must reset). All six stay low; record the levels against the IFX007T input low threshold.
3. On CAN3 with the H723 (or a logger): boot-up 0x710 `00`, then heartbeat every 100 ms; after NMT start, TPDO1 every 100 ms with state UNHOMED and flags recovery required; TPDO2 reset cause matches the reset that was done.
4. Permit: with the H723 granting, TPDO2 byte 4 (generation) increments once per grant after a withdrawal; deny, H723 reset, NMT pre-operational and 200 ms silence each clear TPDO1 flag bit 3.
5. Commands without motion: the first frame after a reset answers 14 (STOP 0); then STOP 0, CLEAR_FAULT 0, START_HOMING 0x80 without a permit and 11 with a permit (stage supply isolated). TPDO2 byte 6 bit 2 (duty allows a start) stays clear for 540 s after the reset. The six inputs stay low throughout.
6. Readbacks with the stage supply isolated: VS reading near 0 (motor power flag clear); IS near 0, no live drive fault.
7. Not in this check (need the motor and the approvals): A4/A5 transients with the motor running, current calibration, Hall direction and scale, cut-off current, braking distance, first homing.

## 12. Open items

- Approve the three named heights (section 7) or a mechanical change.
- Hall outputs: open collector or 5 V push-pull? PB2 and PC2 need a 5 V-tolerant check if push-pull.
- No sense of the Hall +5 V on the solderless build: a lost Hall supply shows as STALL while driven, or drops the reference while idle.
- An open lead that opens and remakes during the back-off could still pass it; the first bench homing records cut-off and back-off current and travel.
- A never-seen LiftCommand frame delayed across a withdrawal looks new; closing it needs the boot identity in LiftCommand (OD-5, platform-sw #159).
- The no-motion golden trace of #26 belongs to the #21/#22 CANopen node, which this branch does not carry; the permit vectors are kept as `test_p1` to `test_p12`.
- HSE 24 MHz on the delivered MB1367 board; FDCAN bit timing on the bus.
