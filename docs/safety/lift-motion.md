# CTL-017 lift motion: specification (lane H draft)

Status: draft for review by Evans (lift owner). Not for hardware. Built only with `-DCTL017_LIFT_MOTION=ON -DCTL017_PERMIT_OD=ON`; the default image has no motion and is unchanged.

Nothing in this document is a safety function. The hardwired stop chain removes the motor stage supply on its own (D6, D13). This firmware stops on its own conditions as well, but it does not replace the chain, and no claim of a performance level is made.

Sources: the CAN3 lift message set and lift decisions D1 to D20, the rc.2 firmware design of 3 Dec 2026, the permit contract values of 15 Dec 2026, `docs/ctl017-monitor.md` and `docs/ctl017_permit_contract.md` of the base branch (#22, 176d0e1).

Section numbers below are cited in the code as "Sx".

## 1. Structure

| Layer | File | Role |
|---|---|---|
| motion core | `firmware/ctl017/motion/src/lift_motion_core.c` | state machine, command checks, permit gate, supervision, fault latching, config check. Portable C11: no HAL, no registers, no tick function, no CANopen calls. |
| permit transport | `firmware/ctl017/app/src/permit_transport.c` | decodes the RPDO3 frame; checks length, flag, boot, sequence, NMT, freshness; hands the core a `ctl017_permit_view_t` |
| clock | `firmware/ctl017/app/include/ctl017/mono_clock.h` | the one 64-bit monotonic ms clock, extended from the board's 32-bit tick |
| drive adapter | `firmware/ctl017/motion/include/ctl017/ifx007t_drive.h` | `ctl017_drive_req_t` to IFX007T pin states (section 2) |
| node | `firmware/ctl017/app/src/ctl017_node.c` | wires monitor, transport, core; applies the core's requests to the monitor (invalidate, F02, reference) |
| board port | `firmware/ctl017/board/nucleo_g474re/board_main.c` | TIM3/TIM4 PWM, INH GPIO, IWDG, overrun report (lane H image only) |

The core reads only `ctl017_motion_in_t` and writes only `ctl017_motion_out_t`. Inputs: monitor view, parameters, link state, permit view, the clock (`now64_ms`, `clock_backwards`), `loop_overrun`.

Separate states (never merged): `homed` (core), `position_valid` (monitor reference), `motor_power_present` (monitor, supply sense), motion authorized (`permit.valid` and the accepted generation), `recovery_required` = not homed (TPDO1 flag bit 7). The core drops `homed` whenever the monitor drops `position_valid`, so `recovery_required` is also set whenever the position is invalid.

## 2. Drive truth table

IFX007T half-bridges: IN U = PA7 (TIM3_CH2, AF2), IN V = PB6 (TIM4_CH1, AF2), INH U = PB10, INH V = PB4 (owner pin map; checked against ST open pin data, see the report). Review item 9: no other function may share these pads. `board_pin_map_ok()` compares every assigned pin of the motion image with every other right after the early bridge safe state and before any other GPIO setup; a shared pad halts there (Error_Handler, bridge pins low). The deploy test header had the lamp on PB10 (INH U); it is now PC6. Tests `test_board_pin_alias_inh_u/_inh_v/_in_u/_in_v` put the lamp on each bridge pad. "Low side on" = INH high, IN low on that half-bridge.

| # | Condition | INH U | INH V | IN U | IN V | Test |
|---|---|---|---|---|---|---|
| 1a | reset (power-on, pin, IWDG) until `board_bridge_safe_early()` runs | **not guaranteed low**: PB10 floating (analog, no pull) | **not guaranteed low**: PB4 NJTRST pull-up, against the UCPD1_CC2 dead-battery Rd if PA10 lets it act | PA7 floating | PB6 floating, or pulled down by the UCPD1_CC1 Rd | external pull-downs on all four lines, 2.2 to 4.7 kOhm (OD-7 selected, values to verify); bench item B-RST |
| 1b | from the first statement of `main()`, before `HAL_Init` and the clock setup | low (push-pull, driven first) | low (push-pull, driven first, pull-up off) | low (after both INH) | low (after both INH) | `motion_reset_state_normal_boot`, `motion_reset_state_after_iwdg`, `test_reset_state` |
| 2 | idle, any phase without a run, no permit | low | low | 0 | 0 | `test_truth_table_rows`, `motion_image_safe_start` |
| 3 | moving up (dir +1) | high | high | PWM duty | 0 | `test_truth_table_rows`, `test_all_six_moves_and_noop` |
| 4 | moving down (dir -1) | high | high | 0 | PWM duty | same |
| 5 | abnormal stop: any fault, permit loss, link loss, keep-alive loss, motor power loss, overrun, clock backwards, F08 | low | low | 0 | 0 | `test_permit_loss_in_every_state`, `test_heartbeat_missing`, `test_motor_power_loss_and_return`, `test_brake_only_when_allowed` |
| 6 | commanded STOP or arrival, motor power present, no fault latched, `stop_mode_brake` set | high | high | 0 | 0 (both low sides on) | `test_stop_in_every_state` |
| 7 | as 6 with `stop_mode_brake` clear (core level only; the deploy configuration check refuses `stop_mode_brake` = false with result 13, review item 4) | low | low | 0 | 0 | `test_brake_only_when_allowed`, `test_brake_required_by_config` |
| 8 | neutral before a reversal | low for at least `neutral_ms`, after standstill | low | 0 | 0 | `test_ramp_and_neutral`, `test_reversal_after_stop_waits_neutral` |

Rules:
- Never both IN at a duty (checked every tick in the host harness and the board test). An invalid request (enable without direction and without brake, duty above 1000) maps to row 2.
- Order in the board port: turning off writes INH low first, then IN; turning on writes IN first, then INH.
- The ramp starts with a non-zero duty on the first driven tick, so a start never produces a 1 ms brake pulse (row 6 by accident).
- Braking is not neutral: the neutral time before a reversal runs only with INH low.
- "Up = IN U" is an assumption. TODO(Evans): motor polarity at bring-up; the wrong-direction check (section 5) stops a reversed motor within `wrong_dir_counts`.
- After any abnormal stop the stage stays at row 5 until STOPPING has seen standstill; a STOP during an abnormal stop does not turn it into braking.

### 2.1 Reset levels of the bridge pins (RM0440 Rev 9)

The MCU does not hold INH low at reset. Row 1a is what the IFX007T inputs see from reset release until the board port drives them:

| Pin | Function | Reset state | RM0440 Rev 9 |
|---|---|---|---|
| PB4 | INH V | NJTRST, alternate function, internal pull-up. GPIOB_MODER resets to 0xFFFF FEBF, GPIOB_PUPDR to 0x0000 0100 (PB4 pull-up) | p. 355 (MODER), p. 356 (PUPDR), p. 348 (debug pins after reset), p. 2092 (NJTRST pull-up) |
| PB4 | (also UCPD1_CC2) | dead-battery Rd 5.1 kOhm pull-down, controlled by the voltage on PA10 (UCPD1_DBCC2); active after reset until PWR_CR3.UCPD1_DBDIS is set; PWR_CR3 resets to 0x0000 8000 (DBDIS clear) | p. 2092, p. 255 (UCPD1_DBDIS), p. 254 (PWR_CR3 reset), p. 2063 to 2064 |
| PB10 | INH U | analog mode, no pull: floating | p. 355, 356 |
| PA7 | IN U | analog mode, no pull (port A pulls are only on PA13 to PA15): floating | p. 355, 356 |
| PB6 | IN V | analog mode, no pull; also UCPD1_CC1 with the dead-battery Rd controlled by PA9 (UCPD1_DBCC1) | p. 355, 356, 2063; ST open pin data STM32G474R(B-C-E)Tx |

FLASH_OPTR.PB4_PUPEN (bit 22: 0 = dead-battery Rd enabled and NJTRST pull-up off, 1 = the reverse) exists only on Category 4 devices (p. 162, note "Only for Category 4 devices"). The STM32G474 is Category 3 (Table 1, p. 75; DEV_ID 0x469, p. 2095). On Category 3, FLASH_OPTR bit 22 is DBANK (p. 112). So on this board the NJTRST pull-up is always on at reset and cannot be traded for the Rd by option byte. The board port reads DEV_ID and reports it at 0x2104:11. It reads bit 22 as PB4_PUPEN only when DEV_ID is 0x479 (Category 4) and reports it at 0x2104:12, otherwise 0xFF (not present). It never programs option bytes.

Firmware sequence (`board_bridge_safe_early()`, first statement of `main()` in the motion image): GPIOA/GPIOB bus clocks, INH U then INH V written low and set as push-pull outputs (ODR low before MODER, pull-up removed), then IN U and IN V likewise, then the PWR bus clock and UCPD1_DBDIS. The Rd is not a dependable pull-down: it depends on PA9/PA10, which this board does not define, and p. 255 recommends disabling it in all cases. Disabling it after INH V is driven means PB4 is never left to the pull-up alone. Then come `HAL_Init`, the clocks, the GPIO init, the timers (IN pins become PWM with CCR 0) and the IWDG.

Residual window (hardware, OD-7): from reset release to that first statement, the reset vector runs `SystemInit`, copies .data, zeroes .bss (about 12 KB in the motion image) and runs `__libc_init_array` on the 16 MHz HSI. During that time, and while NRST is held low and during power-up, INH V is pulled up and INH U floats. The IFX007T may enable a half-bridge with IN floating. Firmware cannot close this window. **OD-7, selected solution (Evans, review of #27): four external pull-downs, one on each of INH U (PB10), INH V (PB4), IN U (PA7) and IN V (PB6), 2.2 to 4.7 kOhm each.** This is the chosen solution, not one of several alternatives. The exact values are still to be checked against the schematic and the reset levels: on PB4 the pull-down must hold INH V below the IFX007T INH low threshold against the PB4 internal pull-up (DS12288 R_PU) and with the UCPD1 dead-battery Rd present; that is not checked here. Firmware cannot cover the window before `main()`; bench item B-RST stays open until the resistors are fitted and measured. Until then the motion image is not safe at reset by design.

Bench item **B-RST**: scope INH U, INH V, IN U, IN V across power-on, NRST and IWDG reset (motor supply on, motor disconnected first). Record the window length and the levels.

## 3. Commands

RPDO1 (unchanged layout): seq, op, stop. Opcodes as in `lift_iface.h` and `docs/ctl017_object_dictionary.md` (0x2010:02); `tests/ctl017/check_spec_opcodes.py` parses this table against the header:

| op | Name | Header constant |
|---|---|---|
| 0 | STOP | `CTL017_OP_STOP` |
| 1 | MOVE_TO_STOP | `CTL017_OP_MOVE_TO_STOP` |
| 2 | CLEAR_FAULT | `CTL017_OP_CLEAR_FAULT` |
| 3 | START_HOMING | `CTL017_OP_START_HOMING` |

Stops 0/1/2 = L1000/L1175/L1350, tolerance ±2 mm (D3).

### 3.1 cmd_result codes (D11)

| Code | Meaning |
|---|---|
| 0 | accepted (also the MOVE_TO_STOP no-op and every STOP) |
| 1 | stop id out of range |
| 2 | position invalid |
| 3 | fault active, inputs not settled, or current reading invalid |
| 4 | end switch active in the direction of travel |
| 5 | busy (a move, homing or stop is running) |
| 6 | recovery required (not homed): START_HOMING first |
| 8 | homing precondition: both end switches active, or Hall supply not OK |
| 9 | unknown op |
| 11 | motor power not present |
| 12 | heartbeat stale, link down, or the clock went backwards |
| 13 | not available: deploy configuration incomplete (section 6), or the operating-duty budget is used up (section 8) |
| 0x80 | no permit |

### 3.2 Admission order

MOVE_TO_STOP and START_HOMING check, in this order: configuration complete (13); inputs settled, blocking faults, current reading (3); idle (5); permit (0x80); link and clock (12); duty budget (13). F-2 (Evans, 17 Dec): a command without a valid permit answers 0x80, also right after a communication reset that left the heartbeat consumer stale; 12 is kept only for a stale link or clock while the permit is valid (`test_f2_no_permit_precedes_link`, `test_delayed_command_after_restart`, vcan `test_f2_no_permit_after_reset_communication`). Then MOVE_TO_STOP: homed (6), position valid (2), already at the stop (0, no-op), motor power (11), end switch in the direction (4). START_HOMING: both switches or Hall supply (8), motor power (11).

START_HOMING and MOVE_TO_STOP are blocked by any latched fault, F02 and F05 included (review item 7): the recovery from a Hall fault is CLEAR_FAULT, then START_HOMING. CLEAR_FAULT does not clear F05 while the Hall supply is still bad, and START_HOMING with a bad Hall supply answers 7. Clearing alone never restores the position (`test_hall_faults_block_homing`).

### 3.3 STOP and CLEAR_FAULT

STOP is never refused and works in every state, including with no permit, no link and no motor power. It discards the target. It never resumes anything.

CLEAR_FAULT clears what is no longer present: F03 if the current reading is valid and below the limit, F04 always, F07 if the link is up and no overrun or clock fault is pending, F08 if the lift is not moving. It never moves, never homes and never restores the position (the events that needed recovery already dropped `homed`).

### 3.4 No-op

MOVE_TO_STOP to the stop the lift is at (homed, position valid, within `stop_tol_um`) is accepted and nothing moves. "At" is decided from the Hall position: no stop sensors are assumed (section 5.5).

### 3.5 Accepted command and the permit generation

On acceptance the core stores the permit generation. Every tick of the run compares it: a different generation (a loss and a regrant between two ticks) stops the run like a loss. After any loss a new permit and a new command are needed. The RPDO1 keep-alive repeats the old seq and op; the base layer treats a repeat as a keep-alive, never as a new command, so nothing is replayed (`test_no_replay_after_regrant`).

## 4. Lift permit

CTL-017 is the final local gate. The STM32H723 base controller is the only producer and decides the permit (base stopped, both arms STOWED, D14). CTL-017 never evaluates arm pose or base motion.

### 4.1 Frame (contract values, Evans 15 Dec 2026, named parameters)

| Item | Value | Where |
|---|---|---|
| COB-ID | 0x410 (`CTL017_PERMIT_COB_ID`) | RPDO3, 0x1402:01 |
| length | exactly 6 bytes (`CTL017_PERMIT_FRAME_LEN`) | |
| byte 0 | flag u8, 1 = permit | |
| bytes 1..2 | producer boot identity u16 LE (low 16 bits of the I8 boot_id) | |
| bytes 3..4 | sequence u16 LE, +1 per frame | |
| byte 5 | reason u8, copied to 0x2104:02, never interpreted | |
| producer period | 50 ms | producer |
| freshness timeout | 200 ms default (`CTL017_PERMIT_TIMEOUT_DEFAULT_MS`), 0x1402:05 | not the 300 ms heartbeat time |

The lane H build refuses to compile if the RPDO3 mapping is not flag 8, boot 16, sequence 16, reason 8 bits (`_Static_assert` in `permit_transport.c`), and `CTL017_LIFT_MOTION=ON` without `CTL017_PERMIT_OD=ON` is a CMake error. No build or runtime switch disables the gate; without a transport the core sees an all-zero view (no permit).

### 4.2 Rules

1. No permit at boot. The first frame of a session is a baseline only; a grant needs a later frame with flag 1 whose sequence is forward of the last.
2. Forward = `(seq - last) mod 2^16` in 1..32767. Backwards = 32768..65535. 65535 to 0 is forward.
3. A repeated sequence (difference 0) never refreshes. A repeat with a flag other than 1 still withdraws.
4. A backwards sequence withdraws at once and becomes the new baseline.
5. Any length other than 6 withdraws (shorter and longer alike). The base CANopen layer would use the first bytes of a longer frame (`ctl017_permit_contract.md` section 5); the transport check rejects it before that matters.
6. Any flag other than 1 withdraws.
7. A boot identity change withdraws and starts a new session (baseline again). A delayed frame of the old boot then withdraws again.
8. Any NMT transition (detected as a change of the NMT epoch) withdraws and drops the baseline. Only frames received in OPERATIONAL count.
9. Stale: `timeout_ms` or more since the last refresh (199 ms valid, 200 and 201 ms stale at the default), or the clock went backwards. A timeout of 0 never grants. Review item 3: the transport expires the old permit before it handles a frame, and the node expires it on every clock update (RX and step), so a frame arriving at exactly last refresh + 200 ms finds the permit stale; it can only open a new generation, and the run accepted under the old generation stops (3.5). The board polls CAN before the step in each tick; `test_permit_expiry_before_refresh` (199/200/201 ms) and the board tests `motion_permit_expiry_rx_then_step_199/_200` (generation 0x2104:04 through `board_main.c`) cover it.
10. An SDO write to the permit object is aborted (0x08000021, local control) and never creates a permit.
11. Every grant after a loss increments `generation` (section 3.5).

### 4.3 Residual ambiguity of a 16-bit sequence

With a 50 ms period, 32768 frames take about 27 minutes. A producer that stays silent within one boot and comes back more than 32767 frames later looks backwards (rule 4): one frame is lost as a baseline, then it grants again. A stale replay of an old frame from the same boot whose sequence happens to be 1..32767 ahead of the last one would refresh. That replay needs a frame of this boot recorded earlier and is out of scope for a non-safety gate on a closed bus; the boot identity and the 200 ms timeout limit it. A full answer needs a 32-bit sequence or a MAC, which does not fit the 6-byte frame (owner item OD-5).

### 4.4 Delayed command after a restart (platform-sw #159, this side)

A command is accepted only while the transport reports a permit of the current session: at least two frames of the current boot, received after the last NMT transition, forward in sequence, the last one less than 200 ms old. After a producer boot change or any NMT transition, every command is refused with 0x80 until that holds again. A command frame delayed across a restart of the base controller is therefore refused unless the new boot has already granted. If the new boot grants within the delay window, the delayed command would be accepted: LiftCommand carries no boot identity. Closing that needs a boot identity (or a session counter) in LiftCommand: owner decision OD-5.

### 4.5 Loss while moving

Permit loss, or a generation change, during any active phase: INH low at once (row 5), target discarded, `cmd_result` 0x80 as the async result. Not a fault: no bit latches. The position stays valid (unless homing was running, which never set it). `test_permit_loss_in_every_state` covers move up, move down, homing down, homing back-off and the pause between back-off and down.

### 4.5 OD-5 proposal: LiftCommand v2 with producer boot identity (for Mohamed, platform-sw #159)

Status: proposal only. The default stays the current 3-byte RPDO1 layout (seq, op, stop); nothing in this draft switches it. The permit contract and the ROS/CAN contract are still proposed, and platform-fw #84 does not yet show a cyclic permit on the wire.

- Layout v2 (RPDO1, 6 bytes): byte 0 version = 2; byte 1 seq; byte 2 op (same codes as section 3); byte 3 stop; bytes 4..5 producer boot identity u16 LE, the same value as permit bytes 1..2.
- Negotiation: a new setting (proposed 0x2105:01 LiftCommand version, 1 = current layout, default; 2 = v2) written in PRE-OPERATIONAL only. With 2 selected, a 3-byte frame or a frame with byte 0 != 2 is refused (result 1) and refreshes nothing. No auto-detection.
- Session rule: a v2 command is admitted only if its boot identity equals the boot identity of the current permit session. A delayed command from an earlier producer boot is then refused (0x80) even after the new boot has granted, which closes the window described above.
- Producer restart (both layouts): boot-up heartbeat of the producer, a boot identity change or any NMT transition withdraws the permit and discards the accepted command and every pending or repeated command, before and after a new grant. The seq space starts again; the first command after the grant must be a new frame. (Current code: boot identity change and NMT transitions withdraw; the explicit producer boot-up heartbeat trigger is not implemented in this draft.)
- Consumer restart: the CTL-017 boot-up message and its unhomed, no-permit state tell the producer to start a new session.
- Mapping: seq is u8 wrapping; op and stop as in section 3; results as in 0x2010:03 plus 0x80 (no permit, F-2) and 12 (stale link with a valid permit).
- Acceptance vectors for integration: (1) v1 default unchanged, all current vcan tests; (2) v2 command with the current boot identity accepted; (3) v2 command with the previous boot identity after a new grant refused 0x80; (4) 3-byte frame with v2 selected refused 1; (5) producer boot-up heartbeat during a move: stop, INH low, 0x80 until a new grant; (6) a repeat of the last accepted command after a regrant is not executed.

## 5. States, homing and supervision

### 5.1 Wire states

| Core phase | Wire state |
|---|---|
| inputs not settled | INIT |
| MOVE | MOVING |
| HOME_BACKOFF, HOME_DOWN, and STOPPING between back-off and down | HOMING |
| STOPPING (other) | STOPPING |
| IDLE with a latched fault (core or monitor) | FAULT |
| IDLE, homed and position valid | IDLE |
| IDLE otherwise | UNHOMED |

### 5.2 Homing (D10, D4, D9)

| Start | Sequence |
|---|---|
| between the switches | drive down at `duty_homing_permille` until the lower switch closes |
| on the lower switch | drive up; once the switch opens, continue `backoff_um`; commanded stop; after standstill and `neutral_ms`, drive down to the switch |
| on the upper switch | drive down; when the upper switch opens, note the Hall count; at the lower switch, compare the stroke with `switch_distance_um` (±2 mm, D10); outside: F02, not homed |
| both switches active | refused, cmd_result 8, no motion |

At the lower switch edge the core asks the monitor for a reference at position 0 in direction down (`ctl017_monitor_reference_at`). The monitor takes it only if its reference contract (`docs/ctl017-monitor.md` 1.2.1) holds: directional, Hall-moved mark, at least `ref_min_run_counts` (0x2103:05) of run, no invalidating fault. After standstill the core sets `homed` only if the monitor reports `position_valid`. Stops are then positions above the switch: stop 0 at `stop_pos_um[0]` (at least 5 mm), stop 2 at most `switch_distance_um - 5 mm`.

An upper-switch activation while homing down (not started on it) is F02. During the back-off, an upper switch is F02.

### 5.3 Supervision during a run (priority order)

| Condition | Action | Latched | Position |
|---|---|---|---|
| clock backwards, loop overrun, link down (heartbeat 0x1016:01 node 0x01 300 ms, or bus-off) | INH low, result 12 | F07 | kept |
| permit invalid or generation changed | INH low, result 0x80 | none | kept |
| no keep-alive of the accepted command within the RPDO1 deadline (0x1400:05, 300 ms), armed only while running | INH low, result 12 | F07 (review item 5, OD 0x2010 F07 row) | kept |
| a monitor fault that was not latched at acceptance | INH low, result 3 | monitor's | monitor drops the reference |
| motor power lost | INH low, result 11 | none | kept |
| travel time over `distance / speed x factor + margin` | INH low, result 3 | F04 | invalid |
| current at or above `overcurrent_ma` for `overcurrent_ms` after `inrush_blank_ms`, or reading invalid | INH low, result 3 | F03 | invalid |
| Hall counts against the direction from the furthest point reached, `wrong_dir_counts` or more | INH low, result 3 | F02 | invalid |
| no Hall change for `stall_ms` after `hall_start_grace_ms` | INH low, result 3 | F02 | invalid |
| rate over `hall_window_ms` above the max, or below the min after the ramp | INH low, result 3 | F02 | invalid |
| MOVE: end switch in the direction of travel, or position lost | INH low, result 3 | F02 | invalid |

Losses win in STOPPING too (review item 4, `stopping_losses()`): during a commanded stop, an arrival or duty stop, or the homing pause, a permit loss or generation change (0x80), link loss (12, F07), keep-alive loss of the run's command or of a STOP accepted during it (12, F07), or motor supply loss (11) turns the stop abnormal at once: no brake, both INH low, homing continuation cancelled, latched until standstill. A new monitor fault cancels the homing continuation (3). Clock backwards and overrun latch F07 in every state. A repeated STOP cancels any continuation but never moves `phase_start`, so the F08 standstill deadline is fixed from the first stop (`test_loss_wins_in_stopping`, `test_repeated_stop_keeps_deadline`). Braking on a healthy commanded stop is required in the deploy configuration (`stop_mode_brake` true, `CTL017_CFG_DRIVE` otherwise). The brake is dynamic braking (both low sides on) while the column decelerates; it is not a static holding claim after the IFX007T is off or the internal cutoff has opened (owner question H-5).

Off-drive Hall edges (review item 6, #177): each Hall edge is judged against the output applied while it happened (the previous step's drive request), and the fresh count is checked before a MOVE or HOME is admitted. Any edge while both INH were low (idle, also before the standstill quiet time is over; abnormal coast; neutral before a reversal) invalidates the position (0x2104:09 counts it) and requires re-homing. Edges under a driven or braking output are expected. An abnormal stop at speed therefore always ends unhomed (`test_off_drive_hall_edges`).

Arrival: when the remaining distance in the direction of travel is at most `stop_lead_um` (braking distance, bench value), STOPPING with braking (row 6).

Keep-alive and results (review item 5). The node keeps the accepted command (seq, op, stop of the last MOVE, HOME or STOP that returned 0) apart from the last received one. Only a frame identical to the accepted command refreshes the keep-alive, and only while the run is busy; a repeat of a refused command (BUSY, no permit, ...) echoes its own result and refreshes nothing; a late repeat of the previously accepted command is ignored, never a new request. An asynchronous result (permit loss, link or keep-alive loss, supply loss, supervision fault, duty stop) is a one-shot event: it is applied once and only while the accepted run's seq is the last one received, so it never overwrites a later command's result (`test_keepalive_only_from_accepted`, `test_async_result_once`).

The heartbeat consumer and the bus-off state are base-branch logic (`link_ok`). The keep-alive deadline is the existing RPDO1 event timer; the core keeps its own last-keep-alive time while running.

### 5.4 Standstill and evidence (D6)

STOPPING ends when no Hall change was seen for `standstill_quiet_ms`. If that does not happen within `standstill_timeout_ms`: F08, INH low (braking ends), position invalid.

At confirmed standstill with the bridge off, any Hall edge (back-driven, pushed, noise) drops `homed` and the monitor reference (`test_hall_edge_at_rest`). So does every monitor fault, F05 Hall supply loss included, F03, F04, F08, and every node reset or watchdog reset (the core starts not homed). Recovery is only START_HOMING; CLEAR_FAULT restores nothing.

### 5.5 Inputs

Only inputs on the schematic: Hall counter (TIM5 on PB2/PC12, extended in the monitor), the two end switches, IS current, motor-power sense. The core does not use stop sensors. The monitor of the base branch still has an optional stop-sensor model (F09, `at_stop_id`, reference at a stop sensor; `docs/ctl017-monitor.md` lines 39 to 61): with no stop sensor wired that path is inactive. Removing it is outside lane H (report item).

### 5.6 Faults

| Bit | Fault | Raised by | Cleared by CLEAR_FAULT when |
|---|---|---|---|
| F01 | end switches inconsistent | monitor | monitor rule |
| F02 | Hall: jump, stall, wrong direction, rate, stroke, switch mismatch | monitor and core (via `ctl017_monitor_raise_f02`) | monitor rule |
| F03 | overcurrent or invalid current reading | core | reading valid and below the limit |
| F04 | travel timeout | core | always |
| F05 | Hall supply | monitor | monitor rule |
| F07 | supervision: link, overrun, clock | core | link up, no overrun |
| F08 | standstill not reached | core | not moving |
| F09 | two or more stop sensors | monitor (inactive without stop sensors) | monitor rule |

Faults latch; a power cycle clears them (D9).

## 6. Parameters

All volatile, written over SDO in PRE-OPERATIONAL, 0 = not set, no defaults. Until every deploy-required value is set and consistent, MOVE_TO_STOP and START_HOMING answer 13. 0x2104:08 shows the first missing group. Every value is TODO(Evans) for the real column; the host tests use synthetic values only.

| Group (0x2104:08) | Parameters | Check |
|---|---|---|
| 1 HALL | monitor Hall configuration (0x2101/0x2102: scale, edges, direction, jump limit, stops ordered) | `ctl017_monitor_hall_config_complete` |
| 2 GEOMETRY | `stop_pos_um[0..2]` (0x2100), `switch_distance_um` (0x2103:01), `stop_tol_um` (≤ 2 mm), `xcheck_tol_um`, `stop_lead_um` ≥ 0 | stop 0 ≥ 5 mm, stop 2 ≤ switch distance − 5 mm |
| 3 DRIVE | `duty_move_permille`, `duty_homing_permille` (1..1000), `ramp_ms` (0x2103:03), `neutral_ms` (0x2103:04), `move_speed_um_s`, `homing_speed_um_s` | non-zero |
| 4 SUPERVISION | `hall_window_ms`, `hall_start_grace_ms`, move and homing rate min < max, `stall_ms`, `wrong_dir_counts`, `travel_timeout_factor_pct` ≥ 100, `travel_timeout_margin_ms` | |
| 5 CURRENT | `isense_ma_per_v`, `isense_max_ma` (0x2102), `overcurrent_ma` ≤ max, `overcurrent_ms` | |
| 6 STANDSTILL | `standstill_quiet_ms` < `standstill_timeout_ms`, `sensor_debounce_ms` | |
| 7 SWITCHES | `end_switches_wired`, `backoff_um` (0x2103:02) < switch distance | |
| 8 REF | `ref_min_run_counts` (0x2103:05) | |
| 9 DUTY | `duty_supervisor` (0x2103:06: 1 on, 2 off); if on, `duty_window_s` (0x2103:07), `duty_on_max_s` (0x2103:08) ≤ window. Deploy profile: 1 only, and `duty_on_max_s` < window (review item 8) | |
| 10 KEEPALIVE | RPDO1 deadline 0x1400:05 | non-zero |
| 11 DRIVER | not a parameter: the board's bridge driver (TIM3/TIM4 PWM) failed to initialise or start (review item 10). Sticky until reset; motion commands get 13, INH and IN stay GPIO low | board sets it |

The SDO validator refuses out-of-range writes at once (`ctl017_motion_params_valid`): duty above 1000, duty supervisor above 2, on-time above the window, stop 0 under 5 mm, stop 2 within 5 mm of the switch.

Geometry (OD-2): L1000 to L1350 spans the full 350 mm nominal stroke, so the two 5 mm offsets need 360 mm between the switches. A shorter switch distance fails group 2 (`test_config_inconsistent`). The range is not shortened and the offsets are not dropped.

Board parameters (deploy profile, compile time): `BOARD_IFX_PWM_HZ` (IFX007T PWM frequency, required), `BOARD_CO_PERMIT_MS` (0x1402:05, required with the permit object), `CTL017_IWDG_TIMEOUT_MS` (default 100).

## 7. Clock, loop and watchdog

- One clock: the node extends the board's 32-bit `HAL_GetTick()` to 64 bits once per call (`ctl017_clock_update`). Every elapsed-time check in the core and the transport uses it. A step of more than 2^31 ms is time going backwards: the clock holds, sets `backwards` for that update and resyncs. The node latches the backwards step (`clock_back_latched`) from whichever call saw it (RX or step) until the end of the next motion step, so a discontinuity first seen by `ctl017_node_rx()` still reaches the core in that tick (review item 3, `test_clock_backwards_seen_in_rx`). The transport withdraws the permit, the core stops with F07 and refuses commands with 12 for that tick (0x80 if the permit is already gone, F-2). Tested across the 32-bit wrap with a full homing and move (`test_clock_wrap_in_node`) and backwards (`test_clock_backwards_in_node`).
- Loop overrun: the SysTick handler counts ticks; the loop reports an overrun if more than one tick passed since the last step. The core stops with F07.
- IWDG: LSI 32 kHz, prescaler 4, reload 799 → 100 ms nominal, 94.1 ms at LSI 34 kHz, 108.5 ms at LSI 29.5 kHz (DS12288 Rev 6 Table 63). Started after the PWM init, refreshed once per completed loop. After an IWDG reset the pins go through rows 1a then 1b (section 2.1): INH is not held low by the MCU until `board_bridge_safe_early()` runs (`motion_reset_state_after_iwdg`). The core starts not homed after every reset. TODO(Evans): reset path, see OD-7 and bench item B-RST; no hardware run in this package.

## 8. Operating-duty supervisor (OD-4)

The DOLD column's operating duty is not known here. 0x2103:06 forces a choice: 2 = off (owner's responsibility), 1 = on with a rolling window. When on, driven time is counted in 60 buckets over `duty_window_s`. At `duty_on_max_s` the run ends with a commanded stop (async result 13, not a fault) and new moves get 13 until the window has room. "No artificial speed limit" (27 Oct 2026) is kept: the supervisor limits on-time, not speed.

Review item 8:
- Deploy profile (`BOARD_PROFILE_DEPLOY`, `ctl017_motion_core_set_deploy()`): 2 = off is refused (13, `CTL017_CFG_DUTY`), and so is `duty_on_max_s` ≥ `duty_window_s` (100 %). The monitor-fixture profile and the host tests still accept 2.
- Conservative count: each step charges the whole time since the previous step to the output applied in it (a delayed loop is charged in full), and braking (INH high, both low sides on) counts as on-time. The budget is checked before the output is computed, so the step that would use it up never drives. Homing is not exempt.
- Reset: the history is in RAM and lost at every reset (boot, node reset, watchdog). The core then assumes the whole budget was just used and requires a full `duty_window_s` of cooldown before the first motion, homing included (13 until then).
- The window and budget stay owner parameters (OD-4). DOLD family data is not a verified rating of the purchased unit.
Tests: `test_duty_supervisor`, `test_duty_conservative`, `test_duty_deploy_rules`.

## 9. Not covered

- No hardware run and no Renode. The motion image cross-compiles with `arm-none-eabi-gcc` (monitor_fixture profile). The board port's behaviour is checked against the fake HAL only.
- The reset window before `main()` (section 2.1, OD-7, B-RST).
- Stopping distance, load hold (T22/D16), Hall calibration, current-sense scale, divider measurement: bench items.
- The stop chain (D13) and the motor-power sense hardware (OD-3).

## 10. Traceability

| Requirement | Code | Test |
|---|---|---|
| D3 stops 0/1/2 ±2 mm | `phase_move`, `at_stop`, config group 2 | `test_all_six_moves_and_noop` |
| D4/D10 homing at the lower switch, stroke check ±2 mm | `cmd_home`, `phase_backoff`, `phase_home_down` | `test_home_between_switches`, `test_home_on_lower_switch`, `test_home_on_upper_switch_stroke_check`, `test_home_both_switches` |
| D6 evidence: Hall at rest, faults, resets invalidate | `core_step` Hall tracking, `lose_position` | `test_hall_edge_at_rest`, `test_f05_homing_recovers`, `test_stall_invalidates_position`, `test_overcurrent`, `test_core_invalidates_without_monitor` (the core alone, the monitor keeps `position_valid`) |
| D9 faults latch, CLEAR_FAULT restores nothing | `core_clear` | `test_overcurrent`, `test_travel_timeout`, `test_heartbeat_missing` |
| D11 cmd_result codes | `admit_common`, `cmd_move`, `cmd_home` | `test_move_refusals`, `test_home_needs_permit_and_power`, `test_config_incomplete_refuses` |
| D12 link loss stops (heartbeat, keep-alive, bus-off) | `supervise_common` | `test_keepalive_missing`, `test_heartbeat_missing`, `test_heartbeat_and_keepalive_stop` |
| D14 permit, no replay | `permit_transport.c`, generation check | `test_permit_transport` (all), `test_permit_loss_in_every_state`, `test_no_replay_after_regrant`, `test_sdo_write_never_permits` |
| D20 reason copied | 0x2104:02 | `test_reason_and_diagnostics` |
| OD-1 commanded stop brakes, abnormal coasts | `compute_drive` | `test_stop_in_every_state`, `test_brake_only_when_allowed` |
| OD-2 geometry 360 mm | `ctl017_motion_config_check` | `test_config_inconsistent` |
| OD-4 operating duty | `duty_*` | `test_duty_supervisor`, `test_duty_conservative`, `test_duty_deploy_rules` |
| one clock, wrap, backwards | `mono_clock.h` | `test_clock`, `test_clock_wrap_in_node`, `test_clock_backwards_in_node` |
| overrun, watchdog | board port, `board_iwdg.h` | `test_overrun_in_node`, `test_board_iwdg`, `motion_image_safe_start` |
| truth table | `ifx007t_drive.h`, `compute_drive`, `hbridge_apply` | `test_truth_table_rows`, `test_ramp_and_neutral`, `motion_image_safe_start` |
| reset levels, early safe state, PB4_PUPEN report | `board_bridge_safe_early`, 0x2104:11/12 | `motion_reset_state_normal_boot`, `motion_reset_state_after_iwdg`, `motion_pb4_pupen_diag`, `motion_pb4_pupen_cat4_set`, `motion_pb4_pupen_cat4_clear`; window before `main()`: OD-7, B-RST |
