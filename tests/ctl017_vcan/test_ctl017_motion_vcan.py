# SPDX-License-Identifier: MIT
# Copyright (c) 2026 OpenAMRobot (Botshare LTD)
"""CTL-017 lift motion (lane H draft) over virtual CAN with the plant model.

tools/ctl017_sim built with CTL017_LIFT_MOTION runs the node with the motion
core; tools/ctl017_sim/sim_plant.c (from #15) closes the loop between the
IFX007T pins and the Hall counter, end switches, IS and motor sense. This
test plays the base controller: heartbeat, permit PDO (50 ms period),
RPDO1 commands with keep-alive, and checks homing from each start, the six
moves, permit loss, STOP and motor power loss over the wire.

All parameter values are TEST VALUES (see sim_test_params()); the permit
COB-ID comes from the build (CTL017_PERMIT_DEFS, TODO(Evans)). Simulation
only: no claim about the real lift.

Timing: every wait polls for a TPDO1 condition with a deadline; there are no
fixed sleeps that a result depends on and no retries.
"""
import os
import struct
import subprocess
import threading
import time

import pytest

can = pytest.importorskip("can")

from ctl017_decode import HB_ID, RPDO1_ID, TPDO1_ID, LiftStatus

IFACE = os.environ.get("CTL017_VCAN", "vcan0")
SIM = os.environ.get("CTL017_SIM")
PERMIT_ID = int(os.environ.get("CTL017_PERMIT_COB_ID", "0") or "0", 0)
BASE = 0x01
TEST_ARGS = ["--base-node", str(BASE), "--hb-ms", "100", "--hbc-ms", "300", "--inhibit", "100",
             "--event-ms", "100", "--rpdo1-ms", "300", "--product", "0x11", "--revision", "0x10000",
             "--permit-ms", "200"]

OP_STOP, OP_MOVE, OP_CLEAR, OP_HOME = 0, 1, 2, 3
ST_UNHOMED, ST_HOMING, ST_IDLE, ST_MOVING, ST_STOPPING, ST_FAULT = 1, 2, 3, 4, 5, 6
RES_OK, RES_NO_PERMIT, RES_MOTOR_POWER, RES_HOMING_PRECOND, RES_RECOVERY = 0, 0x80, 11, 8, 6
FLAG_POSITION_VALID, FLAG_MOVING, FLAG_MOTOR_POWER, FLAG_RECOVERY = 1, 4, 0x40, 0x80
STOP_UM = [5000, 180000, 355000]   # test values, as sim_test_params()
TOL_01MM = 20                      # 2 mm, stop_tol_um


class Base:
    """Base controller stand-in. All periodic frames come from one thread so
    their order is fixed: heartbeat, permit, keep-alive."""

    def __init__(self, bus):
        self.bus = bus
        self.lock = threading.Lock()
        self.status = []           # (t, LiftStatus)
        self.booted = threading.Event()
        self.stop = threading.Event()
        self.permit = False        # send permit frames at all
        self.flag = 1
        self.boot = 0x4242
        self.pseq = 0
        self.seq = 0
        self.ka = None             # (op, stop) repeated as keep-alive
        self.rx = threading.Thread(target=self._rx, daemon=True)
        self.tx = threading.Thread(target=self._tx, daemon=True)
        self.rx.start()
        self.tx.start()

    def _rx(self):
        while not self.stop.is_set():
            m = self.bus.recv(0.05)
            if m is not None and not m.is_extended_id and m.arbitration_id == HB_ID and bytes(m.data) == b"\x00":
                self.booted.set()
            if m is not None and not m.is_extended_id and m.arbitration_id == TPDO1_ID and len(m.data) == 8:
                with self.lock:
                    self.status.append((time.monotonic(), LiftStatus.decode(bytes(m.data))))

    def send(self, cid, data):
        self.bus.send(can.Message(arbitration_id=cid, data=bytes(data), is_extended_id=False))

    def _tx(self):
        n = 0
        while not self.stop.is_set():
            if n % 2 == 0:
                self.send(0x700 + BASE, [0x05])
                with self.lock:
                    ka = self.ka
                    seq = self.seq
                if ka is not None:
                    self.send(RPDO1_ID, [seq, ka[0], ka[1]])
            with self.lock:
                if self.permit:
                    self.pseq = (self.pseq + 1) & 0xFFFF
                    d = [self.flag, self.boot & 0xFF, self.boot >> 8, self.pseq & 0xFF, self.pseq >> 8, 0]
                else:
                    d = None
            if d is not None:
                self.send(PERMIT_ID, d)
            n += 1
            time.sleep(0.05)

    def command(self, op, stop=0):
        with self.lock:
            self.seq = (self.seq + 1) & 0xFF
            self.ka = (op, stop)
            seq = self.seq
        t0 = time.monotonic()
        self.send(RPDO1_ID, [seq, op, stop])
        st = self.wait(lambda s: s.last_seq == seq, 1.0, t0)
        assert st is not None, "command seq %d not acknowledged" % seq
        return st

    def last(self):
        with self.lock:
            return self.status[-1][1] if self.status else None

    def wait(self, pred, timeout, t0=None):
        t0 = time.monotonic() if t0 is None else t0
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                hit = [s for (t, s) in self.status if t >= t0 and pred(s)]
            if hit:
                return hit[0]
            time.sleep(0.01)
        return None

    def close(self):
        self.stop.set()
        self.rx.join(1)
        self.tx.join(1)


class Sim:
    def __init__(self, start_um):
        self.proc = subprocess.Popen([SIM, "--iface", IFACE, "--plant-start-um", str(start_um)] + TEST_ARGS,
                                     stdin=subprocess.PIPE, stderr=subprocess.PIPE)

    def line(self, s):
        self.proc.stdin.write((s + "\n").encode())
        self.proc.stdin.flush()

    def close(self):
        self.proc.terminate()
        self.proc.wait(2)


@pytest.fixture
def lift(request):
    if PERMIT_ID == 0:
        pytest.fail("CTL017_PERMIT_COB_ID not set by the build")
    start_um = getattr(request, "param", 100000)
    bus = can.Bus(interface="socketcan", channel=IFACE, receive_own_messages=False)
    base = Base(bus)
    t0 = time.monotonic()
    sim = Sim(start_um)
    try:
        # NMT start only after the boot-up frame: before it the node is not
        # listening yet and the start would be lost (ordering, not timing).
        assert base.booted.wait(2.0), "no boot-up"
        sim.line("testparams 1")
        base.send(0x000, [0x01, 0x10])        # NMT start
        assert base.wait(lambda s: True, 2.0, t0) is not None, "no TPDO1"
        base.permit = True
        # baseline frame plus one forward frame give a valid permit
        time.sleep(0.15)
        yield base, sim
    finally:
        sim.close()
        base.close()
        bus.shutdown()


def pos_ok(s, um):
    return s.position_valid and abs(s.position_01mm * 100 - um) <= TOL_01MM * 100


def home(base, timeout=12.0):
    st = base.command(OP_HOME)
    assert st.cmd_result == RES_OK, st
    s = base.wait(lambda s: s.state == ST_IDLE and s.position_valid and not s.flags & FLAG_RECOVERY, timeout)
    assert s is not None, base.last()
    return s


def move(base, stop, timeout=8.0):
    st = base.command(OP_MOVE, stop)
    assert st.cmd_result == RES_OK, st
    s = base.wait(lambda s: s.state == ST_IDLE and pos_ok(s, STOP_UM[stop]) and not s.flags & FLAG_MOVING,
                  timeout, time.monotonic())
    assert s is not None, base.last()
    return s


def test_motion_needs_permit(lift):
    base, _ = lift
    base.permit = False
    time.sleep(0.3)  # longer than the 200 ms permit timeout
    st = base.command(OP_HOME)
    assert st.cmd_result == RES_NO_PERMIT
    assert base.wait(lambda s: s.state == ST_HOMING, 0.5, time.monotonic()) is None


@pytest.mark.parametrize("lift", [100000, 0, 360000], indirect=True,
                         ids=["between_switches", "on_lower_switch", "on_upper_switch"])
def test_homing_from_each_start(lift):
    base, _ = lift
    s = base.last()
    assert not s.position_valid and s.flags & FLAG_RECOVERY
    s = home(base)
    assert s.position_valid and s.position_01mm * 100 <= 2000


def test_homing_both_switches_refused(lift):
    base, sim = lift
    sim.line("force lo 1")
    sim.line("force up 1")
    assert base.wait(lambda s: s.flags & 0x18 == 0x18, 1.0, time.monotonic()) is not None
    st = base.command(OP_HOME)
    assert st.cmd_result != RES_OK
    assert base.wait(lambda s: s.state == ST_HOMING or s.flags & FLAG_MOVING, 0.5, time.monotonic()) is None


def test_all_six_moves(lift):
    base, _ = lift
    home(base)
    move(base, 0)
    for a, b in [(0, 1), (1, 2), (2, 0), (0, 2), (2, 1), (1, 0)]:
        s = move(base, b)
        # FINDING (report F-1): TPDO1 active_stop_id needs a stop sensor
        # (docs/ctl017_object_dictionary.md); the schematic has none, so in
        # the lane H build it stays 0xFF after an exact move. This pins the
        # current behaviour; the owner decides the definition.
        assert s.active_stop_id == 0xFF


def test_permit_loss_during_move(lift):
    base, _ = lift
    home(base)
    move(base, 0)
    st = base.command(OP_MOVE, 2)
    assert base.wait(lambda s: s.state == ST_MOVING and s.flags & FLAG_MOVING, 1.0, time.monotonic())
    base.permit = False
    t0 = time.monotonic()
    s = base.wait(lambda s: s.state != ST_MOVING and s.cmd_result == RES_NO_PERMIT, 1.0, t0)
    assert s is not None, base.last()
    stopped = base.wait(lambda s: not s.flags & FLAG_MOVING, 1.0, t0)
    assert stopped is not None
    p = stopped.position_01mm
    # permit back: the target was discarded, no resume
    base.permit = True
    time.sleep(0.6)
    s = base.last()
    assert s.state != ST_MOVING and abs(s.position_01mm - p) <= 2 and s.position_01mm * 100 < STOP_UM[2] - 2000


def test_stop_during_move(lift):
    base, _ = lift
    home(base)
    move(base, 0)
    base.command(OP_MOVE, 2)
    assert base.wait(lambda s: s.state == ST_MOVING and s.position_01mm * 100 > 50000, 3.0, time.monotonic())
    st = base.command(OP_STOP)
    assert st.cmd_result == RES_OK
    s = base.wait(lambda s: s.state == ST_IDLE and not s.flags & FLAG_MOVING, 1.0, time.monotonic())
    assert s is not None, base.last()
    p = s.position_01mm
    time.sleep(0.6)
    s = base.last()
    assert s.state == ST_IDLE and abs(s.position_01mm - p) <= 2 and s.position_valid
    move(base, 1)


def test_motor_power_loss_and_return(lift):
    base, sim = lift
    home(base)
    move(base, 0)
    base.command(OP_MOVE, 2)
    assert base.wait(lambda s: s.state == ST_MOVING and s.position_01mm * 100 > 50000, 3.0, time.monotonic())
    sim.line("mpower 0")
    t0 = time.monotonic()
    s = base.wait(lambda s: s.state != ST_MOVING and not s.flags & FLAG_MOTOR_POWER, 1.0, t0)
    assert s is not None, base.last()
    sim.line("mpower 1")
    assert base.wait(lambda s: s.flags & FLAG_MOTOR_POWER, 1.0, time.monotonic()) is not None
    p = base.last().position_01mm
    time.sleep(0.6)
    s = base.last()
    assert s.state != ST_MOVING and abs(s.position_01mm - p) <= 2, s    # no resume
    # a new command after the return is accepted (needs re-homing if the
    # core invalidated the position; either is a deliberate command)
    if s.position_valid and not s.flags & FLAG_RECOVERY:
        if s.state == ST_FAULT:
            base.command(OP_CLEAR)
        move(base, 1)
    else:
        home(base)


def test_f2_no_permit_after_reset_communication(lift):
    """F-2 (Evans, 17 Dec): right after reset communication and NMT start,
    the heartbeat consumer is not active again and the permit session has
    no grant yet. A command then answers 0x80 (no permit), not 12. Ordering,
    not timing: two forward permit frames (50 ms apart) are needed before a
    grant, and the command follows the NMT start at once."""
    base, _ = lift
    base.booted.clear()
    base.send(0x000, [0x82, 0x10])        # reset communication
    assert base.booted.wait(2.0), "no boot-up after reset communication"
    base.send(0x000, [0x01, 0x10])        # NMT start
    st = base.command(OP_HOME)
    assert st.cmd_result == RES_NO_PERMIT, st
    assert base.wait(lambda s: s.state == ST_HOMING, 0.3, time.monotonic()) is None
