# SPDX-License-Identifier: MIT
# Copyright (c) 2026 OpenAMRobot (Botshare LTD)
"""CTL-017 lift node monitor over virtual CAN.

The base controller (python-can) configures the node by SDO, starts it and
reads status while the test drives the simulated board inputs through the
harness stdin: sensor sequences, Hall noise, Hall jumps, CAN loss, bus-off
and malformed frames. No motion module: moves answer "not available" (13).
All parameter values are test values, not proposals for the DOLD lift.
"""
import os
import struct
import subprocess
import time

import pytest

can = pytest.importorskip("can")

from ctl017_decode import RPDO1_ID, RPDO2_ID, SDO_RX, SDO_TX, TPDO1_ID, TPDO2_ID, EMCY_ID, \
    LiftStatus, LiftStatus2, FLAG_POSITION_VALID, FLAG_AT_STOP, FLAG_FAULT_PRESENT, FLAG_MOTOR_POWER
from test_ctl017_vcan import BASE, IFACE, SIM, TEST_ARGS, Master

RESULT_NOT_AVAILABLE = 13

# (index, sub, value, size): test geometry 1 count = 0.1 mm, stops 100/275/450 mm.
PARAMS = [
    (0x2100, 1, 100000, 4), (0x2100, 2, 275000, 4), (0x2100, 3, 450000, 4),
    (0x2101, 1, 100000, 4), (0x2101, 3, 2000, 4), (0x2101, 4, 3000, 4),
    (0x2101, 26, 5, 2), (0x2101, 27, 50, 2), (0x2101, 29, 1, 1),
    (0x2102, 1, 4, 1), (0x2102, 2, 1, 1), (0x2102, 3, 20, 2),
    (0x2102, 4, 2000, 2), (0x2102, 5, 500, 2), (0x2102, 6, 5000, 2),
    (0x2102, 7, 10000, 4), (0x2102, 8, 18000, 2), (0x2102, 9, 32000, 2), (0x2102, 10, 20000, 2),
]


class Node(Master):
    def __init__(self, bus, proc):
        super().__init__(bus)
        self.proc = proc

    def inp(self, line):
        self.proc.stdin.write((line + "\n").encode())
        self.proc.stdin.flush()

    def sdo_write(self, index, sub, value, size, timeout=1.0):
        t0 = time.monotonic()
        cmd = 0x23 | ((4 - size) << 2)
        self.send(SDO_RX, [cmd, index & 0xFF, index >> 8, sub] + list(struct.pack("<I", value)))
        return self.wait_for(SDO_TX, lambda d: (d[1] | (d[2] << 8)) == index and d[3] == sub,
                             timeout, t0)

    def status(self, pred=lambda s: True, timeout=1.0):
        t0 = time.monotonic()
        d = self.wait_for(TPDO1_ID, lambda d: pred(LiftStatus.decode(d)), timeout, t0)
        return None if d is None else LiftStatus.decode(d)

    def status2(self, pred=lambda s: True, timeout=1.0):
        t0 = time.monotonic()
        d = self.wait_for(TPDO2_ID, lambda d: pred(LiftStatus2.decode(d)), timeout, t0)
        return None if d is None else LiftStatus2.decode(d)

    def cmd(self, seq, op, stop=0):
        self.send(RPDO1_ID, [seq, op, stop])

    def qualify(self, k, counts=20):
        """Reference contract (docs/ctl017-monitor.md 1.2.1): drive the Hall
        counter, then let stop sensor k become active while it still moves,
        so the debounced edge is a qualifying reference mark."""
        self.inp("ramp %d %d" % (counts, abs(counts)))
        time.sleep(0.012)
        self.inp("stop %d 1" % k)
        return self.status(lambda s: s.position_valid, 1.0)


@pytest.fixture
def node():
    bus = can.Bus(interface="socketcan", channel=IFACE, receive_own_messages=False)
    proc = subprocess.Popen([SIM, "--iface", IFACE] + TEST_ARGS, stdin=subprocess.PIPE,
                            stderr=subprocess.PIPE)
    n = Node(bus, proc)
    try:
        time.sleep(0.3)
        for (i, s, v, z) in PARAMS:
            d = n.sdo_write(i, s, v, z)
            assert d is not None and d[0] == 0x60, "SDO write %04x:%d refused" % (i, s)
        n.inp("isense 500")
        n.inp("supply 2400")
        n.send(0x000, [0x01, 0x10])
        assert n.status(timeout=1.0) is not None
        yield n
    finally:
        proc.terminate()
        proc.wait(2)
        n.close()
        bus.shutdown()


def test_stationary_edge_no_reference(node):
    node.inp("stop 1 1")
    time.sleep(0.3)
    st = node.status()
    assert not st.position_valid and st.active_stop_id == 0xFF


def test_reference_and_position(node):
    st = node.status()
    assert not st.position_valid
    st = node.qualify(1)
    assert st is not None
    st = node.status(lambda s: s.flags & FLAG_AT_STOP, 1.0)
    assert st is not None and abs(st.position_01mm - 2750) <= 15
    assert st.active_stop_id == 1 and (st.flags & FLAG_AT_STOP)
    assert st.flags & FLAG_MOTOR_POWER
    s2 = node.status2()
    assert s2.inputs & 0x07 == 0x02 and s2.inputs & 0x10
    assert s2.motor_current_ma == 0


def test_sensor_sequence_up(node):
    assert node.qualify(0) is not None
    node.inp("stop 0 0")
    node.inp("ramp 1750 400")
    time.sleep(0.45)
    node.inp("stop 1 1")
    st = node.status(lambda s: s.active_stop_id == 1, 1.5)
    assert st is not None and st.position_valid and abs(st.position_01mm - 2750) <= 30
    assert not (st.flags & FLAG_FAULT_PRESENT)


def test_impossible_sequence_faults(node):
    assert node.qualify(0) is not None
    node.inp("stop 0 0")
    node.inp("ramp 50 50")
    time.sleep(0.1)
    node.inp("stop 2 1")
    st = node.status(lambda s: s.flags & FLAG_FAULT_PRESENT, 1.0)
    assert st is not None and st.state == 6 and not st.position_valid
    assert node.wait_for(EMCY_ID, lambda d: d[0] == 0x02 and d[1] == 0xFF, 1.0, 0) is not None


def test_two_stops_f09(node):
    node.inp("stop 0 1")
    node.inp("stop 1 1")
    s2 = node.status2(lambda s: s.aux_flags & 0x01, 1.0)
    assert s2 is not None and (s2.faults & 0x100)
    node.cmd(1, 2)  # CLEAR_FAULT while present
    assert node.status(lambda s: s.last_seq == 1 and s.cmd_result == 7, 1.0) is not None
    node.inp("stop 1 0")
    time.sleep(0.05)
    node.cmd(2, 2)
    st = node.status(lambda s: s.last_seq == 2, 1.0)
    assert st is not None and st.cmd_result == 0 and not (st.flags & FLAG_FAULT_PRESENT)


def test_hall_noise_and_jump(node):
    assert node.qualify(0) is not None
    time.sleep(0.2)
    st = node.status(lambda s: s.position_valid, 1.0)
    node.inp("noise 300")
    time.sleep(0.7)
    st2 = node.status()
    assert st2.position_valid and st2.position_01mm == st.position_01mm
    assert not (st2.flags & FLAG_FAULT_PRESENT)
    node.inp("hall 500")
    st3 = node.status(lambda s: s.flags & FLAG_FAULT_PRESENT, 1.0)
    assert st3 is not None and not st3.position_valid
    d = node.sdo_read(0x2300, 6)
    assert d is not None and struct.unpack("<I", d[4:8])[0] == 1


def test_move_not_available_and_seq(node):
    node.cmd(5, 1, 2)
    st = node.status(lambda s: s.last_seq == 5, 1.0)
    assert st is not None and st.cmd_result == RESULT_NOT_AVAILABLE
    node.cmd(5, 1, 1)  # same seq, other content
    st = node.status(lambda s: s.last_seq == 5 and s.cmd_result == 10, 1.0)
    assert st is not None
    node.cmd(6, 1, 7)
    assert node.status(lambda s: s.last_seq == 6 and s.cmd_result == 1, 1.0) is not None
    node.cmd(7, 0)
    assert node.status(lambda s: s.last_seq == 7 and s.cmd_result == 0, 1.0) is not None
    node.send(RPDO1_ID, [8, 1])  # short: not processed
    time.sleep(0.2)
    assert node.status().last_seq == 7


def test_aux_outputs_and_can_loss(node):
    s2 = node.status2()
    assert s2.aux_flags & 0x06 == 0x04  # boot: light off, Getac on
    node.send(RPDO2_ID, [1, 80, 0])
    assert node.status2(lambda s: s.aux_flags & 0x06 == 0x02, 1.0) is not None
    node.send(RPDO2_ID, [1, 101, 1])  # out of range: refused
    time.sleep(0.2)
    assert node.status2().aux_flags & 0x06 == 0x02
    node.heartbeat = False
    assert node.status2(lambda s: s.aux_flags & 0x06 == 0x04, 1.5) is not None
    node.heartbeat = True
    time.sleep(0.4)
    assert node.status2().aux_flags & 0x06 == 0x04  # needs a fresh request
    node.send(RPDO2_ID, [1, 20, 1])
    assert node.status2(lambda s: s.aux_flags & 0x06 == 0x06, 1.0) is not None


def test_bus_off_defaults(node):
    node.send(RPDO2_ID, [1, 50, 0])
    assert node.status2(lambda s: s.aux_flags & 0x06 == 0x02, 1.0) is not None
    node.inp("busoff 1")
    time.sleep(0.1)
    node.inp("busoff 0")
    assert node.status2(lambda s: s.aux_flags & 0x06 == 0x04, 1.0) is not None
    d = node.sdo_read(0x2300, 9)
    assert d is not None and struct.unpack("<I", d[4:8])[0] == 1
