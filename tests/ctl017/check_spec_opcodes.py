#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check that the opcode table of docs/safety/lift-motion.md section 3, the
0x2010:02 description in docs/ctl017_object_dictionary.md and the EDS all
agree with the CTL017_OP_* constants of lift_iface.h (review item 1)."""
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def read(rel):
    with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
        return f.read()


def header_ops():
    ops = {}
    for m in re.finditer(r"#define\s+CTL017_OP_([A-Z_]+)\s+(\d+)u?", read("firmware/ctl017/iface/include/ctl017/lift_iface.h")):
        ops[m.group(1)] = int(m.group(2))
    return ops


def spec_ops():
    text = read("docs/safety/lift-motion.md")
    sec = re.search(r"^## 3\. Commands\n(.*?)^## 4\.", text, re.S | re.M)
    if not sec:
        raise SystemExit("spec: section 3 not found")
    rows = re.findall(r"^\|\s*(\d+)\s*\|\s*([A-Z_]+)\s*\|\s*`CTL017_OP_([A-Z_]+)`\s*\|", sec.group(1), re.M)
    out = {}
    for num, name, const in rows:
        if name != const:
            raise SystemExit("spec: row %s names %s but cites CTL017_OP_%s" % (num, name, const))
        out[name] = int(num)
    # Prose such as "START_HOMING = 2" anywhere in section 3 must agree too.
    for name, num in re.findall(r"\b([A-Z][A-Z_]+)\s*=\s*(\d+)\b", sec.group(1)):
        if name in out and out[name] != int(num):
            raise SystemExit("spec: prose says %s = %s, table says %d" % (name, num, out[name]))
    return out


def inline_ops(text, what):
    m = re.search(r"\(?0 STOP, 1 MOVE_TO_STOP, (\d) ([A-Z_]+), (\d) ([A-Z_]+)\)?", text)
    if not m:
        raise SystemExit("%s: op description not found" % what)
    return {"STOP": 0, "MOVE_TO_STOP": 1, m.group(2): int(m.group(1)), m.group(4): int(m.group(3))}


def main():
    hdr = header_ops()
    want = {k: hdr[k] for k in ("STOP", "MOVE_TO_STOP", "CLEAR_FAULT", "START_HOMING")}
    fails = 0
    for what, got in (("lift-motion.md section 3", spec_ops()),
                      ("ctl017_object_dictionary.md", inline_ops(read("docs/ctl017_object_dictionary.md"), "od")),
                      ("ctl017.eds", inline_ops(read("docs/ctl017.eds"), "eds"))):
        if got != want:
            print("FAIL %s: %s != header %s" % (what, sorted(got.items()), sorted(want.items())))
            fails += 1
        else:
            print("PASS %s" % what)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
