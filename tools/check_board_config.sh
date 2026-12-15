#!/bin/sh
# SPDX-License-Identifier: MIT
# Compiles board_main.c against the host fake HAL with the given defines and
# checks the result: expect "OK" for a clean compile, otherwise a text that
# must appear in the compiler's #error output.
#   check_board_config.sh CC EXPECT [DEFINE ...]
set -u
cc=$1; expect=$2; shift 2
root=$(cd "$(dirname "$0")/.." && pwd)
defs=""
for d in "$@"; do defs="$defs -D$d"; done
inc="-I$root/tests/ctl017_board/fake_hal -I$root/firmware/ctl017/board/nucleo_g474re"
for m in canopen iface monitor outputs app; do inc="$inc -I$root/firmware/ctl017/$m/include"; done
out=$($cc -std=c11 -Wall -Wextra -Werror -fsyntax-only $inc $defs "$root/firmware/ctl017/board/nucleo_g474re/board_main.c" 2>&1)
rc=$?
if [ "$expect" = "OK" ]; then
  [ $rc -eq 0 ] && { echo "PASS compiles"; exit 0; }
  echo "FAIL: expected a clean compile"; echo "$out"; exit 1
fi
if [ $rc -ne 0 ] && printf '%s' "$out" | grep -q "#error" && printf '%s' "$out" | grep -qF "$expect"; then
  echo "PASS stopped with: $expect"; exit 0
fi
echo "FAIL: expected #error containing '$expect' (rc=$rc)"; echo "$out"; exit 1
