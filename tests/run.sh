#!/usr/bin/env bash
# Gnimu-CAN - vehicle CAN telemetry over BLE
# Copyright (C) 2026 Chris Halstead
# SPDX-License-Identifier: GPL-3.0-or-later

# Builds and runs every host test: tests/test_*.cpp against GnimuOBD/src/core,
# then checks the Mode 0x01 decoders' PIDs against the frame spec.
# Each test runs twice: a plain build (closest to the firmware's codegen) and
# one under AddressSanitizer + UndefinedBehaviorSanitizer, where the first
# finding fails the run. gnu++20 is the oldest standard the code may assume
# (designated initializers); the firmware itself builds with gnu++2b.
set -euo pipefail
cd "$(dirname "$0")"
out="${TMPDIR:-/tmp}/gnimuobd-tests"
mkdir -p "$out"
flags=(-std=gnu++20 -Wall -Wextra -Werror -O1)
sanitize=(-g -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
for t in test_*.cpp; do
  name="${t%.cpp}"
  g++ "${flags[@]}" "$t" -o "$out/$name"
  "$out/$name"
  g++ "${flags[@]}" "${sanitize[@]}" "$t" -o "$out/$name-san"
  "$out/$name-san" > /dev/null
done
# The protocol headers are shared with the Gnimu family, whose oldest
# toolchain is C++11: they must still compile there.
for h in ../code/GnimuOBD/src/core/vendor/gnimu_frame/*.h; do
  echo "#include \"$h\"" | g++ -std=gnu++11 -Wall -Wextra -Werror -fsyntax-only -x c++ -
done
# Reads only: a request for any service but 0x01, 0x09, 0x21 or 0x22 (here
# 0x2E, write by identifier) must not compile.
if echo '#include "../code/GnimuOBD/src/core/ReadRequest.h"
int main() { gnimu::readOnlyRequest<0x2E>(0x7E0, nullptr, 0); }' |
  g++ -std=gnu++20 -fsyntax-only -x c++ - 2>/dev/null; then
  echo "readOnlyRequest<0x2E> compiled: a write could be sent" >&2
  exit 1
fi
# ...and the send paths take only what ReadRequest.h builds: a CanFrame made
# by hand must not compile as one to send.
if echo '#include "../code/GnimuOBD/src/core/CanIo.h"
void f(gnimu::CanTx& tx) { gnimu::CanFrame c = {}; tx.send(c); }' |
  g++ -std=gnu++20 -fsyntax-only -x c++ - 2>/dev/null; then
  echo "CanTx::send took a hand-built CanFrame" >&2
  exit 1
fi
python3 check_obd_spec.py
echo "all suites passed (plain and sanitized)"
