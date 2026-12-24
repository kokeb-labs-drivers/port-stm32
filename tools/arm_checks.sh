#!/usr/bin/env bash
# Reproducible build and size/stack budgets of the port in real firmware: examples/stm32 (the pinned STM32Cube HAL and
# CMSIS, fetched by CMake) with the Arm GNU toolchain. Run by CI (ci-target-checks.yml).
#
#   tools/arm_checks.sh [WORK]     WORK must not exist yet (default: a new temporary folder); nothing is removed.
#
# Reproducible: port_selftest for the G4 and the H7 board is built from two copies of the sources in folders of
# different names, with the two paths mapped out; the firmware .elf and the port's objects must be byte for byte
# equal. Not covered: another machine or toolchain version, the other boards, the host build.
# Budgets: the port's library and vector objects of the G4, F4, L4 and H7 builds (tools/size_budgets.py,
# tools/size_budgets.json).
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Kokeb Labs
set -euo pipefail
src="$(cd "$(dirname "$0")/.." && pwd)"
if [ -n "${1:-}" ]; then
  [ ! -e "$1" ] || { echo "$1 exists: give a path that does not"; exit 2; }
  mkdir -p "$1"; work="$(cd "$1" && pwd)"
else
  work="$(mktemp -d)"
fi

build() { # build <source copy> <build folder> <board>
  local core=cortex-m4f
  [ "$3" != h7 ] || core=cortex-m7f
  mkdir -p "$1"
  tar -C "$src" --exclude=.git --exclude='./build*' -cf - . | tar -xf - -C "$1"
  local map="-ffile-prefix-map=$1=/port -ffile-prefix-map=$2=/build"
  { CFLAGS="$map" CXXFLAGS="$map" cmake -S "$1/examples/stm32" -B "$2" -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_TOOLCHAIN_FILE="$1/cmake/arm-none-eabi.cmake" -DKB_ARM_CORE="$core" -DEXAMPLE_BOARD="$3" \
      -DKB_PORT_STM32_STACK_USAGE=ON && cmake --build "$2"; } >"$2.log" 2>&1 || { tail -40 "$2.log"; return 1; }
}

objects() { # objects <build folder>: the port's object folders
  find "$1/kb_port_stm32" -type d \( -name kb_port_stm32.dir -o -name kb_port_stm32_vectors.dir \) | LC_ALL=C sort
}

outputs() { # outputs <build folder> <out folder>: the files compared
  mkdir -p "$2/objects"
  cp "$1/port_selftest.elf" "$2/"
  # Relative paths kept: src/ and src/boundary/ hold files of the same name.
  (cd "$1/kb_port_stm32" && find . -name '*.obj' -path '*kb_port_stm32*.dir/*' -print0) |
    while IFS= read -r -d '' f; do
      mkdir -p "$2/objects/$(dirname "$f")"
      cp "$1/kb_port_stm32/$f" "$2/objects/$f"
    done
}

for board in g4 h7; do
  a="$work/$board/a"; b="$work/$board/second-and-longer-directory-name"
  echo "build 1 ($board) ..."; build "$a/repo" "$a/build" "$board"
  sleep 1 # so that a time stamp in an output would differ
  echo "build 2 ($board) ..."; build "$b/repo" "$b/build" "$board"
  outputs "$a/build" "$work/$board/out1"
  outputs "$b/build" "$work/$board/out2"
  count="$(find "$work/$board/out1" -type f | wc -l)"
  [ "$count" -ge 34 ] || { echo "error: only $count files to compare"; exit 1; }
  if ! diff -r "$work/$board/out1" "$work/$board/out2"; then echo "FAIL: the two builds differ (files above)"; exit 1; fi
  (cd "$work/$board/out1" && sha256sum port_selftest.elf)
  echo "PASS reproducible ($board): $count files are byte for byte equal"
done

for board in f4 l4; do
  echo "build ($board) for the budgets ..."; build "$work/$board/a/repo" "$work/$board/a/build" "$board"
done
rc=0
for board in g4 f4 l4 h7; do
  mapfile -t folders < <(objects "$work/$board/a/build")
  python3 -I "$src/tools/size_budgets.py" --target "$board" --prefix arm-none-eabi- --objects "${folders[@]}" || rc=1
done
exit "$rc"
