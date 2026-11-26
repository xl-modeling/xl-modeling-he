#!/usr/bin/env bash
# Optional RTL simulation of ConvertChip (not part of ctest; the deliverable is the SystemC model).
# Builds the RTL with Verilator, replays every scenario in test/golden/scenarios and compares the
# produced traces with test/golden/rtl_traces. Outputs go to build/rtl/ only.
# Usage (from anywhere): bash rtl/run_rtl_sim.sh      Needs: verilator 5.x, a C++17 compiler.
set -euo pipefail
cd "$(dirname "$0")/.."                      # model directory; rtl/files.f paths are relative to it
out=build/rtl
mkdir -p "$out/traces"
cxx=${CXX:-g++}
verilator --cc --exe --build -j 2 --top-module harness_top \
  -Wno-fatal -Wno-TIMESCALEMOD -f rtl/files.f rtl/harness/harness_top.sv \
  "$PWD/rtl/harness/rtl_driver.cpp" --Mdir "$out/obj" \
  -CFLAGS "-std=c++17 -I$PWD/include" -MAKEFLAGS "CXX=$cxx LINK=$cxx" \
  > "$out/build.log" 2>&1
pass=0; fail=0
for scenario in test/golden/scenarios/*.json; do
  name=$(basename "$scenario" .json)
  "$out/obj/Vharness_top" "$scenario" "$out/traces/$name.jsonl"
  if cmp -s "$out/traces/$name.jsonl" "test/golden/rtl_traces/$name.jsonl"; then
    pass=$((pass + 1))
  else
    fail=$((fail + 1)); echo "DIFFERS: $name"
  fi
done
echo "RTL traces identical to golden: $pass, different: $fail"
test "$fail" -eq 0
