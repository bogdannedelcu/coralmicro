#!/bin/bash
# usage: run.sh <old-git-rev>   (from the coralmicro root).  Exit 0 = outputs identical.
set -e
D=examples/sentai_runtime/experiments/s283_hot_path_fixes/host_flow_equiv
W=$(mktemp -d)
git show "$1":examples/sentai_runtime/flow_phase_corr.cc > "$W/old.cc"
cp examples/sentai_runtime/flow_phase_corr.cc "$W/new.cc"
gcc -O2 -DSENTAI_PLATFORM_SIM=1 -I. -c examples/sentai_runtime/sentai_fft_shim_sim.c -o "$W/shim.o"
for v in old new; do
  g++ -O2 -std=c++17 -DSENTAI_PLATFORM_SIM=1 -I. "$W/$v.cc" "$D/test_flow_equiv.cc" "$W/shim.o" -lfftw3f -lm -o "$W/$v.bin"
  "$W/$v.bin" > "$W/$v.out"
done
wc -l "$W/old.out" "$W/new.out" | head -2
awk '$2 ~ /^p/ && ($3 != 0 || $4 != 0)' "$W/new.out" | wc -l
if cmp -s "$W/old.out" "$W/new.out"; then echo IDENTICAL; else echo DIFFERENT; diff "$W/old.out" "$W/new.out" | head -10; exit 1; fi
