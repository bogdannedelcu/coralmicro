#!/bin/bash
# EXP-s280 section 13: board-reset reproduction on the ground (no Unreal, no flight).
# usage: reset_repro_runs.sh <logfile> <secs> <runs> <mode>...
#   mode: tcp | udp | frag | dhcp | bcast  (PC -> board load over USB-Ethernet, see reset_repro_netload.py)
#         none                             (pipeline only)
# env:  BMCR1=0x4060FFFF  run with the old SEMC queue B weights (the failing case)
#       SMODE=both|cam0   passed to reset_repro_stress.py
# Each run starts the detection pipeline + flow + geom steps for <secs> and logs SURVIVED or BOARD LOST.
D="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
L=$1; SECS=$2; RUNS=$3; shift 3
for m in "$@"; do for i in $(seq "$RUNS"); do
  sleep 9
  if [ "$m" != none ]; then python3 "$D/reset_repro_netload.py" $((SECS+8)) "$m" > /dev/null 2>&1 & NP=$!; fi
  R=$(python3 "$D/reset_repro_stress.py" "${SMODE:-both}" "$SECS" 2>&1 | tail -1 | cut -c1-40)
  if [ "$m" != none ]; then kill $NP 2>/dev/null; wait $NP 2>/dev/null; fi
  echo "$(date +%T) $m $i: $R" >> "$L"
done; done
