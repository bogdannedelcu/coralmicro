#!/bin/bash
# EXP-s286: repeat "start pipeline + flow, then sentai.sys.reset()" and check that the board comes back.
# usage: [EXTRA="urb csr"] reset_loop.sh <log> <cycles> <wait_after_reset_s>
L=$1; N=$2; W=${3:-14}
cd "$(dirname "$0")"
for i in $(seq "$N"); do
  O=$(python3 start_diag.py c$i - - $EXTRA 2>&1)
  UP=$(echo "$O" | grep -o "up_ms [0-9]*" | head -1); T6=$(echo "$O" | grep "t+6" | grep -o "True ([0-9, .]*)" | head -1)
  END=$(echo "$O" | grep -c "D|end"); echo "$(date +%T) cycle $i: ${UP:-NO_REPLY} | t+6 ${T6:-none} | end=$END" >> "$L"
  echo "$O" | grep -i "error\|traceback\|interrupt" | sed "s/^/    /" >> "$L"
  if [ -z "$UP" ]; then echo "$(date +%T) BOARD SILENT - stopping" >> "$L"; break; fi
  sleep "$W"
done
echo DONE >> "$L"
