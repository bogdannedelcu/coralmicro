#!/bin/bash
# EXP-s279 bisection: build SentAI with SENTAI_S279_PWROFF_STAGE=$1, RAM-load, record power for 45 s.
set -e
STAGE=$1; P=/home/bogdan/work/coralmicro/examples/sentai_runtime/experiments/s274_tpu_instruction_loop/power/power_b1782.jsonl
cd /home/bogdan/work/coralmicro
cmake -S . -B build -Wno-dev -DSENTAI_S279_PWROFF_STAGE=$STAGE >/dev/null 2>&1
cmake --build build -t sentai_runtime -j$(nproc) 2>&1 | grep -E "error:|Built target sentai_runtime"
timeout 250 venv-flash/bin/python scripts/flashtool.py --build_dir build --example sentai_runtime --ram 2>&1 | tail -1
T=$(date +%s.%N); sleep 40
python3 - "$P" "$T" "$STAGE" <<'PY'
import json,sys,collections
P,T,S=sys.argv[1],float(sys.argv[2]),sys.argv[3]
b=collections.defaultdict(list)
for l in open(P):
    if '"p"' in l:
        d=json.loads(l)
        if T<=d['t']<=T+45: b[int((d['t']-T)//1)].append(d['p'])
print('stage',S,'(min W per 1 s after RAM load):'); print(' '.join('%d:%.3f'%(k,min(v)) for k,v in sorted(b.items())))
PY
lsusb | grep -iE "1fc9|18d1" || true
