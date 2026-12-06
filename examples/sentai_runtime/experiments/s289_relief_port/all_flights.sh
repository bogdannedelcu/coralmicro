#!/bin/bash
# EXP-s289: one solver build over all recorded flights.  Usage: all_flights.sh <exe> <suffix>   (packed inputs are kept: in2_<tag>.bin)
cd "$(dirname "$0")"
for t in r4 r7 s4 f1 s2 s3; do
  case $t in s2|s3) A="0.5607 0.4205 4.00 -10.69";; *) A="0.5607 0.4205 8.37 -1.54";; esac
  KEEP=1 EXE=$1 SUF=$2 /home/bogdan/.colosseum_venv/bin/python relief_run2.py $t $A 2>&1 | grep "both$2_q85\|both$2_residual\|cam0$2_q85" | cut -c1-150
  /home/bogdan/.colosseum_venv/bin/python err_breakdown.py $t grid2_${t}_both$2_q85.npz | grep "landing squares 1.0\|AUC" | cut -c1-200
done
