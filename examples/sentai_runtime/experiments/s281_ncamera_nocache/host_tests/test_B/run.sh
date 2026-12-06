#!/bin/bash
# Usage: run.sh <path to sentai_runtime.cc>
# Extracts sentai_quant_uint8_to_int8 from the given source and tests it.
set -e
cd "$(dirname "$0")"
awk '/^extern "C" void sentai_quant_uint8_to_int8\(uint8_t\* buf, int count, int zp\) \{/{f=1} /^extern "C" int sentai_tpu_is_ready/{f=0} f' "$1" > quant_extract.inc
grep -c . quant_extract.inc
g++ -O2 -Wall -Wextra -fno-strict-aliasing -o test_quant test_quant.cc
./test_quant
