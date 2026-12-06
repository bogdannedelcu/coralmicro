#!/bin/bash
# Usage: run.sh <path to sentai_memfast.c>
set -e
cd "$(dirname "$0")"
SRC=$1
REN="-Dmemcpy=fast_memcpy -Dmemset=fast_memset -Dmemmove=fast_memmove"
for cfg in "-O2" "-Os" "-O0" "-O1 -g -fsanitize=address,undefined -fno-sanitize-recover=undefined"; do
  echo "== unit under test built with: $cfg"
  if ! gcc -std=gnu99 -Wall -Wextra $cfg $REN -c "$SRC" -o memfast_host.o 2>cc.err; then echo "   (cannot build this configuration: $(head -1 cc.err))"; continue; fi
  cat cc.err
  # no self-reference: the object must not import the libc functions
  if nm -u memfast_host.o | grep -E ' (memcpy|memset|memmove)$'; then echo "   imports libc mem*: FAIL"; exit 1; fi
  gcc -std=gnu99 -Wall -Wextra $cfg -fno-builtin -c test_memfast.c -o test_memfast.o
  gcc $cfg test_memfast.o memfast_host.o -o test_memfast_bin
  ./test_memfast_bin | tail -1
done
