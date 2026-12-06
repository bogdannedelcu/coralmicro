// Host test for sentai_quant_uint8_to_int8 (Patch B).
// The function body is extracted verbatim from sentai_runtime.cc by
// run.sh into quant_extract.inc, so the test exercises the real source.
// Reference: trivial byte loop.  Guard bytes on both sides of the
// buffer detect out-of-bounds writes.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "quant_extract.inc"

static const int kGuard = 64;
static uint32_t rng_state = 0x12345678u;
static uint32_t rng() { rng_state = rng_state * 1664525u + 1013904223u; return rng_state >> 8; }

static void ref_quant(uint8_t* b, int n, int zp) {
  for (int i = 0; i < n; i++) {
    int v = (int)b[i] + zp;
    if (v < -128) v = -128;
    if (v > 127) v = 127;
    b[i] = (uint8_t)(int8_t)v;
  }
}

static int check(int count, int zp, int align_off) {
  const int total = count + 2 * kGuard + 8;
  uint8_t* raw = (uint8_t*)aligned_alloc(32, (size_t)((total + 31) & ~31));
  uint8_t* ref = (uint8_t*)malloc((size_t)total);
  if (!raw || !ref) { printf("alloc failed\n"); exit(2); }
  for (int i = 0; i < total; i++) raw[i] = (uint8_t)rng();
  memcpy(ref, raw, (size_t)total);
  sentai_quant_uint8_to_int8(raw + kGuard + align_off, count, zp);
  ref_quant(ref + kGuard + align_off, count, zp);
  int bad = memcmp(raw, ref, (size_t)total) != 0;
  free(raw); free(ref);
  return bad;
}

int main() {
  long fails = 0, cases = 0;
  int first_fail = -1;
  const int zps[] = {-128, -127, -1, 0, 5, 127};
  for (int zi = 0; zi < 6; zi++)
    for (int count = 0; count <= 200; count++) {
      // align_off 0 only for the word path (as on the board: tensors are
      // word aligned); the general path is alignment independent.
      cases++;
      if (check(count, zps[zi], 0)) { fails++; if (first_fail < 0) first_fail = count; }
    }
  const int big[] = {255, 256, 257, 1000, 1023, 1024, 1028, 4799, 4800, 65535,
                     65536, 65540, 460800, 460801, 460803, 460804, 460828,
                     921600, 921599, 921603, 921628};
  for (unsigned k = 0; k < sizeof(big) / sizeof(big[0]); k++) {
    cases++;
    if (check(big[k], -128, 0)) { fails++; if (first_fail < 0) first_fail = big[k]; }
  }
  printf("cases=%ld fails=%ld first_fail_count=%d\n", cases, fails, first_fail);
  return fails ? 1 : 0;
}
