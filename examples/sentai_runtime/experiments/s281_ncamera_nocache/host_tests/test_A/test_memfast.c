// Host test for sentai_memfast.c (Patch A).
// run.sh compiles the unmodified firmware source with
//   -Dmemcpy=fast_memcpy -Dmemset=fast_memset -Dmemmove=fast_memmove
// and links it with this file, which compares the three functions
// against the host libc.
//   T1  memcpy : n = 0..300 x src offset 0..7 x dst offset 0..7, guard bytes
//   T2  memset : n = 0..300 x offset 0..7 x 5 fill values, guard bytes
//   T3  memmove: n = 0..300 x src offset 0..3 x every dst = src + delta,
//                delta = -72..72 (all overlaps in both directions, all 4x4
//                alignments), result compared with libc memmove
//   T4  large sizes (4800 .. 1 MiB + 3), random offsets, overlapping moves
//   T5  guard pages: the source / destination start right after, or end
//       right before, a PROT_NONE page, so any read or write outside the
//       buffer (in either direction) is a SIGSEGV
#define _GNU_SOURCE
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

void* fast_memcpy(void* dst, const void* src, size_t n);
void* fast_memmove(void* dst, const void* src, size_t n);
void* fast_memset(void* dst, int c, size_t n);

static uint32_t rs = 0xC0FFEE01u;
static uint32_t rnd(void) { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs; }
static void fill(uint8_t* p, size_t n) { for (size_t i = 0; i < n; i++) p[i] = (uint8_t)rnd(); }

static long g_cases = 0, g_fail = 0;
static void fail(const char* what, size_t n, long a, long b) {
  if (g_fail < 10) printf("FAIL %s n=%zu a=%ld b=%ld\n", what, n, a, b);
  g_fail++;
}

enum { G = 96, MAXN = 300, BUF = G + 8 + MAXN + G + 80 };

static void t1_memcpy(void) {
  static uint8_t src[BUF], dst[BUF], ref[BUF];
  for (size_t n = 0; n <= MAXN; n++)
    for (int so = 0; so < 8; so++)
      for (int dof = 0; dof < 8; dof++) {
        fill(src, BUF); fill(dst, BUF); memcpy(ref, dst, BUF);
        memcpy(ref + G + dof, src + G + so, n);
        void* r = fast_memcpy(dst + G + dof, src + G + so, n);
        g_cases++;
        if (r != dst + G + dof || memcmp(dst, ref, BUF) != 0) fail("memcpy", n, so, dof);
      }
}

static void t2_memset(void) {
  static uint8_t dst[BUF], ref[BUF];
  static const int vals[5] = {0, 0xFF, 0x5A, 0x1A5, -2};
  for (size_t n = 0; n <= MAXN; n++)
    for (int dof = 0; dof < 8; dof++)
      for (int v = 0; v < 5; v++) {
        fill(dst, BUF); memcpy(ref, dst, BUF);
        memset(ref + G + dof, vals[v], n);
        void* r = fast_memset(dst + G + dof, vals[v], n);
        g_cases++;
        if (r != dst + G + dof || memcmp(dst, ref, BUF) != 0) fail("memset", n, dof, vals[v]);
      }
}

static void t3_memmove(void) {
  static uint8_t a[BUF], ref[BUF];
  for (size_t n = 0; n <= MAXN; n++)
    for (int so = 0; so < 4; so++)
      for (int delta = -72; delta <= 72; delta++) {
        fill(a, BUF); memcpy(ref, a, BUF);
        uint8_t* s = a + G + so;
        memmove(ref + G + so + delta, ref + G + so, n);
        void* r = fast_memmove(s + delta, s, n);
        g_cases++;
        if (r != s + delta || memcmp(a, ref, BUF) != 0) fail("memmove", n, so, delta);
      }
}

static void t4_large(void) {
  static const size_t sizes[] = {4800, 19200, 32768, 48000, 65535, 65536, 65537,
                                 460800, 921600, (1u << 20) + 3};
  static const int deltas[] = {1, 2, 3, 4, 5, 31, 32, 33, 63, 64, 65, 4096, 4097};
  const size_t cap = (1u << 20) + 3 + 16384;  // room for offset 4200 + 3 + delta 4097
  uint8_t* a = malloc(cap); uint8_t* b = malloc(cap); uint8_t* ref = malloc(cap);
  if (!a || !b || !ref) { printf("alloc failed\n"); exit(2); }
  for (unsigned k = 0; k < sizeof(sizes) / sizeof(sizes[0]); k++) {
    size_t n = sizes[k];
    for (int rep = 0; rep < 16; rep++) {
      int so = rep & 3, dof = (rep >> 2) & 3;
      fill(a, cap); fill(b, cap); memcpy(ref, b, cap);
      memcpy(ref + 16 + dof, a + 16 + so, n);
      fast_memcpy(b + 16 + dof, a + 16 + so, n);
      g_cases++; if (memcmp(b, ref, cap) != 0) fail("memcpy large", n, so, dof);
      memcpy(ref, b, cap); memset(ref + 16 + dof, rep * 17, n);
      fast_memset(b + 16 + dof, rep * 17, n);
      g_cases++; if (memcmp(b, ref, cap) != 0) fail("memset large", n, dof, rep);
    }
    for (unsigned d = 0; d < sizeof(deltas) / sizeof(deltas[0]); d++)
      for (int sign = -1; sign <= 1; sign += 2)
        for (int so = 0; so < 4; so++) {
          long delta = (long)sign * deltas[d];
          fill(a, cap); memcpy(ref, a, cap);
          memmove(ref + 4200 + so + delta, ref + 4200 + so, n);
          fast_memmove(a + 4200 + so + delta, a + 4200 + so, n);
          g_cases++; if (memcmp(a, ref, cap) != 0) fail("memmove large", n, so, delta);
        }
  }
  free(a); free(b); free(ref);
}

// A read/write window of 'pages' pages with an inaccessible page on each side.
static uint8_t* guarded(size_t pages, size_t pg) {
  uint8_t* m = mmap(NULL, (pages + 2) * pg, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
  if (m == MAP_FAILED) { perror("mmap"); exit(2); }
  if (mprotect(m + pg, pages * pg, PROT_READ | PROT_WRITE) != 0) { perror("mprotect"); exit(2); }
  return m + pg;
}

static void t5_guard_pages(void) {
  const size_t pg = (size_t)sysconf(_SC_PAGESIZE);
  uint8_t* A = guarded(2, pg); uint8_t* B = guarded(2, pg);
  uint8_t* Aend = A + 2 * pg; uint8_t* Bend = B + 2 * pg;
  static uint8_t ref[MAXN + 8];
  for (size_t n = 0; n <= MAXN; n++)
    for (int off = 0; off < 4; off++) {
      // source flush against the lower / upper guard, destination at offset off
      fill(A, 2 * pg);
      memcpy(ref, A, n);
      fast_memcpy(B + 64 + off, A, n);            g_cases++; if (memcmp(B + 64 + off, ref, n)) fail("g cpy src-low", n, off, 0);
      fast_memmove(B + 64 + off, A, n);           g_cases++; if (memcmp(B + 64 + off, ref, n)) fail("g mov src-low", n, off, 0);
      memcpy(ref, Aend - n, n);
      fast_memcpy(B + 64 + off, Aend - n, n);     g_cases++; if (memcmp(B + 64 + off, ref, n)) fail("g cpy src-high", n, off, 0);
      fast_memmove(B + 64 + off, Aend - n, n);    g_cases++; if (memcmp(B + 64 + off, ref, n)) fail("g mov src-high", n, off, 0);
      // destination flush against the lower / upper guard, source at offset off
      memcpy(ref, A + 64 + off, n);
      fast_memcpy(B, A + 64 + off, n);            g_cases++; if (memcmp(B, ref, n)) fail("g cpy dst-low", n, off, 0);
      fast_memcpy(Bend - n, A + 64 + off, n);     g_cases++; if (memcmp(Bend - n, ref, n)) fail("g cpy dst-high", n, off, 0);
      fast_memmove(B, A + 64 + off, n);           g_cases++; if (memcmp(B, ref, n)) fail("g mov dst-low", n, off, 0);
      fast_memmove(Bend - n, A + 64 + off, n);    g_cases++; if (memcmp(Bend - n, ref, n)) fail("g mov dst-high", n, off, 0);
      fast_memset(B, off, n); fast_memset(Bend - n, off, n); g_cases += 2;
      // overlapping moves that touch a guard: backward copy ending at the
      // upper guard, forward copy starting at the lower guard
      int d = off + 1;
      fill(A, 2 * pg);
      memcpy(ref, Aend - n - d, n);
      fast_memmove(Aend - n, Aend - n - d, n);    g_cases++; if (memcmp(Aend - n, ref, n)) fail("g mov ovl-high", n, d, 0);
      memcpy(ref, A + d, n);
      fast_memmove(A, A + d, n);                  g_cases++; if (memcmp(A, ref, n)) fail("g mov ovl-low", n, d, 0);
    }
}

int main(void) {
  t1_memcpy(); printf("T1 memcpy   done, cases so far %ld, fails %ld\n", g_cases, g_fail);
  t2_memset(); printf("T2 memset   done, cases so far %ld, fails %ld\n", g_cases, g_fail);
  t3_memmove(); printf("T3 memmove  done, cases so far %ld, fails %ld\n", g_cases, g_fail);
  t4_large(); printf("T4 large    done, cases so far %ld, fails %ld\n", g_cases, g_fail);
  t5_guard_pages(); printf("T5 guards   done, cases so far %ld, fails %ld\n", g_cases, g_fail);
  printf("RESULT cases=%ld fails=%ld\n", g_cases, g_fail);
  return g_fail ? 1 : 0;
}
