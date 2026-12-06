// sentai_memfast.c -- word-wise memcpy / memset / memmove for the M7.
//
// Why: the firmware links newlib-nano, whose memcpy, memset and memmove
// are the size-optimised variants: one byte per loop pass (ldrb / strb /
// cmp / bne).  They sit on per-frame paths (32 KB spectrum copies in
// flow_phase_corr.cc, 4.8 KB grey frames, tensor snapshots, TFLM
// internals, sentai_geom clears).  The strong definitions below replace
// the libc ones at link time (an object file wins over an archive
// member), for every caller in the image, with no source change.
//
// Algorithm, the same for the three functions:
//   n < 8        : byte loop only.
//   n >= 8       : 0..3 bytes until the DESTINATION is 4-byte aligned,
//                  then blocks of 32 bytes (8 word loads, 8 word stores),
//                  then 0..7 single words, then 0..3 bytes.
// Stores are always word aligned.  Loads from the source may be
// unaligned: the Cortex-M7 does unaligned LDR in hardware (CCR.UNALIGN_TRP
// is never set in this firmware) and the source is read through an
// alignment-1 type so that the compiler emits only plain LDR for it,
// never LDRD / LDM, which fault on an unaligned address.
//
// Contract (ISO C, verified by the host test in the patch notes):
//   - returns dst; n == 0 touches nothing;
//   - never reads or writes outside [src, src+n) / [dst, dst+n);
//   - memmove handles any overlap in either direction;
//   - memcpy on overlapping buffers stays undefined for the caller, as
//     in the standard (this implementation happens to behave as a
//     forward copy).
//
// Restrictions:
//   - NOT for memory-mapped peripheral registers: the access width is 1
//     or 4 bytes depending on length and alignment, a 32-bit store can
//     cover several byte-wide registers, and an unaligned word load from
//     Device-type memory is unpredictable on ARMv7-M.  Use explicit
//     volatile register accesses for peripherals.  Plain RAM regions
//     (DTCM, OCRAM, SDRAM) are fine.  The rpmsg shared area at 0x2033C000
//     is RAM mapped Device-type by MPU region 15: copies INTO it are fine
//     (stores are word aligned), copies OUT of it need a 4-byte aligned
//     source.
//   - Not atomic: a concurrent reader can see a partly written buffer,
//     exactly as with the libc versions.
//
// Execution model: pure functions, no static state, no blocking, safe
// from any task and from ISRs.  Every loop is bounded by n.  Stack use:
// callee-saved registers only (see the .su file of the build).
//
// Placement: .ramfunc.* is collected into ITCM by
// MIMXRT1176xxxxx_cm7_ram_mp.ld (single-cycle fetch, no cache misses).
//
// Code generation: the file must be compiled so that the loops below are
// NOT recognised as memcpy / memset idioms and turned back into calls to
// the very functions being defined, hence the optimize pragma (the
// project default is -Os -fno-builtin; O2 is wanted here for the
// unrolled blocks).  Check after any toolchain change:
//   arm-none-eabi-objdump -dr sentai_memfast.c.obj | grep -E 'bl|R_ARM'
// must print nothing.

#include <stddef.h>
#include <stdint.h>

#pragma GCC optimize("O2", "no-tree-loop-distribute-patterns")

#if defined(__arm__)
#define SENTAI_MEMFAST_FN(name) __attribute__((section(".ramfunc." #name)))
#else
#define SENTAI_MEMFAST_FN(name)  // host unit test: default section
#endif

// Word access types.  may_alias: the buffers hold objects of any type.
// u32_any_t has alignment 1: the compiler must assume an odd address.
typedef uint32_t __attribute__((may_alias)) u32_aligned_t;
typedef uint32_t __attribute__((may_alias, aligned(1))) u32_any_t;

// Below this length the head / block / tail bookkeeping costs more than
// it saves.  Must be >= 7 so that the aligned part holds at least one
// word after a head of up to 3 bytes.
#define SENTAI_MEMFAST_MIN_WORDWISE 8u

// Forward copy, lowest address first.  Correct for overlapping buffers
// when dst < src: each word is loaded before the store that could
// overwrite it, and stores never reach bytes that are still to be read.
static inline __attribute__((always_inline)) void sentai_copy_fwd(
    uint8_t* d, const uint8_t* s, size_t n) {
    if (n >= SENTAI_MEMFAST_MIN_WORDWISE) {
        size_t head = (size_t)(0u - (uintptr_t)d) & 3u;
        n -= head;
        for (; head != 0u; head--) {  // at most 3 passes
            *d++ = *s++;
        }
        for (size_t blocks = n >> 5; blocks != 0u; blocks--) {
            const u32_any_t* sw = (const u32_any_t*)s;
            u32_aligned_t* dw = (u32_aligned_t*)d;
            uint32_t a = sw[0];
            uint32_t b = sw[1];
            dw[0] = a;
            dw[1] = b;
            a = sw[2];
            b = sw[3];
            dw[2] = a;
            dw[3] = b;
            a = sw[4];
            b = sw[5];
            dw[4] = a;
            dw[5] = b;
            a = sw[6];
            b = sw[7];
            dw[6] = a;
            dw[7] = b;
            s += 32;
            d += 32;
        }
        for (size_t words = (n >> 2) & 7u; words != 0u; words--) {  // <= 7
            *(u32_aligned_t*)d = *(const u32_any_t*)s;
            s += 4;
            d += 4;
        }
        n &= 3u;
    }
    for (; n != 0u; n--) {  // at most 7 passes
        *d++ = *s++;
    }
}

// Backward copy, highest address first, for overlapping buffers with
// dst > src.  Mirror image of sentai_copy_fwd: the END of the
// destination is aligned first.  Within a block the words go from the
// highest to the lowest, one load then its store, so a store can only
// overwrite source bytes that were already read.
static inline __attribute__((always_inline)) void sentai_copy_bwd(
    uint8_t* d, const uint8_t* s, size_t n) {
    d += n;
    s += n;
    if (n >= SENTAI_MEMFAST_MIN_WORDWISE) {
        size_t tail = (size_t)(uintptr_t)d & 3u;
        n -= tail;
        for (; tail != 0u; tail--) {  // at most 3 passes
            *--d = *--s;
        }
        for (size_t blocks = n >> 5; blocks != 0u; blocks--) {
            s -= 32;
            d -= 32;
            const u32_any_t* sw = (const u32_any_t*)s;
            u32_aligned_t* dw = (u32_aligned_t*)d;
            uint32_t a = sw[7];
            dw[7] = a;
            a = sw[6];
            dw[6] = a;
            a = sw[5];
            dw[5] = a;
            a = sw[4];
            dw[4] = a;
            a = sw[3];
            dw[3] = a;
            a = sw[2];
            dw[2] = a;
            a = sw[1];
            dw[1] = a;
            a = sw[0];
            dw[0] = a;
        }
        for (size_t words = (n >> 2) & 7u; words != 0u; words--) {  // <= 7
            s -= 4;
            d -= 4;
            *(u32_aligned_t*)d = *(const u32_any_t*)s;
        }
        n &= 3u;
    }
    for (; n != 0u; n--) {  // at most 7 passes
        *--d = *--s;
    }
}

SENTAI_MEMFAST_FN(memcpy)
void* memcpy(void* dst, const void* src, size_t n) {
    sentai_copy_fwd((uint8_t*)dst, (const uint8_t*)src, n);
    return dst;
}

SENTAI_MEMFAST_FN(memmove)
void* memmove(void* dst, const void* src, size_t n) {
    uint8_t* d = (uint8_t*)dst;
    const uint8_t* s = (const uint8_t*)src;
    // (d - s) as an unsigned number is >= n exactly when a forward copy
    // is safe: dst below src (wraps to a huge value) or dst at / beyond
    // the end of the source.  dst == src with n > 0 takes the backward
    // branch and rewrites every byte with itself.
    if ((uintptr_t)d - (uintptr_t)s >= (uintptr_t)n) {
        sentai_copy_fwd(d, s, n);
    } else {
        sentai_copy_bwd(d, s, n);
    }
    return dst;
}

SENTAI_MEMFAST_FN(memset)
void* memset(void* dst, int c, size_t n) {
    uint8_t* d = (uint8_t*)dst;
    const uint8_t b = (uint8_t)c;
    if (n >= SENTAI_MEMFAST_MIN_WORDWISE) {
        size_t head = (size_t)(0u - (uintptr_t)d) & 3u;
        n -= head;
        for (; head != 0u; head--) {  // at most 3 passes
            *d++ = b;
        }
        const uint32_t w = (uint32_t)b * 0x01010101u;
        for (size_t blocks = n >> 5; blocks != 0u; blocks--) {
            u32_aligned_t* dw = (u32_aligned_t*)d;
            dw[0] = w;
            dw[1] = w;
            dw[2] = w;
            dw[3] = w;
            dw[4] = w;
            dw[5] = w;
            dw[6] = w;
            dw[7] = w;
            d += 32;
        }
        for (size_t words = (n >> 2) & 7u; words != 0u; words--) {  // <= 7
            *(u32_aligned_t*)d = w;
            d += 4;
        }
        n &= 3u;
    }
    for (; n != 0u; n--) {  // at most 7 passes
        *d++ = b;
    }
    return dst;
}
