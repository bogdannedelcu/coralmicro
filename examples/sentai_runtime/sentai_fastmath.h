// sentai_fastmath.h -- inline single-precision sqrt / fabs / floor / round.
//
// Why: the firmware is compiled with -fno-builtin, so sqrtf(), fabsf(),
// floorf() and roundf() are real calls into newlib libm.  libm is linked
// into SDRAM (.libm), so every call from ITCM code also goes through a
// long-call veneer, and sqrtf() runs the errno wrapper around what is,
// in this libm, a single VSQRT instruction.  The functions below compile
// to one FPU instruction each on the Cortex-M7 (FPv5):
//
//   sentai_sqrtf  -> VSQRT.F32   sentai_fabsf  -> VABS.F32
//   sentai_floorf -> VRINTM.F32  sentai_roundf -> VRINTA.F32
//
// Results are the same bit patterns as the libm functions for every
// input (finite, zero of either sign, infinity, NaN):
//   - sqrt: IEEE 754 requires a correctly rounded result; libm's
//     __ieee754_sqrtf on this target is itself VSQRT.F32.  A negative
//     input gives the default NaN in both.
//   - fabs: clears the sign bit.
//   - floor: VRINTM rounds toward minus infinity to an integral value.
//   - round: VRINTA rounds to nearest, ties away from zero, which is the
//     C definition of roundf().
// Differences, none of them a value: errno is NOT set (libm sqrtf sets
// EDOM for a negative input), and the FPSCR "inexact" flag is not raised
// by floor / round.  No caller in the firmware reads either.
//
// Portability: on any other target (x86 host tools, SIM build, the M4
// core without VRINT) the same names map to the compiler builtins, which
// either inline or fall back to the libm call; the values are the same.
// The header is C and C++ and has no dependencies.
//
// Usage: call sentai_sqrtf() etc. instead of the libm name in per-pixel /
// per-bin code.  Keep libm for everything else (sinf, cosf, atan2f ...).
#ifndef SENTAI_FASTMATH_H_
#define SENTAI_FASTMATH_H_

// True when the target has a hardware single-precision VSQRT and uses it
// for float arguments (hard or softfp float ABI with a VFP unit).
#if defined(__arm__) && defined(__ARM_FP) && ((__ARM_FP & 0x4) != 0) && \
    !defined(__SOFTFP__)
#define SENTAI_FASTMATH_ARM_VFP 1
#else
#define SENTAI_FASTMATH_ARM_VFP 0
#endif

static inline float sentai_sqrtf(float x) {
#if SENTAI_FASTMATH_ARM_VFP
    // __builtin_sqrtf() is not usable here: with errno semantics on
    // (the default, and what -Os keeps) GCC 9 turns it back into a call
    // to sqrtf().  One explicit instruction, "t" = a VFP s-register.
    float r;
    __asm__("vsqrt.f32 %0, %1" : "=t"(r) : "t"(x));
    return r;
#else
    return __builtin_sqrtf(x);
#endif
}

static inline float sentai_fabsf(float x) { return __builtin_fabsf(x); }

static inline float sentai_floorf(float x) { return __builtin_floorf(x); }

static inline float sentai_roundf(float x) { return __builtin_roundf(x); }

#endif  // SENTAI_FASTMATH_H_
