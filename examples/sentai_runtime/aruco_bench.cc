// aruco_bench.cc — feasibility benchmark for ArUco detection on M7.
//
// Goal: measure how fast adaptive thresholding + simple traversal
// runs on a 320×240 grayscale image on the i.MX RT1176 Cortex-M7 @
// 800 MHz.  Result drives the decision whether to implement a
// hand-rolled ArUco detector in C++ on ARM HW (vs companion-computer
// fallback).
//
// Output: dmesg lines printed at boot time.  Read from REPL:
//   sentai.diag.dmesg()
// Look for lines starting with "ARUCO_BENCH:".
//
// Numbers to interpret (DWT cycle counts, M7 @ 800 MHz: 800 cyc = 1 µs):
//   - scan_cyc  = raw memory traversal (read every pixel)
//   - thresh_cyc = adaptive threshold (7×7 mean - 5 offset)
//   - edge_cyc  = simple Sobel-like edge filter (3×3 |dx|+|dy|)
// Sum gives a lower bound for the ArUco preprocessing pipeline.

#include <cstdint>
#include <cstdio>
#include <cstring>

#include "fsl_pxp.h"
#include "fsl_cache.h"

#define DEMO_PXP PXP

namespace {

// 320×240 grayscale test pattern.  Buffers in SDRAM via section attr.
// (Existing flow_phase_corr.cc uses same pattern with ~600 KB sdram_bss
// — PROGBITS in .o, but linker .sdram_bss is NOLOAD so no flash cost.)
constexpr int W = 320;
constexpr int H = 240;
constexpr int N = W * H;

static uint8_t s_gray[N] __attribute__((section(".sdram_bss")));
static uint8_t s_bin[N]  __attribute__((section(".sdram_bss")));
static uint8_t s_edge[N] __attribute__((section(".sdram_bss")));

}  // anon namespace

// Externally-visible sink (no static, no anon ns) to defeat -O3
// constant folding of the memory-scan kernel.
volatile uint32_t s_aruco_bench_sink __attribute__((section(".sdram_bss")));

// PXP debug capture — externally visible so kernel + binding can share.
uint32_t s_pxp_dbg_stat_before __attribute__((section(".sdram_bss")));
uint32_t s_pxp_dbg_ctrl_before __attribute__((section(".sdram_bss")));
uint32_t s_pxp_dbg_stat_after  __attribute__((section(".sdram_bss")));
uint32_t s_pxp_dbg_ctrl_after  __attribute__((section(".sdram_bss")));
uint32_t s_pxp_dbg_wait_iters  __attribute__((section(".sdram_bss")));

namespace {

// Generate a synthetic test pattern: light bg (200), dark square in
// center (50), with a small bit pattern inside (mimics ArUco).  Plus
// gaussian-ish noise so adaptive threshold actually has to think.
__attribute__((section(".sdram_text"), noinline))
static void init_pattern(void) {
    // Background gradient + light noise.
    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
            // Gradient 180..220 across image + LFSR-ish noise.
            uint32_t lfsr = (uint32_t)(y * W + x) * 2654435761u;
            uint8_t noise = (lfsr >> 16) & 0x1F;        // ±16 amplitude
            int v = 180 + (x * 40) / W + (int)noise - 8;
            if (v < 0) v = 0;
            if (v > 255) v = 255;
            s_gray[y * W + x] = (uint8_t)v;
        }
    }
    // Dark square: 80×80 centered.
    int cx = W / 2, cy = H / 2;
    for (int y = cy - 40; y < cy + 40; ++y) {
        for (int x = cx - 40; x < cx + 40; ++x) {
            // 4×4 bit pattern inside the square (mimics ArUco 4×4_50).
            int bx = (x - (cx - 40)) / 20;
            int by = (y - (cy - 40)) / 20;
            // Arbitrary bit pattern: id 0 from 4×4_50 dict (just for
            // visual; not bit-perfect).
            uint8_t bits[4] = {0b1001, 0b0110, 0b1100, 0b0011};
            bool dark = (bits[by] >> (3 - bx)) & 1;
            s_gray[y * W + x] = dark ? 30 : 220;
        }
    }
}

// DWT cycle counter for Cortex-M7.  Inlined assembly read.
static inline uint32_t dwt_cyc(void) {
    return *((volatile uint32_t*)0xE0001004u);  // DWT->CYCCNT
}

// === Benchmark kernels ====================================

// Kernel 1: pure memory scan (touch every pixel, accumulate sum).
// Establishes the memory-bandwidth floor for any per-pixel operation.
// IMPORTANT: kernels run in SDRAM (`.sdram_text`) because m_text/ITCM
// is full.  This means measurements include SDRAM instruction-fetch
// latency, which is REALISTIC for any new ArUco code we'd add (it
// would also live in SDRAM unless we free ITCM).  Lower bound on real
// perf: same kernels in ITCM would be faster.
__attribute__((section(".sdram_text"), noinline))
static uint32_t k_scan(const uint8_t* src, int n) {
    uint32_t sum = 0;
    const uint8_t* p = src;
    const uint8_t* end = src + n;
    while (p < end) {
        sum += *p++;
    }
    return sum;
}

// Kernel 2: adaptive threshold via 7×7 mean window.
// Naive impl (no separable filter, no SIMD).  Output bin=255 if
// src - mean > offset, else 0.  This is the "expensive" stage in
// ArUco preprocessing.
__attribute__((section(".sdram_text"), noinline))
static void k_adaptive_threshold(const uint8_t* src, uint8_t* dst,
                                  int w, int h) {
    constexpr int K = 7;          // window size
    constexpr int H_HALF = K / 2;
    constexpr int OFFSET = 5;
    for (int y = H_HALF; y < h - H_HALF; ++y) {
        for (int x = H_HALF; x < w - H_HALF; ++x) {
            uint32_t sum = 0;
            for (int dy = -H_HALF; dy <= H_HALF; ++dy) {
                const uint8_t* row = src + (y + dy) * w + x - H_HALF;
                sum += row[0] + row[1] + row[2] + row[3] +
                       row[4] + row[5] + row[6];
            }
            uint8_t mean = (uint8_t)(sum / (K * K));
            int v = src[y * w + x];
            dst[y * w + x] = (v + OFFSET < mean) ? 255 : 0;
        }
    }
}

// Kernel 2b: Bradley-Roth adaptive threshold via integral image
// (J. Graphics Tools, 2007).  O(1) per output pixel after O(N)
// preprocessing — replaces the naive 49-load per-pixel scan of k_adaptive_threshold.
//
// Two-pass: build integral image II[y][x] = sum of src[0..y][0..x],
// then for each output pixel sum = II[br] - II[tr] - II[bl] + II[tl]
// over a (2*S+1) × (2*S+1) window.
//
// Integral type: uint32_t — max pixel sum at 320×240 = 76800 × 255 =
// 19.5M, fits 24 bits; 32-bit gives headroom.  Total integral buffer:
// 320×240×4 = 307200 bytes → must live in SDRAM.
__attribute__((section(".sdram_bss")))
static uint32_t s_integral[W * H];

__attribute__((section(".sdram_text"), noinline))
static void k_adaptive_threshold_bradley(const uint8_t* src, uint8_t* dst,
                                          int w, int h) {
    constexpr int S = 3;          // half-window (window = 7×7 same as naive)
    constexpr int OFFSET = 5;

    // Pass 1: build integral image (row-wise running sum + column sum).
    for (int y = 0; y < h; ++y) {
        uint32_t row_sum = 0;
        for (int x = 0; x < w; ++x) {
            row_sum += src[y * w + x];
            s_integral[y * w + x] = (y == 0 ? 0 : s_integral[(y-1) * w + x]) + row_sum;
        }
    }

    // Pass 2: per-pixel window mean from 4 integral lookups.
    for (int y = S; y < h - S; ++y) {
        for (int x = S; x < w - S; ++x) {
            // Window corners.
            int x1 = x - S - 1, x2 = x + S;
            int y1 = y - S - 1, y2 = y + S;
            uint32_t br = s_integral[y2 * w + x2];
            uint32_t tr = (y1 < 0) ? 0 : s_integral[y1 * w + x2];
            uint32_t bl = (x1 < 0) ? 0 : s_integral[y2 * w + x1];
            uint32_t tl = (x1 < 0 || y1 < 0) ? 0 : s_integral[y1 * w + x1];
            uint32_t sum = br - tr - bl + tl;
            constexpr int K = 2 * S + 1;
            uint32_t mean = sum / (K * K);
            int v = src[y * w + x];
            dst[y * w + x] = (v + OFFSET < (int)mean) ? 255 : 0;
        }
    }
}


// Kernel 2c: separable 7×7 box filter.  Two passes with sequential
// access (cache-friendly).  Per-pixel ops: 7 + 7 = 14 instead of 49.
// On M7 + SDRAM, sequential access usually beats theoretical-better
// random access (cf. Bradley measurement).
//
// Pass 1 horizontal: rolling sum of 7 pixels in row → s_horiz[y][x]
// Pass 2 vertical: sum 7 vertical values → divide → threshold
__attribute__((section(".sdram_bss")))
static uint16_t s_horiz[W * H];   // 153 600 bytes, row sums ≤ 7*255 = 1785 fits u16

__attribute__((section(".sdram_text"), noinline))
static void k_adaptive_threshold_separable(const uint8_t* src, uint8_t* dst,
                                            int w, int h) {
    constexpr int S = 3;
    constexpr int K = 2 * S + 1;
    constexpr int OFFSET = 5;

    // Pass 1: horizontal rolling sum of 7 → s_horiz.
    // Pre-load first window, then rolling: sum += new - old.
    for (int y = 0; y < h; ++y) {
        const uint8_t* row = src + y * w;
        uint16_t* hout = s_horiz + y * w;
        // Initial window sum (first K pixels).
        uint32_t sum = 0;
        for (int i = 0; i < K; ++i) sum += row[i];
        hout[S] = (uint16_t)sum;
        for (int x = S + 1; x < w - S; ++x) {
            sum += row[x + S];
            sum -= row[x - S - 1];
            hout[x] = (uint16_t)sum;
        }
    }

    // Pass 2: vertical rolling sum of 7 from s_horiz, divide, threshold.
    for (int x = S; x < w - S; ++x) {
        uint32_t vsum = 0;
        for (int i = 0; i < K; ++i) vsum += s_horiz[i * w + x];
        // First valid output row.
        int v = src[S * w + x];
        uint32_t mean = vsum / (K * K);
        dst[S * w + x] = (v + OFFSET < (int)mean) ? 255 : 0;
        for (int y = S + 1; y < h - S; ++y) {
            vsum += s_horiz[(y + S) * w + x];
            vsum -= s_horiz[(y - S - 1) * w + x];
            mean = vsum / (K * K);
            v = src[y * w + x];
            dst[y * w + x] = (v + OFFSET < (int)mean) ? 255 : 0;
        }
    }
}


// Kernel 2d: PXP-accelerated adaptive threshold.
// HW DMA does the 4× downscale (= 4×4 block average) → 80×60 reference
// image.  CPU loop then thresholds 320×240 px against the 80×60
// reference (each src pixel compared to its corresponding scale-down
// pixel via nearest-neighbor lookup).  Expected near-1 ms total.
//
// PXP path: 320×240 Y8 input → 80×60 Y8 output, scale 4× via bilinear.
// On RT1176, equivalent op for 640×480→80×60 takes ~1.15 ms (existing
// camera pipeline).  Our 4× smaller input → expect 0.3 ms PXP HW time.
__attribute__((section(".sdram_bss"), aligned(32)))
static uint8_t s_pxp_meanref[(W/4) * (H/4)];   // 80×60 = 4800 bytes

__attribute__((section(".sdram_text"), noinline))
static void k_adaptive_threshold_pxp(const uint8_t* src, uint8_t* dst,
                                      int w, int h) {
    constexpr int RW = W / 4;    // reference 80×60
    constexpr int RH = H / 4;
    constexpr int OFFSET = 5;

    // Configure PXP: Y8 in (src 320×240), Y8 out (mean 80×60).
    pxp_ps_buffer_config_t ps = {};
    ps.pixelFormat = kPXP_PsPixelFormatY8;
    ps.swapByte    = false;
    ps.bufferAddr  = (uint32_t)src;
    ps.bufferAddrU = 0;
    ps.bufferAddrV = 0;
    ps.pitchBytes  = w;          // 1 byte/px

    pxp_output_buffer_config_t out = {};
    out.pixelFormat    = kPXP_OutputPixelFormatY8;
    out.interlacedMode = kPXP_OutputProgressive;
    out.buffer0Addr    = (uint32_t)s_pxp_meanref;
    out.buffer1Addr    = 0;
    out.pitchBytes     = RW;
    out.width          = RW;
    out.height         = RH;

    // Cache: ensure DMA doesn't clobber dirty lines.
    DCACHE_CleanInvalidateByRange((uint32_t)s_pxp_meanref, RW * RH);

    PXP_SetProcessSurfaceBufferConfig(DEMO_PXP, &ps);
    PXP_SetProcessSurfaceScaler(DEMO_PXP, w, h, RW, RH);
    PXP_SetProcessSurfacePosition(DEMO_PXP, 0, 0, RW - 1, RH - 1);
    PXP_SetAlphaSurfacePosition(DEMO_PXP, 0xFFFFU, 0xFFFFU, 0U, 0U);
    PXP_EnableCsc1(DEMO_PXP, false);
    PXP_SetOutputBufferConfig(DEMO_PXP, &out);
    // Capture PXP state BEFORE we trigger (debug only).  Use ::-prefix
    // because we are inside an anonymous namespace, and the variables
    // are defined at global scope.
    ::s_pxp_dbg_stat_before = *(volatile uint32_t*)0x40814010u;
    ::s_pxp_dbg_ctrl_before = *(volatile uint32_t*)0x40814000u;

    PXP_Start(DEMO_PXP);

    // Robust timeout via DWT cycle counter.  100M cycles @ 800 MHz = 125 ms.
    // Deliberate spin (embeded.md rule 11): this is a benchmark that times the
    // PXP itself, run on demand from the REPL, not a pipeline path.
    uint32_t t_start = dwt_cyc();
    volatile uint32_t iters = 0;
    while (!(kPXP_CompleteFlag & PXP_GetStatusFlags(DEMO_PXP))) {
        iters++;
        if ((dwt_cyc() - t_start) > 100000000u) {
            break;
        }
    }
    ::s_pxp_dbg_stat_after = *(volatile uint32_t*)0x40814010u;
    ::s_pxp_dbg_ctrl_after = *(volatile uint32_t*)0x40814000u;
    ::s_pxp_dbg_wait_iters = iters;
    PXP_ClearStatusFlags(DEMO_PXP, kPXP_CompleteFlag);

    // CPU sees DMA result — invalidate cache.
    DCACHE_InvalidateByRange((uint32_t)s_pxp_meanref, RW * RH);

    // Per-pixel threshold against scaled-down reference.
    // Nearest lookup: src[y][x] vs ref[y/4][x/4].
    for (int y = 0; y < h; ++y) {
        const uint8_t* sr = src + y * w;
        uint8_t* dr = dst + y * w;
        const uint8_t* rf = s_pxp_meanref + (y / 4) * RW;
        for (int x = 0; x < w; ++x) {
            int v = sr[x];
            int m = rf[x / 4];
            dr[x] = (v + OFFSET < m) ? 255 : 0;
        }
    }
}


// Kernel 3: Sobel-like edge filter (3×3 |dx|+|dy|).
// Approximates the gradient computation that precedes contour finding.
__attribute__((section(".sdram_text"), noinline))
static void k_edge(const uint8_t* src, uint8_t* dst, int w, int h) {
    for (int y = 1; y < h - 1; ++y) {
        for (int x = 1; x < w - 1; ++x) {
            const uint8_t* r0 = src + (y - 1) * w + x - 1;
            const uint8_t* r1 = src + y * w + x - 1;
            const uint8_t* r2 = src + (y + 1) * w + x - 1;
            int gx = (int)r0[2] - r0[0] + 2*((int)r1[2] - r1[0]) + r2[2] - r2[0];
            int gy = (int)r2[0] - r0[0] + 2*((int)r2[1] - r0[1]) + r2[2] - r0[2];
            int g = (gx < 0 ? -gx : gx) + (gy < 0 ? -gy : gy);
            dst[y * w + x] = (uint8_t)(g > 255 ? 255 : g);
        }
    }
}

}  // namespace


// Public entry point — called from app_main at boot.  Runs each
// kernel 3 times, reports min cycle count (warm cache).
// Result struct shared between C++ kernel runner and MP binding.
struct aruco_bench_result_t {
    uint32_t w, h;
    uint32_t scan_cyc;
    uint32_t thresh_cyc;          // naive 7×7 box (baseline)
    uint32_t edge_cyc;
    uint32_t thresh_bradley_cyc;     // Bradley-Roth integral image
    uint32_t thresh_separable_cyc;   // separable 7+7 rolling sum
    uint32_t thresh_pxp_cyc;         // PXP HW scale + CPU compare
    // PXP debug capture (filled by k_adaptive_threshold_pxp).
    uint32_t pxp_stat_before_start;  // PXP STAT before our trigger
    uint32_t pxp_ctrl_before_start;  // PXP CTRL before our trigger
    uint32_t pxp_stat_after_wait;    // PXP STAT after busy-wait done/timeout
    uint32_t pxp_ctrl_after_wait;    // PXP CTRL after busy-wait
    uint32_t pxp_wait_iters;         // how many iterations the wait did
};

extern "C" __attribute__((section(".sdram_text"), noinline))
void aruco_bench_run(aruco_bench_result_t* out) {
    // Enable DWT cycle counter (idempotent).
    volatile uint32_t* DEMCR    = (volatile uint32_t*)0xE000EDFCu;
    volatile uint32_t* DWT_CTRL = (volatile uint32_t*)0xE0001000u;
    *DEMCR    |= (1u << 24);
    *DWT_CTRL |= 1u;

    init_pattern();

    uint32_t scan_min = ~0u, thresh_min = ~0u, edge_min = ~0u;
    uint32_t thresh_bradley_min = ~0u;
    uint32_t thresh_separable_min = ~0u;
    uint32_t thresh_pxp_min = ~0u;
    extern volatile uint32_t s_aruco_bench_sink;

    for (int trial = 0; trial < 3; ++trial) {
        uint32_t t0 = dwt_cyc();
        s_aruco_bench_sink = k_scan(s_gray, N);
        uint32_t t1 = dwt_cyc();
        if (t1 - t0 < scan_min) scan_min = t1 - t0;

        t0 = dwt_cyc();
        k_adaptive_threshold(s_gray, s_bin, W, H);
        t1 = dwt_cyc();
        if (t1 - t0 < thresh_min) thresh_min = t1 - t0;

        t0 = dwt_cyc();
        k_adaptive_threshold_bradley(s_gray, s_bin, W, H);
        t1 = dwt_cyc();
        if (t1 - t0 < thresh_bradley_min) thresh_bradley_min = t1 - t0;

        t0 = dwt_cyc();
        k_adaptive_threshold_separable(s_gray, s_bin, W, H);
        t1 = dwt_cyc();
        if (t1 - t0 < thresh_separable_min) thresh_separable_min = t1 - t0;

        t0 = dwt_cyc();
        k_adaptive_threshold_pxp(s_gray, s_bin, W, H);
        t1 = dwt_cyc();
        if (t1 - t0 < thresh_pxp_min) thresh_pxp_min = t1 - t0;

        t0 = dwt_cyc();
        k_edge(s_gray, s_edge, W, H);
        t1 = dwt_cyc();
        if (t1 - t0 < edge_min) edge_min = t1 - t0;
    }

    out->w = W; out->h = H;
    out->scan_cyc = scan_min;
    out->thresh_cyc = thresh_min;
    out->thresh_bradley_cyc = thresh_bradley_min;
    out->thresh_separable_cyc = thresh_separable_min;
    out->thresh_pxp_cyc = thresh_pxp_min;
    out->edge_cyc = edge_min;
    // Pass through debug captures.
    out->pxp_stat_before_start = s_pxp_dbg_stat_before;
    out->pxp_ctrl_before_start = s_pxp_dbg_ctrl_before;
    out->pxp_stat_after_wait   = s_pxp_dbg_stat_after;
    out->pxp_ctrl_after_wait   = s_pxp_dbg_ctrl_after;
    out->pxp_wait_iters        = s_pxp_dbg_wait_iters;
}
