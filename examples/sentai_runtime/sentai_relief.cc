// sentai_relief.cc -- see sentai_relief.h.  EXP-s287 / EXP-s289.
//
// Fast form (EXP-s289, variants measured by AgentNeon in agent2/cpp_opt and reproduced in
// experiments/s289_relief_port/neon_opt): no image warp and no pyramid -- the neighbour is sampled directly
// on a grid rotated by the pose prior; keyframe templates, gradients and inverse Hessians are computed once
// per keyframe and reused for all neighbours; 9x9 window, at most 8 iterations, backward pass warm-started
// from the forward result; RANSAC 60 iterations with early stop.  The first version (full warp, 2 levels,
// 11x11) is kept for reference in experiments/s289_relief_port/sentai_relief_v1_warp_lk2.cc.txt.
//
// Failure containment: every stage that cannot produce a result skips the pair or the keyframe and counts it
// in the stats; nothing here blocks, allocates or touches hardware.  Bad input (null, non-finite pose) is
// rejected with an error code before any state changes.
#include "sentai_relief.h"

#include <math.h>
#include <stdlib.h>
#ifdef RELIEF_DEBUG
#include <stdio.h>
#endif
#include <string.h>



// Functions that do not run per frame go to SDRAM: the fast on-chip RAM that holds the solver is full.
#if defined(__arm__)
#define RELIEF_COLD __attribute__((section(".sdram_text"), noinline))
#define RELIEF_NOINLINE __attribute__((noinline))
#else
#define RELIEF_COLD
#define RELIEF_NOINLINE
#endif

namespace {

constexpr int W = SENTAI_RELIEF_W, H = SENTAI_RELIEF_H, NPIX = W * H;
constexpr int RING = SENTAI_RELIEF_RING;
constexpr int MAXC = SENTAI_RELIEF_MAX_CORNERS, MAXNB = SENTAI_RELIEF_MAX_NB;
constexpr int GRID = SENTAI_RELIEF_GRID, BINS = SENTAI_RELIEF_BINS;
constexpr int MAX_LEVELS = 3;
constexpr int LEVELS = 1;
constexpr int LK_HALF_MAX = 4;
constexpr int LK_N_MAX = 2 * LK_HALF_MAX + 1;
constexpr int LK_AREA = LK_N_MAX * LK_N_MAX;
constexpr float HI_ALT_M = 9.0f;
int g_lk_half = LK_HALF_MAX;
constexpr int LK_MAX_ITER = 8;
constexpr int MAX_CAND = 4800;
constexpr int RANSAC_ITERS = 60;
#ifndef SENTAI_RELIEF_KEY_STEP
#define SENTAI_RELIEF_KEY_STEP 4
#endif
constexpr int KEY_STEP = SENTAI_RELIEF_KEY_STEP;   // every KEY_STEP-th kept frame is a keyframe
constexpr int MIN_NB = 4;
constexpr int MIN_CORNERS = 25;
constexpr float PXR = 285.36f;
constexpr float RIM = 0.82f;
constexpr float ALT_MIN = 3.0f, ALT_MAX = 14.5f, KEY_ALT_MIN = 3.5f, DALT_MAX = 0.35f;
constexpr float BASE_MIN = 0.04f, BASE_MAX = 0.18f;
#ifndef SENTAI_RELIEF_STEP_MIN
#define SENTAI_RELIEF_STEP_MIN 0.005f                // host, both cameras + dense: f1 0.819 -> 0.858, r4 0.921 -> 0.926, s4 0.911 -> 0.917; 0.008 hurts low flights
#endif
constexpr float STEP_MIN = SENTAI_RELIEF_STEP_MIN;   // least move between kept frames, as a share of the height (0 = keep all)
constexpr float FB_MAX = 0.20f;                    // forward-backward tracking error (px); 0.5 let tracks straddling an obstacle edge through (EXP-s289)
constexpr float RANSAC_PX = 0.7f;
// Dropping whole pairs on that sign is OFF.  On the recordings it adds only flight f2 (0.798 -> 0.818) and, by
// AgentNeon's count, drops 26 % of the pairs over empty ground (corners off the model are then noise, as often
// below as above).  It was never judged on the board: the two flights flown with it (m3, n4) lost their pairs
// to exchanged camera labels, not to this gate (see swap_guard in sentai_relief_task.cc).  The weighted fit
// below stays on.  Candidate replacement: agent2/safe_neg_gate (G1_B5), reproduced on the host, not flown.
#ifndef SENTAI_RELIEF_NEG_GATE
#define SENTAI_RELIEF_NEG_GATE 1
#endif
constexpr bool NEG_GATE = SENTAI_RELIEF_NEG_GATE != 0;
#ifndef SENTAI_RELIEF_NEG_WEIGHT
#define SENTAI_RELIEF_NEG_WEIGHT 2
#endif
constexpr int NEG_WEIGHT = SENTAI_RELIEF_NEG_WEIGHT;            // ground fit: each corner below the model costs this many inliers (0 = off)
// Empty-ground-safe crowd-hijack gate (G1_B5; AgentNeon, agent2/safe_neg_gate): drop pair only when a real
// epipolar-coherent population (|perp| <= RANSAC_PX) sits physically below the ground model (-3.5 m < h < -0.6 m
// and pr < -0.50 px, at least NEG_MIN_N corners and > NEG_SHARE of n_ok; no ratio to n_pos).
constexpr float NEG_SHARE = 0.12f, NEG_PX_MIN = 0.50f, NEG_H_MIN = 0.60f, NEG_H_MAX = 3.50f;
constexpr int NEG_MIN_N = 6;
constexpr float INLIER_MIN = 0.42f;
constexpr float SCALE_MIN = 0.72f, SCALE_MAX = 1.25f;
constexpr float EIG_RATIO = 20.0f;
constexpr float YAW_GAIN = 0.05f;                  // heading self-calibration, share of the seen error taken per keyframe

struct Pyr {
    const uint8_t* lv[MAX_LEVELS];
    int w[MAX_LEVELS], h[MAX_LEVELS];
};

// Precomputed keyframe corner template (LEVELS == 1).
// Interleaved [tpl, ix, iy] per pixel: single pointer & sequential cache stream in LK loop.
// ix, iy are unshifted uint8 central differences in [-255, 255]; h_xx/h_xy/h_yy include 32 * kb = 1/64
// (exact power-of-2 shift) so LK dot products fit in int32_t (max 81*8160*255 = 168.5M << INT32_MAX).
struct KeyTpl {
    uint8_t ok;
    int16_t pix[LK_AREA * 3];
    float h_xx, h_xy, h_yy;
};

struct Ctx {
    uint32_t magic;
    float max_dyaw;                               // frame pairs that differ more in yaw are not used (0 = no limit)
    float yaw_off;                                // added to the pose yaw: heading error of the pose as this camera sees it (self-estimated)
    float key_yaw_sum; int key_yaw_n;             // heading error seen by the pairs of the keyframe being solved
    float n0, e0, ku, kv, u_off, v_off;
    uint32_t count;
    sentai_relief_stats_t st;
    sentai_relief_pose_t pose[RING];
    uint8_t img[RING][NPIX];
    float eig[NPIX];
    int16_t gx[NPIX], gy[NPIX];
    uint8_t blocked[NPIX];
    uint16_t cand[MAX_CAND];
    float p0[MAXC][2];
    KeyTpl kt[MAXC];
    float res[MAXC][MAXNB][2];
    float base[MAXC][MAXNB][2];
    uint8_t cnt[MAXC];
    uint8_t hist[GRID][GRID][BINS];
    volatile uint8_t chunk_dirty[SENTAI_RELIEF_CHUNKS];
    uint32_t chunk_sent_ms[SENTAI_RELIEF_CHUNKS];
    uint32_t chunk_cursor;
    uint8_t pad_sq[GRID][GRID];                   // work area of sentai_relief_pick_pad
};

constexpr uint32_t MAGIC = 0x52454C46u;
Ctx* g = nullptr;                                 // context of the camera being solved (sentai_relief_select)
Ctx* gm = nullptr;                                // context that owns the map (camera 0); all cameras write into it
Ctx* g_ctx[2] = {nullptr, nullptr};
uint32_t (*g_clock)(void) = nullptr;
inline uint32_t now_us() { return g_clock != nullptr ? g_clock() : 0u; }


void shell_sort(float* a, int n) {
    for (int gap = n / 2; gap > 0; gap /= 2) {
        for (int i = gap; i < n; ++i) {
            const float v = a[i];
            int j = i;
            for (; j >= gap && a[j - gap] > v; j -= gap) a[j] = a[j - gap];
            a[j] = v;
        }
    }
}

float median_of(float* a, int n) {
    shell_sort(a, n);
    return (n & 1) ? a[n / 2] : 0.5f * (a[n / 2 - 1] + a[n / 2]);
}

#ifndef SENTAI_RELIEF_PLANE_DOF
#define SENTAI_RELIEF_PLANE_DOF 4                  // 8 = homography, 4 = similarity (better on all six recorded flights)
#endif
inline float norm2f(float a, float b) { return sqrtf(a * a + b * b); }

#if SENTAI_RELIEF_PLANE_DOF != 4
bool solve8(double m[8][8], double b[8], double x[8]) {
    for (int c = 0; c < 8; ++c) {
        int piv = c;
        for (int r = c + 1; r < 8; ++r)
            if (fabs(m[r][c]) > fabs(m[piv][c])) piv = r;
        if (fabs(m[piv][c]) < 1e-12) return false;
        if (piv != c) {
            for (int k = 0; k < 8; ++k) { const double t = m[c][k]; m[c][k] = m[piv][k]; m[piv][k] = t; }
            const double t = b[c]; b[c] = b[piv]; b[piv] = t;
        }
        for (int r = c + 1; r < 8; ++r) {
            const double f = m[r][c] / m[c][c];
            for (int k = c; k < 8; ++k) m[r][k] -= f * m[c][k];
            b[r] -= f * b[c];
        }
    }
    for (int r = 7; r >= 0; --r) {
        double s = b[r];
        for (int k = r + 1; k < 8; ++k) s -= m[r][k] * x[k];
        x[r] = s / m[r][r];
    }
    return true;
}
#endif

// Pair-constant rotated sampling grid precomputed once per pair in solve_pair().
struct RotGrid {
    float ca, sa, tx, ty;
    float ext_fwd, ext_bwd;      // half * (|ca| + |sa|) exact rotated square half-extent
    int32_t dcx, dcy;            // 16.16 fixed-point col step; row step is (-dcy, dcx)
    bool axis;                   // |sa| < 0.02f -> axis-aligned fast path
};

inline RotGrid make_rot_grid(float ca, float sa, float tx, float ty, int lk_half) {
    RotGrid rg;
    rg.ca = ca; rg.sa = sa; rg.tx = tx; rg.ty = ty;
    const float span_k = fabsf(ca) + fabsf(sa);
    rg.ext_fwd = static_cast<float>(lk_half) * span_k;
    rg.ext_bwd = static_cast<float>(lk_half + 1) * span_k;
    rg.dcx = static_cast<int32_t>(ca * 65536.0f);
    rg.dcy = static_cast<int32_t>(sa * 65536.0f);
    rg.axis = fabsf(sa) < 0.02f;
    return rg;
}

// Axis-aligned bilinear patch into buffer (compile-time W=160, H=120; separable ax/ay, carries p0/q0 -> 2 ldrb/px).
RELIEF_NOINLINE bool patch_axis_buf(const uint8_t* im, float cx, float cy, int half, int16_t* out) {
    const int n = 2 * half + 1;
    const float fx0 = cx - static_cast<float>(half), fy0 = cy - static_cast<float>(half);
    if (!(fx0 >= 0.0f) || !(fy0 >= 0.0f)) return false;
    const int ix = static_cast<int>(fx0), iy = static_cast<int>(fy0);
    if (ix + n >= W || iy + n >= H) return false;
    const int ax = static_cast<int>((fx0 - static_cast<float>(ix)) * 256.0f);
    const int ay = static_cast<int>((fy0 - static_cast<float>(iy)) * 256.0f);
    const uint8_t* p = im + iy * W + ix;
    for (int r = 0; r < n; ++r, p += W, out += n) {
        const uint8_t* q = p + W;
        int p0 = p[0], q0 = q[0];
        for (int c = 0; c < n; ++c) {
            const int p1 = p[c + 1], q1 = q[c + 1];
            const int top = (p0 << 8) + ax * (p1 - p0);
            const int bot = (q0 << 8) + ax * (q1 - q0);
            out[c] = static_cast<int16_t>(((top << 8) + ay * (bot - top) + 1024) >> 11);
            p0 = p1; q0 = q1;
        }
    }
    return true;
}

// Rotated bilinear patch into buffer for lk_track_bwd template (noinline -> full 14 M7 regs, zero stack spills).
RELIEF_NOINLINE bool patch_rot_buf(const uint8_t* im, float wx_c, float wy_c, int half, const RotGrid& rg, int16_t* out) {
    const float sx_c = rg.ca * wx_c - rg.sa * wy_c + rg.tx;
    const float sy_c = rg.sa * wx_c + rg.ca * wy_c + rg.ty;
    if (rg.axis) return patch_axis_buf(im, sx_c, sy_c, half, out);
    if (!(sx_c - rg.ext_bwd >= 0.0f) || !(sy_c - rg.ext_bwd >= 0.0f) ||
        sx_c + rg.ext_bwd >= static_cast<float>(W - 1) || sy_c + rg.ext_bwd >= static_cast<float>(H - 1))
        return false;
    const int n = 2 * half + 1;
    const float wx0 = wx_c - static_cast<float>(half), wy0 = wy_c - static_cast<float>(half);
    int32_t rx0 = static_cast<int32_t>((rg.ca * wx0 - rg.sa * wy0 + rg.tx) * 65536.0f);
    int32_t ry0 = static_cast<int32_t>((rg.sa * wx0 + rg.ca * wy0 + rg.ty) * 65536.0f);
    const int32_t dcx = rg.dcx, dcy = rg.dcy;
    for (int r = 0; r < n; ++r, rx0 -= dcy, ry0 += dcx, out += n) {
        int32_t sx = rx0, sy = ry0;
        for (int c = 0; c < n; ++c, sx += dcx, sy += dcy) {
            const uint8_t* p = im + (sy >> 16) * W + (sx >> 16);
            const int fx = (sx >> 8) & 255, fy = (sy >> 8) & 255;
            const int p00 = p[0], p10 = p[W];
            const int top = (p00 << 8) + fx * (p[1] - p00);
            const int bot = (p10 << 8) + fx * (p[W + 1] - p10);
            out[c] = static_cast<int16_t>(((top << 8) + fy * (bot - top) + 1024) >> 11);
        }
    }
    return true;
}

// Fused axis-aligned bilinear sample + LK dot product (shared by lk_track_fwd fast path & lk_track_bwd).
// Separable ax/ay (2 regs instead of 4 w00..w11) + carries p0/q0 (2 ldrb/px) -> zero M7 stack spills!
// Per-row int32_t rx, ry (max 9 * 8160^2 = 599M << INT32_MAX) -> float fbx, fby (zero int64_t / __aeabi_l2f).
RELIEF_NOINLINE bool patch_axis_dot(const uint8_t* im, float cx, float cy, int half, const int16_t* kp, float* fbx, float* fby) {
    const int n = 2 * half + 1;
    const float fx0 = cx - static_cast<float>(half), fy0 = cy - static_cast<float>(half);
    if (!(fx0 >= 0.0f) || !(fy0 >= 0.0f)) return false;
    const int ix = static_cast<int>(fx0), iy = static_cast<int>(fy0);
    if (ix + n >= W || iy + n >= H) return false;
    const int ax = static_cast<int>((fx0 - static_cast<float>(ix)) * 256.0f);
    const int ay = static_cast<int>((fy0 - static_cast<float>(iy)) * 256.0f);
    float sbx = 0.0f, sby = 0.0f;
    const uint8_t* p = im + iy * W + ix;
    for (int r = 0; r < n; ++r, p += W) {
        const uint8_t* q = p + W;
        int p0 = p[0], q0 = q[0];
        int32_t rx = 0, ry = 0;
        for (int c = 0; c < n; ++c, kp += 3) {
            const int p1 = p[c + 1], q1 = q[c + 1];
            const int top = (p0 << 8) + ax * (p1 - p0);
            const int bot = (q0 << 8) + ax * (q1 - q0);
            const int val = ((top << 8) + ay * (bot - top) + 1024) >> 11;
            p0 = p1; q0 = q1;
            const int d = kp[0] - val;
            rx += d * kp[1];
            ry += d * kp[2];
        }
        sbx += static_cast<float>(rx);
        sby += static_cast<float>(ry);
    }
    *fbx = sbx; *fby = sby;
    return true;
}

// Fused rotated bilinear sample + LK dot product for lk_track_fwd (noinline -> keeps sbx/sby in M7 regs!).
// kp[1], kp[2] are unshifted [-255, 255] -> sbx, sby fit in int32_t (max 81*8160*255 = 168.5M << INT32_MAX).
RELIEF_NOINLINE bool patch_rot_dot(const uint8_t* im, float wx_c, float wy_c, int half, const RotGrid& rg,
                                   const int16_t* kp, float* fbx, float* fby) {
    const float sx_c = rg.ca * wx_c - rg.sa * wy_c + rg.tx;
    const float sy_c = rg.sa * wx_c + rg.ca * wy_c + rg.ty;
    if (rg.axis) return patch_axis_dot(im, sx_c, sy_c, half, kp, fbx, fby);
    if (!(sx_c - rg.ext_fwd >= 0.0f) || !(sy_c - rg.ext_fwd >= 0.0f) ||
        sx_c + rg.ext_fwd >= static_cast<float>(W - 1) || sy_c + rg.ext_fwd >= static_cast<float>(H - 1))
        return false;
    const int n = 2 * half + 1;
    const float wx0 = wx_c - static_cast<float>(half), wy0 = wy_c - static_cast<float>(half);
    int32_t rx0 = static_cast<int32_t>((rg.ca * wx0 - rg.sa * wy0 + rg.tx) * 65536.0f);
    int32_t ry0 = static_cast<int32_t>((rg.sa * wx0 + rg.ca * wy0 + rg.ty) * 65536.0f);
    const int32_t dcx = rg.dcx, dcy = rg.dcy;
    int32_t sbx = 0, sby = 0;
    for (int r = 0; r < n; ++r, rx0 -= dcy, ry0 += dcx) {
        int32_t sx = rx0, sy = ry0;
        for (int c = 0; c < n; ++c, sx += dcx, sy += dcy, kp += 3) {
            const uint8_t* p = im + (sy >> 16) * W + (sx >> 16);
            const int fx = (sx >> 8) & 255, fy = (sy >> 8) & 255;
            const int p00 = p[0], p10 = p[W];
            const int top = (p00 << 8) + fx * (p[1] - p00);
            const int bot = (p10 << 8) + fx * (p[W + 1] - p10);
            const int val = ((top << 8) + fy * (bot - top) + 1024) >> 11;
            const int d = kp[0] - val;
            sbx += d * kp[1];
            sby += d * kp[2];
        }
    }
    *fbx = static_cast<float>(sbx);
    *fby = static_cast<float>(sby);
    return true;
}

int detect_corners(const uint8_t* im, float (*out)[2], float alt) {
    const float cx = (W - 1) * 0.5f, cy = (H - 1) * 0.5f;
    const int x0 = static_cast<int>(cx - RIM * W * 0.5f) - 1, x1 = static_cast<int>(cx + RIM * W * 0.5f) + 2;
    const int y0 = static_cast<int>(cy - RIM * H * 0.5f) - 1, y1 = static_cast<int>(cy + RIM * H * 0.5f) + 2;
    // Exact per-row rim [rx0, rx1] trimmed against exact float32 predicate (0-pixel diff, zero per-pixel vdiv).
    uint8_t rx0[H], rx1[H];
    constexpr float rim2 = RIM * RIM;
    for (int y = y0 - 1; y <= y1 + 1; ++y) {
        const float vn = (static_cast<float>(y) - cy) / (H * 0.5f);
        const float vn2 = vn * vn, rem = rim2 - vn2;
        int lo = 255, hi = 0;
        if (rem > 0.0f) {
            const float dx = sqrtf(rem) * (W * 0.5f);
            lo = static_cast<int>(cx - dx);
            hi = static_cast<int>(cx + dx);
            if (lo < x0) lo = x0;
            if (hi > x1) hi = x1;
            while (lo <= hi) { const float un = (static_cast<float>(lo) - cx) / (W * 0.5f); if (un * un + vn2 < rim2) break; ++lo; }
            while (hi >= lo) { const float un = (static_cast<float>(hi) - cx) / (W * 0.5f); if (un * un + vn2 < rim2) break; --hi; }
        }
        rx0[y] = static_cast<uint8_t>(lo); rx1[y] = static_cast<uint8_t>(hi);
    }
    // Single-body sliding Sobel: 3 uint8 loads/px instead of 12 (compact .text, 100% bit-exact).
    for (int y = y0 - 1; y <= y1 + 1; ++y) {
        const uint8_t* pm = im + (y - 1) * W;
        const uint8_t* pc = im + y * W;
        const uint8_t* pp = im + (y + 1) * W;
        int16_t* ox = g->gx + y * W;
        int16_t* oy = g->gy + y * W;
        int s0 = 0, s1 = 0, d0 = 0, d1 = 0;
        for (int x = x0 - 2; x <= x1 + 2; ++x) {
            const int s2 = pm[x] + 2 * pc[x] + pp[x];
            const int d2 = pp[x] - pm[x];
            if (x >= x0) {
                ox[x - 1] = static_cast<int16_t>(s2 - s0);
                oy[x - 1] = static_cast<int16_t>(d0 + 2 * d1 + d2);
            }
            s0 = s1; s1 = s2; d0 = d1; d1 = d2;
        }
    }
    // Single-body sliding 3-col structure tensor (3x fewer ldrsh + mla, skips outside rim+1 halo, 100% bit-exact).
    float vmax = 0.0f;
    for (int y = y0; y <= y1; ++y) {
        int hx0 = rx0[y], hx1 = rx1[y];
        if (rx0[y - 1] < hx0) hx0 = rx0[y - 1];
        if (rx0[y + 1] < hx0) hx0 = rx0[y + 1];
        if (rx1[y - 1] > hx1) hx1 = rx1[y - 1];
        if (rx1[y + 1] > hx1) hx1 = rx1[y + 1];
        if (hx0 > hx1) continue;
        hx0 = hx0 - 1 < x0 ? x0 : hx0 - 1;
        hx1 = hx1 + 1 > x1 ? x1 : hx1 + 1;
        const int16_t* gx0 = g->gx + (y - 1) * W;
        const int16_t* gx1 = gx0 + W;
        const int16_t* gx2 = gx1 + W;
        const int16_t* gy0 = g->gy + (y - 1) * W;
        const int16_t* gy1 = gy0 + W;
        const int16_t* gy2 = gy1 + W;
        float* eo = g->eig + y * W;
        const int rlo = rx0[y], rhi = rx1[y];
        int xx0 = 0, yy0 = 0, xy0 = 0, xx1 = 0, yy1 = 0, xy1 = 0;
        for (int x = hx0 - 1; x <= hx1 + 1; ++x) {
            const int x_0 = gx0[x], y_0 = gy0[x];
            const int x_1 = gx1[x], y_1 = gy1[x];
            const int x_2 = gx2[x], y_2 = gy2[x];
            const int xx2 = x_0 * x_0 + x_1 * x_1 + x_2 * x_2;
            const int yy2 = y_0 * y_0 + y_1 * y_1 + y_2 * y_2;
            const int xy2 = x_0 * y_0 + x_1 * y_1 + x_2 * y_2;
            const int xc = x - 1;
            if (xc >= hx0) {
                const float a = static_cast<float>(xx0 + xx1 + xx2);
                const float c = static_cast<float>(yy0 + yy1 + yy2);
                const float b = static_cast<float>(xy0 + xy1 + xy2);
                const float e = 0.5f * (a + c) - sqrtf(0.25f * (a - c) * (a - c) + b * b);
                eo[xc] = e;
                if (xc >= rlo && xc <= rhi && e > vmax) vmax = e;
            }
            xx0 = xx1; yy0 = yy1; xy0 = xy1;
            xx1 = xx2; yy1 = yy2; xy1 = xy2;
        }
    }
    const float thr = (alt > HI_ALT_M ? 0.003f : 0.01f) * vmax;
    int nc = 0;
    for (int y = y0 + 1; y < y1; ++y) {
        if (rx0[y] > rx1[y]) continue;
        int xlo = rx0[y], xhi = rx1[y];
        if (xlo < x0 + 1) xlo = x0 + 1;
        if (xhi > x1 - 1) xhi = x1 - 1;
        const float* row = g->eig + y * W;
        for (int x = xlo; x <= xhi; ++x) {
            const float e = row[x];
            if (e <= thr || e <= 0.0f) continue;
            const float* q = row + x;
            if (e < q[-1] || e < q[1] || e < q[-W] || e < q[W] || e < q[-W - 1] || e < q[-W + 1] || e < q[W - 1] || e < q[W + 1]) continue;
            if (nc >= MAX_CAND) { g->st.cand_overflow++; continue; }
            g->cand[nc++] = static_cast<uint16_t>(y * W + x);
        }
    }
    uint16_t* hp = g->cand;
    for (int i = nc / 2 - 1; i >= 0; --i) {
        int r = i;
        for (int guard = 0; guard < 16; ++guard) {
            int m = r;
            const int l = 2 * r + 1, rr = 2 * r + 2;
            if (l < nc && g->eig[hp[l]] > g->eig[hp[m]]) m = l;
            if (rr < nc && g->eig[hp[rr]] > g->eig[hp[m]]) m = rr;
            if (m == r) break;
            const uint16_t t = hp[r]; hp[r] = hp[m]; hp[m] = t; r = m;
        }
    }
    memset(g->blocked, 0, sizeof(g->blocked));
    int n_out = 0;
    for (int left = nc; left > 0 && n_out < MAXC; --left) {
        const uint16_t top = hp[0];
        hp[0] = hp[left - 1];
        int r = 0;
        for (int guard = 0; guard < 16; ++guard) {
            int m = r;
            const int l = 2 * r + 1, rr = 2 * r + 2;
            if (l < left - 1 && g->eig[hp[l]] > g->eig[hp[m]]) m = l;
            if (rr < left - 1 && g->eig[hp[rr]] > g->eig[hp[m]]) m = rr;
            if (m == r) break;
            const uint16_t t = hp[r]; hp[r] = hp[m]; hp[m] = t; r = m;
        }
        if (g->blocked[top]) continue;
        const int x = top % W, y = top / W;
        out[n_out][0] = static_cast<float>(x); out[n_out][1] = static_cast<float>(y); ++n_out;
        for (int dy = -4; dy <= 4; ++dy)
            for (int dx = -4; dx <= 4; ++dx)
                if (dx * dx + dy * dy < 25) g->blocked[(y + dy) * W + (x + dx)] = 1;
    }
    return n_out;
}

void precompute_key_templates(const Pyr& pyr_s, int nc) {
    const uint8_t* im = pyr_s.lv[0];
    const int lk_half = g_lk_half, lk_n = 2 * lk_half + 1, lk_area = lk_n * lk_n;
    const int n2 = lk_n + 2;
    const float k = 0.25f;                                   // (32*32)/(64*64) = 1/4, exact
    const float kb = 1.0f / 64.0f;                           // 32 / (32*64) = 1/64, exact
    const float min_t = static_cast<float>(lk_area);
    const float min_t2 = min_t * min_t;
    const float eig_k = (EIG_RATIO + 1.0f) * (EIG_RATIO + 1.0f);
    for (int i = 0; i < nc; ++i) {
        KeyTpl& kt = g->kt[i];
        kt.ok = 0;
        const int ix0 = static_cast<int>(g->p0[i][0]) - (lk_half + 1);
        const int iy0 = static_cast<int>(g->p0[i][1]) - (lk_half + 1);
        if (ix0 < 0 || iy0 < 0 || ix0 + n2 > W || iy0 + n2 > H) continue;
        int32_t sxx = 0, sxy = 0, syy = 0;                   // max 81*255^2 = 5.27M << INT32_MAX
        int16_t* dst = kt.pix;
        for (int r = 0; r < lk_n; ++r) {
            const uint8_t* p = im + (iy0 + r + 1) * W + (ix0 + 1);
            for (int c = 0; c < lk_n; ++c, dst += 3) {
                const int dx = static_cast<int>(p[c + 1]) - static_cast<int>(p[c - 1]);
                const int dy = static_cast<int>(p[c + W]) - static_cast<int>(p[c - W]);
                dst[0] = static_cast<int16_t>(static_cast<int>(p[c]) << 5);
                dst[1] = static_cast<int16_t>(dx);
                dst[2] = static_cast<int16_t>(dy);
                sxx += dx * dx; sxy += dx * dy; syy += dy * dy;
            }
        }
        const float gxx = static_cast<float>(sxx) * k, gxy = static_cast<float>(sxy) * k, gyy = static_cast<float>(syy) * k;
        const float det = gxx * gyy - gxy * gxy;
        const float tr = gxx + gyy;
        // Algebraic equivalence (zero sqrtf):
        // min_eig > T  <=>  tr > 2*T && det + T*T > T*tr;  max_eig <= R*min_eig  <=>  R*tr^2 <= (R+1)^2*det.
        if (det > 1e-3f && tr > 2.0f * min_t && det + min_t2 > min_t * tr && EIG_RATIO * tr * tr <= eig_k * det) {
            const float inv_kb = kb / det;
            kt.h_xx = gyy * inv_kb;
            kt.h_xy = gxy * inv_kb;
            kt.h_yy = gxx * inv_kb;
            kt.ok = 1;
        }
    }
}

// Forward tracking: keyframe corner i -> neighbor (fused rotated sample + int32 dot product).
bool lk_track_fwd(const uint8_t* im_k, int ci, float px, float py, const RotGrid& rg, float* qx, float* qy) {
    const KeyTpl& kt = g->kt[ci];
    if (!kt.ok) return false;
    const int lk_half = g_lk_half;
    const int16_t* kp = kt.pix;
    const float hxx = kt.h_xx, hxy = kt.h_xy, hyy = kt.h_yy;
    float vx = 0.0f, vy = 0.0f;
    for (int it = 0; it < LK_MAX_ITER; ++it) {
        float fbx, fby;
        if (!patch_rot_dot(im_k, px + vx, py + vy, lk_half, rg, kp, &fbx, &fby)) return false;
        const float dx = hxx * fbx - hxy * fby, dy = hyy * fby - hxy * fbx;
        vx += dx; vy += dy;
        if (dx * dx + dy * dy < 0.03f * 0.03f) break;
    }
    *qx = px + vx; *qy = py + vy;
    return isfinite(*qx) && isfinite(*qy);
}

// Backward tracking: neighbor (x1, y1) -> keyframe (xb, yb), warm-started from (-vx_fwd, -vy_fwd).
bool lk_track_bwd(const uint8_t* im_k, const uint8_t* im_s, float x1, float y1, float init_vx, float init_vy,
                  const RotGrid& rg, float* qx, float* qy) {
    const int lk_half = g_lk_half, lk_n = 2 * lk_half + 1, lk_area = lk_n * lk_n;
    int16_t tpl[(LK_N_MAX + 2) * (LK_N_MAX + 2)], kp[LK_AREA * 3];
    if (!patch_rot_buf(im_k, x1, y1, lk_half + 1, rg, tpl)) return false;
    float fxx = 0.0f, fxy = 0.0f, fyy = 0.0f;
    const int n2 = lk_n + 2;
    int16_t* dst = kp;
    for (int r = 0; r < lk_n; ++r) {
        const int16_t* t = tpl + (r + 1) * n2 + 1;
        int32_t rxx = 0, rxy = 0, ryy = 0;                   // max 9 * 8160^2 = 599M << INT32_MAX
        for (int c = 0; c < lk_n; ++c, dst += 3) {
            const int dx = t[c + 1] - t[c - 1], dy = t[c + n2] - t[c - n2];
            dst[0] = t[c]; dst[1] = static_cast<int16_t>(dx); dst[2] = static_cast<int16_t>(dy);
            rxx += dx * dx; rxy += dx * dy; ryy += dy * dy;
        }
        fxx += static_cast<float>(rxx); fxy += static_cast<float>(rxy); fyy += static_cast<float>(ryy);
    }
    const float k = 1.0f / (64.0f * 64.0f);
    const float gxx = fxx * k, gxy = fxy * k, gyy = fyy * k;
    const float det = gxx * gyy - gxy * gxy;
    const float tr = gxx + gyy, min_t = static_cast<float>(lk_area);
    if (!(det > 1e-3f && tr > 2.0f * min_t && det + min_t * min_t > min_t * tr)) return false;
    const float inv_kb = (1.0f / (32.0f * 64.0f)) / det;
    const float hxx = gyy * inv_kb, hxy = gxy * inv_kb, hyy = gxx * inv_kb;
    float vx = init_vx, vy = init_vy;
    for (int it = 0; it < LK_MAX_ITER; ++it) {
        float fbx, fby;
        if (!patch_axis_dot(im_s, x1 + vx, y1 + vy, lk_half, kp, &fbx, &fby)) return false;
        const float dx = hxx * fbx - hxy * fby, dy = hyy * fby - hxy * fbx;
        vx += dx; vy += dy;
        if (dx * dx + dy * dy < 0.03f * 0.03f) break;
    }
    *qx = x1 + vx; *qy = y1 + vy;
    return isfinite(*qx) && isfinite(*qy);
}

struct Hom { double h[9]; };

inline void hom_apply(const Hom& m, double x, double y, double* u, double* v) {
#if SENTAI_RELIEF_PLANE_DOF == 4
    *u = m.h[0] * x + m.h[1] * y + m.h[2];
    *v = m.h[3] * x + m.h[4] * y + m.h[5];
#else
    const double d = m.h[6] * x + m.h[7] * y + m.h[8];
    const double inv = fabs(d) > 1e-12 ? 1.0 / d : 0.0;
    *u = (m.h[0] * x + m.h[1] * y + m.h[2]) * inv;
    *v = (m.h[3] * x + m.h[4] * y + m.h[5]) * inv;
#endif
}

#if SENTAI_RELIEF_PLANE_DOF != 4
bool hom_fit(const float (*src)[2], const float (*dst)[2], const int16_t* idx, int n, Hom* out) {
    double m[8][8], b[8], x[8];
    memset(m, 0, sizeof(m)); memset(b, 0, sizeof(b));
    for (int i = 0; i < n; ++i) {
        const double sx = src[idx[i]][0], sy = src[idx[i]][1], u = dst[idx[i]][0], v = dst[idx[i]][1];
        const double r1[8] = {sx, sy, 1.0, 0.0, 0.0, 0.0, -sx * u, -sy * u};
        const double r2[8] = {0.0, 0.0, 0.0, sx, sy, 1.0, -sx * v, -sy * v};
        for (int j = 0; j < 8; ++j) {
            for (int k = 0; k < 8; ++k) m[j][k] += r1[j] * r1[k] + r2[j] * r2[k];
            b[j] += r1[j] * u + r2[j] * v;
        }
    }
    if (!solve8(m, b, x)) return false;
    for (int j = 0; j < 8; ++j) out->h[j] = x[j];
    out->h[8] = 1.0;
    return true;
}
#endif

// Similarity (scale, rotation, shift) by least squares: what the ground does between two frames of a camera
// that looks straight down, once roll and pitch are taken out by the pose prior.  With 4 parameters instead
// of 8 the plane cannot bend onto people standing on it (AgentNeon, f1 audit; EXP-s289).
RELIEF_COLD bool sim_fit(const float (*src)[2], const float (*dst)[2], const int16_t* idx, int n, Hom* out) {
    double mx = 0, my = 0, mu = 0, mv = 0;
    for (int i = 0; i < n; ++i) { mx += src[idx[i]][0]; my += src[idx[i]][1]; mu += dst[idx[i]][0]; mv += dst[idx[i]][1]; }
    mx /= n; my /= n; mu /= n; mv /= n;
    double sxx = 0, sa = 0, sb = 0;
    for (int i = 0; i < n; ++i) {
        const double x = src[idx[i]][0] - mx, y = src[idx[i]][1] - my, u = dst[idx[i]][0] - mu, v = dst[idx[i]][1] - mv;
        sxx += x * x + y * y; sa += x * u + y * v; sb += x * v - y * u;
    }
    if (!(sxx > 1e-9)) return false;
    const double a = sa / sxx, b = sb / sxx;
    out->h[0] = a; out->h[1] = -b; out->h[2] = mu - a * mx + b * my;
    out->h[3] = b; out->h[4] = a; out->h[5] = mv - b * mx - a * my;
    out->h[6] = 0.0; out->h[7] = 0.0; out->h[8] = 1.0;
    return true;
}

constexpr int PLANE_DOF = SENTAI_RELIEF_PLANE_DOF;
constexpr int PLANE_PICK = PLANE_DOF == 4 ? 2 : 4, PLANE_MIN = PLANE_DOF == 4 ? 4 : 8;
inline bool plane_fit(const float (*src)[2], const float (*dst)[2], const int16_t* idx, int n, Hom* out) {
#if SENTAI_RELIEF_PLANE_DOF == 4
    return sim_fit(src, dst, idx, n, out);
#else
    return hom_fit(src, dst, idx, n, out);
#endif
}

// (ux, uy): unit vector of the baseline in the image.  A corner off the model AGAINST the baseline would lie
// below the ground; a model with such corners sits on something above the ground (a crowd) and is scored
// down, so the fit prefers the lowest plane (NEG_WEIGHT 0: plain inlier count).
int hom_ransac(const float (*src_px)[2], const float (*dst_px)[2], int n, float ux, float uy, Hom* out, uint8_t* inl) {
    float src[MAXC][2], dst[MAXC][2], ddx[MAXC], ddy[MAXC];
    int16_t idx[MAXC];
    const double sc = 1.0 / 80.0;
    for (int i = 0; i < n; ++i) {
        src[i][0] = static_cast<float>((src_px[i][0] - 80.0) * sc); src[i][1] = static_cast<float>((src_px[i][1] - 60.0) * sc);
        dst[i][0] = static_cast<float>((dst_px[i][0] - 80.0) * sc); dst[i][1] = static_cast<float>((dst_px[i][1] - 60.0) * sc);
        ddx[i] = src[i][0] - dst[i][0]; ddy[i] = src[i][1] - dst[i][1];
    }
    const double thr2 = (RANSAC_PX * sc) * (RANSAC_PX * sc);
    uint32_t rng = 0x1234567u;
    int best = 0, best_sv = -1000000;
    Hom hb;
    memset(&hb, 0, sizeof(hb));
    const double neg_thr = RANSAC_PX * sc;
    const int early_thr = static_cast<int>(0.72f * static_cast<float>(n));
#if SENTAI_RELIEF_PLANE_DOF == 4
    // Hardware float 60-iter RANSAC using delta-from-identity (da = a - 1, Sterbenz cancellation-free):
    // eliminates ~97% of soft-float double calls in us_plane on Cortex-M7 fpv5-sp-d16 while staying bit-exact!
    const float thr2f = static_cast<float>(thr2), neg_thrf = static_cast<float>(neg_thr);
    const uint32_t un = static_cast<uint32_t>(n);
    for (int it = 0; it < RANSAC_ITERS; ++it) {
        rng = rng * 1664525u + 1013904223u;
        const int p0 = static_cast<int>((rng >> 8) % un);
        rng = rng * 1664525u + 1013904223u;
        const int p1 = static_cast<int>((rng >> 8) % un);
        if (p0 == p1) continue;
        const float dx = src[p1][0] - src[p0][0], dy = src[p1][1] - src[p0][1];
        const float sxx = dx * dx + dy * dy;
        if (!(sxx > 2e-9f)) continue;
        const float ddu = ddx[p0] - ddx[p1], ddv = ddy[p0] - ddy[p1];
        const float inv = 1.0f / sxx;
        const float da = (dx * ddu + dy * ddv) * inv, b = (dx * ddv - dy * ddu) * inv;
        const float mx = 0.5f * (src[p0][0] + src[p1][0]), my = 0.5f * (src[p0][1] + src[p1][1]);
        const float tx = -0.5f * (ddx[p0] + ddx[p1]) - da * mx + b * my;
        const float ty = -0.5f * (ddy[p0] + ddy[p1]) - b * mx - da * my;
        int cnt = 0, n_neg = 0;
        for (int i = 0; i < n; ++i) {
            const float sx = src[i][0], sy = src[i][1];
            const float du = da * sx - b * sy + tx + ddx[i];
            const float dv = b * sx + da * sy + ty + ddy[i];
            if (du * du + dv * dv < thr2f) ++cnt;
            else if (du * ux + dv * uy < -neg_thrf) ++n_neg;
        }
        const int sv = cnt - NEG_WEIGHT * n_neg;
        if (cnt >= PLANE_MIN && sv > best_sv) {
            best_sv = sv; best = cnt;
            const double a = 1.0 + static_cast<double>(da);
            hb.h[0] = a; hb.h[1] = -static_cast<double>(b); hb.h[2] = static_cast<double>(tx);
            hb.h[3] = static_cast<double>(b); hb.h[4] = a; hb.h[5] = static_cast<double>(ty);
            hb.h[6] = 0.0; hb.h[7] = 0.0; hb.h[8] = 1.0;
            if (sv >= early_thr && it >= 12) break;
        }
    }
#else
    for (int it = 0; it < RANSAC_ITERS; ++it) {
        int16_t pick[4];
        bool ok = true;
        for (int j = 0; j < PLANE_PICK; ++j) {
            rng = rng * 1664525u + 1013904223u;
            pick[j] = static_cast<int16_t>((rng >> 8) % static_cast<uint32_t>(n));
            for (int k = 0; k < j; ++k) ok = ok && pick[k] != pick[j];
        }
        Hom hc;
        if (!ok || !plane_fit(src, dst, pick, PLANE_PICK, &hc)) continue;
        int cnt = 0, n_neg = 0;
        for (int i = 0; i < n; ++i) {
            double u, v;
            hom_apply(hc, src[i][0], src[i][1], &u, &v);
            const double du = u - dst[i][0], dv = v - dst[i][1];
            if (du * du + dv * dv < thr2) ++cnt;
            else if (du * ux + dv * uy < -neg_thr) ++n_neg;
        }
        const int sv = cnt - NEG_WEIGHT * n_neg;
        if (cnt >= PLANE_MIN && sv > best_sv) {
            best_sv = sv; best = cnt; hb = hc;
            if (sv >= early_thr && it >= 12) break;
        }
    }
#endif
    if (best < PLANE_MIN) return 0;
    int n_in = 0;
    for (int pass = 0; pass < 2; ++pass) {
        n_in = 0;
        for (int i = 0; i < n; ++i) {
            double u, v;
            hom_apply(hb, src[i][0], src[i][1], &u, &v);
            const double du = u - dst[i][0], dv = v - dst[i][1];
            inl[i] = (du * du + dv * dv < thr2) ? 1 : 0;
            if (inl[i]) idx[n_in++] = static_cast<int16_t>(i);
        }
        Hom hr;
        if (n_in < PLANE_MIN || !plane_fit(src, dst, idx, n_in, &hr)) return 0;
        hb = hr;
    }
    const double* a = hb.h;
    const double t[9] = {a[0] * sc, a[1] * sc, a[2] - a[0] - 0.75 * a[1],
                         a[3] * sc, a[4] * sc, a[5] - a[3] - 0.75 * a[4],
                         a[6] * sc, a[7] * sc, a[8] - a[6] - 0.75 * a[7]};
    for (int j = 0; j < 3; ++j) {
        out->h[j] = 80.0 * t[j] + 80.0 * t[6 + j];
        out->h[3 + j] = 80.0 * t[3 + j] + 60.0 * t[6 + j];
        out->h[6 + j] = t[6 + j];
    }
    return n_in;
}

// Dense obstacle evidence (EXP-s289, AgentNeon's M4): work area of its own (sentai_relief_set_dense), used for
// the nadir camera only.  Without it the solver runs as before.
struct DensePair { Hom hr; float c, sn, tx, ty, zx, zy, bx, by, bn; int sk; };
constexpr int DHYP = 6, DTAP = 9, DPAIRS = 2;
struct Dense {
    uint32_t magic;
    int np;                                       // pairs of the keyframe being solved (rising baseline)
    DensePair pair[MAXNB];
    float rsum[GRID][GRID];                       // per cell: sum of the margins of the pixels that looked at it
    uint16_t rn[GRID][GRID];                      // and their number
    uint8_t wk[DPAIRS][NPIX], vk[DPAIRS][NPIX];   // neighbour frames brought onto the keyframe by their ground model
};
Dense* gd = nullptr;

inline int ring_slot(uint32_t frame) { return static_cast<int>(frame % RING); }

int select_neighbours(uint32_t s, uint32_t* nb) {
    const sentai_relief_pose_t& ps = g->pose[ring_slot(s)];
    float bl[RING];
    uint32_t fr[RING];
    int n = 0;
    const uint32_t first = s >= RING - 1 ? s - (RING - 1) : 0;
    for (uint32_t k = first; k < s; ++k) {
        const sentai_relief_pose_t& pk = g->pose[ring_slot(k)];
        if (pk.alt < ALT_MIN || pk.alt > ALT_MAX || fabsf(pk.alt - ps.alt) > DALT_MAX) continue;
        const float b = norm2f(pk.n - ps.n, pk.e - ps.e);
        const float bmin = ps.alt > HI_ALT_M ? 0.06f : BASE_MIN;
        if (b < bmin * ps.alt || b > BASE_MAX * ps.alt) continue;
        int j = n++;
        for (; j > 0 && bl[j - 1] > b; --j) { bl[j] = bl[j - 1]; fr[j] = fr[j - 1]; }
        bl[j] = b; fr[j] = k;
    }
    if (n <= MAXNB) {
        for (int i = 0; i < n; ++i) nb[i] = fr[i];
        return n;
    }
    for (int i = 0; i < MAXNB; ++i)
        nb[i] = fr[lrintf(static_cast<float>(i) * static_cast<float>(n - 1) / static_cast<float>(MAXNB - 1))];
    return MAXNB;
}

bool solve_pair(uint32_t s, uint32_t k, const Pyr& pyr_s, int nc) {
    const sentai_relief_pose_t& ps = g->pose[ring_slot(s)];
    const sentai_relief_pose_t& pk = g->pose[ring_slot(k)];
    const float zs = ps.alt, tn = pk.n - ps.n, te = pk.e - ps.e;
    const float cys = cosf(ps.yaw + g->yaw_off), sys = sinf(ps.yaw + g->yaw_off);
    const float df = tn * cys + te * sys, dr = -tn * sys + te * cys;
    const float bpx = (W / 4.0f) * df / (g->ku * zs), bpy = (H / 4.0f) * dr / (g->kv * zs);
    if (norm2f(bpx, bpy) < 2.2f) return false;
    if (g->max_dyaw > 0.0f && fabsf(pk.yaw - ps.yaw) > g->max_dyaw) return false;
    const float dyaw = pk.yaw - ps.yaw, cyk = cosf(pk.yaw + g->yaw_off), syk = sinf(pk.yaw + g->yaw_off);
    const float dfk = tn * cyk + te * syk, drk = -tn * syk + te * cyk;
    const float du = (W / 2.0f) * dfk / (g->ku * zs) + (PXR / 2.0f) * (pk.pitch - ps.pitch);
    const float dv = (H / 2.0f) * drk / (g->kv * zs) - (PXR / 2.0f) * (pk.roll - ps.roll);
    // A yaw change turns the image about the principal point (the pixel under the camera), which is the image
    // centre shifted by the offsets; for a ground-rectified forward view it lies far outside the image.
    const float c = cosf(-dyaw), sn = sinf(-dyaw), cx = W / 2.0f + 0.5f * g->u_off, cy = H / 2.0f + 0.5f * g->v_off;
    const float tx = cx - c * cx + sn * cy + du, ty = cy - sn * cx - c * cy + dv;

    const uint32_t t_a = now_us();
    Pyr pyr_k;
    // ZERO warp_rigid, ZERO per-neighbor build_pyr! Point straight at ring slot k!
    const int sk = ring_slot(k);
    pyr_k.lv[0] = g->img[sk]; pyr_k.w[0] = W; pyr_k.h[0] = H;
    pyr_k.lv[1] = nullptr; pyr_k.w[1] = 0; pyr_k.h[1] = 0;
    pyr_k.lv[2] = nullptr; pyr_k.w[2] = 0; pyr_k.h[2] = 0;
    const uint32_t t_b = now_us();
    g->st.us_warp += t_b - t_a;

    const RotGrid rg = make_rot_grid(c, sn, tx, ty, g_lk_half);
    const uint8_t* im_k = pyr_k.lv[0];
    const uint8_t* im_s = pyr_s.lv[0];
    float a[MAXC][2], q0[MAXC][2];
    int16_t id[MAXC];
    int n_ok = 0;
    for (int i = 0; i < nc; ++i) {
        if (n_ok + (nc - i) < 20) break;
        float x1, y1, xb, yb;
        if (!lk_track_fwd(im_k, i, g->p0[i][0], g->p0[i][1], rg, &x1, &y1)) continue;
        if (x1 < 4.0f || x1 >= W - 4.0f || y1 < 4.0f || y1 >= H - 4.0f) continue;
        if (!lk_track_bwd(im_k, im_s, x1, y1, g->p0[i][0] - x1, g->p0[i][1] - y1, rg, &xb, &yb)) continue;
        const float ex = xb - g->p0[i][0], ey = yb - g->p0[i][1];
        if (ex * ex + ey * ey >= FB_MAX * FB_MAX) continue;
        a[n_ok][0] = x1; a[n_ok][1] = y1; q0[n_ok][0] = g->p0[i][0]; q0[n_ok][1] = g->p0[i][1];
        id[n_ok++] = static_cast<int16_t>(i);
    }
    const uint32_t t_c = now_us();
    g->st.us_track += t_c - t_b;
    if (n_ok < 20) { g->st.pairs_lk_fail++; return false; }
    Hom hr;
    uint8_t inl[MAXC];
    const float bnu = norm2f(bpx, bpy) + 1e-6f;
    const int n_in = hom_ransac(a, q0, n_ok, bpx / bnu, bpy / bnu, &hr, inl);
    g->st.us_plane += now_us() - t_c;
    if (n_in == 0 || static_cast<float>(n_in) < INLIER_MIN * static_cast<float>(n_ok)) { g->st.pairs_h_fail++; return false; }
    // Scale check: image shift of the ground between the two frames against the pose baseline.  hr maps the
    // neighbour, already turned and shifted by the pose prior, onto the keyframe; for the ground plane and a
    // true baseline of scale * B it moves the image centre by -(scale - 1) * B, whatever the yaw change and
    // wherever the principal point lies (found by AgentNeon: the old form assumed the image centre is the
    // pivot of the yaw turn, wrong for the forward camera's rectified view).
    const double ccx = 79.0, ccy = 59.0;
    double hx, hy;
    hom_apply(hr, ccx, ccy, &hx, &hy);
    const float bix = bpx - static_cast<float>(0.5 * (hx - ccx)), biy = bpy - static_cast<float>(0.5 * (hy - ccy));
    const float scale = (bix * bpx + biy * bpy) / (bpx * bpx + bpy * bpy + 1e-6f);
    if (scale < SCALE_MIN || scale > SCALE_MAX) { g->st.pairs_scale_fail++; return false; }
    // Angle from the baseline the poses predict to the one the image shows: the heading error of the pose
    // (PX4 yaw bias plus camera mount yaw), seen by every pair; averaged in the stats.
    const float yerr = atan2f(bpx * biy - bpy * bix, bpx * bix + bpy * biy);
    const float b160x = 2.0f * scale * bpx, b160y = 2.0f * scale * bpy;
    float rx[MAXC], ry[MAXC], mx[MAXC], my[MAXC];
    int nm = 0;
    for (int i = 0; i < n_ok; ++i) {
        double u, v;
        hom_apply(hr, a[i][0], a[i][1], &u, &v);
        rx[i] = static_cast<float>(u) - q0[i][0]; ry[i] = static_cast<float>(v) - q0[i][1];
        if (inl[i]) { mx[nm] = rx[i]; my[nm] = ry[i]; ++nm; }
    }
    float zx = 0.0f, zy = 0.0f;
    if (nm >= 10) { zx = median_of(mx, nm); zy = median_of(my, nm); }
    // Ground model caught on a crowd: over many people most corners sit on heads and shoulders, and the plane
    // fit can settle on them instead of the pavement (seen at 11 m, where the scale check no longer rejects
    // it: flight f2 0.764 -> 0.83).  Then the real ground shows parallax AGAINST the baseline, i.e. below the
    // "ground", which nothing is.  Such a pair is dropped.  Found and tuned by AgentNeon (agent2/f2_diag).
    if (NEG_GATE) {
        const float bn = norm2f(bpx, bpy) + 1e-6f, ux = bpx / bn, uy = bpy / bn;
        const float b160 = norm2f(b160x, b160y);
        const float pr_hi = -fmaxf(NEG_PX_MIN, b160 * NEG_H_MIN / (zs + NEG_H_MIN));
        const float pr_lo = -b160 * NEG_H_MAX / (zs + NEG_H_MAX);
        int n_neg = 0;
        for (int i = 0; i < n_ok; ++i) {
            const float dx = rx[i] - zx, dy = ry[i] - zy;
            const float pr = dx * ux + dy * uy, perp = fabsf(-dx * uy + dy * ux);
            if (perp <= RANSAC_PX && pr < pr_hi && pr > pr_lo) ++n_neg;
        }
        if (n_neg >= NEG_MIN_N && static_cast<float>(n_neg) > NEG_SHARE * static_cast<float>(n_ok)) { g->st.pairs_neg_fail++; return false; }
    }
    g->st.yaw_err_sum += yerr; g->st.yaw_err_n++;
    // Along-track test of the pose time stamp: in a turn, a pose that is d metres ahead of the image along
    // the path turns the baseline by curvature * d.  Sums for the regression of the heading error on the path
    // curvature seen by the pair (yaw change per metre of baseline); the slope is d.
    {
        const float bm = norm2f(tn, te);
        if (bm > 0.05f) {
            const float kap = dyaw / bm;
            g->st.lag_sk += kap; g->st.lag_skk += kap * kap; g->st.lag_ske += kap * yerr; g->st.lag_se += yerr; g->st.lag_n++;
        }
    }
    g->key_yaw_sum += yerr; g->key_yaw_n++;
    for (int i = 0; i < n_ok; ++i) {
        const int ci = id[i];
        const int j = g->cnt[ci];
        if (j >= MAXNB) continue;
        g->res[ci][j][0] = rx[i] - zx; g->res[ci][j][1] = ry[i] - zy;
        g->base[ci][j][0] = b160x; g->base[ci][j][1] = b160y;
        g->cnt[ci] = static_cast<uint8_t>(j + 1);
    }
    if (gd != nullptr && g == gm && gd->np < MAXNB) {            // pairs come in rising baseline
        DensePair& dp = gd->pair[gd->np++];
        dp.hr = hr; dp.c = c; dp.sn = sn; dp.tx = tx; dp.ty = ty; dp.zx = zx; dp.zy = zy;
        dp.bx = b160x; dp.by = b160y; dp.bn = norm2f(b160x, b160y); dp.sk = sk;
    }
    return true;
}

// Dense obstacle evidence: plane sweep along the epipolar line (Collins 1996; Gallup et al. 2007), on top of
// the ground model of the pair (plane + parallax, Irani & Anandan 1996).  Every second pixel of the keyframe
// is compared (zero-mean normalised correlation, 9 taps of a 5x5 patch) with up to DPAIRS neighbour frames
// that were brought onto the keyframe by their ground model, at the shifts that heights of -0.5 .. 2.2 m
// give along the baseline.  margin = cost on the ground - best cost above it: pavement joints match best on
// the ground (margin 0), a person matches best at its height.  The margin is added to the ground cell under
// the pixel at that height.  Gives evidence where no corner was tracked.  Method, constants and the host
// reference: AgentNeon, experiments/s287_local_map_forgetting/agent2/dense_v3 (EXP-s289); checked
// independently in experiments/s289_relief_port/dense_check.
constexpr float DENSE_MIN_BASE = 4.5f, DENSE_MARGIN = 0.06f, DENSE_REG = 16.0f;
constexpr float DENSE_VETO = 0.045f;              // mean margin of a cell from which it counts as an obstacle (set on r4 / r7, held out s4)
constexpr int DENSE_MIN_PIX = 9;                  // scaled from 20 for stride=3 (2.25x fewer pixels)
constexpr int DENSE_CTR_PIX = 36;                 // U8_MONO* center dense count (80 * 4/9 for stride=3)
constexpr int DENSE_NB_PIX = 18;                  // U8_MONO* neighbour dense count (40 * 4/9 for stride=3)
constexpr int DENSE_STRIDE = 3;
constexpr float DENSE_C0_SKIP = 0.11f;            // contrast-invariant ground-match early-out: c0 - 16/(vs+16) <= 0.11
constexpr float DENSE_HYP[DHYP] = {0.0f, 0.5f, 1.0f, 1.5f, 2.2f, -0.5f};

struct SimWarp { float m00, m01, m02, m10, m11, m12, bx, by; int sk; };

RELIEF_COLD bool make_sim_warp(const DensePair& dp, SimWarp* sw) {
    const double* h = dp.hr.h;
    const double det = h[0] * (h[4] * h[8] - h[5] * h[7]) - h[1] * (h[3] * h[8] - h[5] * h[6]) + h[2] * (h[3] * h[7] - h[4] * h[6]);
    if (!(fabs(det) > 1e-12)) return false;
    const double id = 1.0 / det;
    const float i0 = static_cast<float>((h[4] * h[8] - h[5] * h[7]) * id), i1 = static_cast<float>((h[2] * h[7] - h[1] * h[8]) * id);
    const float i2 = static_cast<float>((h[1] * h[5] - h[2] * h[4]) * id), i3 = static_cast<float>((h[5] * h[6] - h[3] * h[8]) * id);
    const float i4 = static_cast<float>((h[0] * h[8] - h[2] * h[6]) * id), i5 = static_cast<float>((h[2] * h[3] - h[0] * h[5]) * id);
    const float ax = i0 * dp.zx + i1 * dp.zy + i2, ay = i3 * dp.zx + i4 * dp.zy + i5;
    sw->m00 = dp.c * i0 - dp.sn * i3; sw->m01 = dp.c * i1 - dp.sn * i4; sw->m02 = dp.c * ax - dp.sn * ay + dp.tx;
    sw->m10 = dp.sn * i0 + dp.c * i3; sw->m11 = dp.sn * i1 + dp.c * i4; sw->m12 = dp.sn * ax + dp.c * ay + dp.ty;
    sw->bx = dp.bx; sw->by = dp.by; sw->sk = dp.sk;
    return true;
}

void dense_warp(const uint8_t* im_k, const SimWarp& sw, uint8_t* dst, uint8_t* valid,
                int y0, int y1, int x0, int x1) {
    const int32_t dcx = static_cast<int32_t>(sw.m00 * 65536.0f), dcy = static_cast<int32_t>(sw.m10 * 65536.0f);
    const int32_t max_x = (W - 1) << 16, max_y = (H - 1) << 16;
    for (int y = y0; y <= y1; ++y) {
        int32_t sx = static_cast<int32_t>((sw.m01 * static_cast<float>(y) + sw.m02) * 65536.0f) + x0 * dcx;
        int32_t sy = static_cast<int32_t>((sw.m11 * static_cast<float>(y) + sw.m12) * 65536.0f) + x0 * dcy;
        uint8_t* d = dst + y * W;
        uint8_t* v = valid + y * W;
        for (int x = x0; x <= x1; ++x, sx += dcx, sy += dcy) {
            if (sx >= 0 && sy >= 0 && sx < max_x && sy < max_y) {
                const int fx = (sx >> 8) & 255, fy = (sy >> 8) & 255;
                const uint8_t* p = im_k + (sy >> 16) * W + (sx >> 16);
                const int top = (p[0] << 8) + fx * (p[1] - p[0]);
                const int bot = (p[W] << 8) + fx * (p[W + 1] - p[W]);
                d[x] = static_cast<uint8_t>(((top << 8) + fy * (bot - top) + 32768) >> 16);
                v[x] = 1;
            } else {
                d[x] = 0; v[x] = 0;
            }
        }
    }
}

inline bool dense_zncc9(const uint8_t* wk, const uint8_t* vk, int c0,
                        const int* zm, float scale, float* cost_out) {
    if (!vk[c0 - 2 * W - 2] || !vk[c0 - 2 * W + 2] || !vk[c0 + 2 * W - 2] || !vk[c0 + 2 * W + 2]) return false;
    int32_t dot = 0, sk = 0, sk2 = 0;
    int t = 0;
    for (int dy = -2; dy <= 2; dy += 2) {
        const uint8_t* pk = wk + c0 + dy * W;
        for (int dx = -2; dx <= 2; dx += 2, ++t) { const int v = pk[dx]; dot += zm[t] * v; sk += v; sk2 += v * v; }
    }
    const int32_t den = 9 * sk2 - sk * sk + 1296;  // 81 * (vkv + DENSE_REG), always >= 1296
    float zncc = static_cast<float>(dot) * scale / sqrtf(static_cast<float>(den));
    zncc = zncc > 1.0f ? 1.0f : (zncc < -1.0f ? -1.0f : zncc);
    *cost_out = 1.0f - zncc;
    return true;
}

void dense_residual(uint32_t s) {
    Dense* const D = gd;
    const sentai_relief_pose_t& ps = g->pose[ring_slot(s)];
    const float zs = ps.alt;
    if (zs < 3.0f) return;
    SimWarp sws[DPAIRS];
    int np = 0;
    for (int i = D->np - 1; i >= 0 && np < DPAIRS; --i) {                   // largest baselines first
        if (D->pair[i].bn < DENSE_MIN_BASE) continue;
        if (make_sim_warp(D->pair[i], &sws[np])) ++np;
    }
    if (np < 1) return;
    const uint8_t* im_s = g->img[ring_slot(s)];
    // Shift of every height hypothesis in every pair (whole pixels along the baseline).
    int offx[DPAIRS][DHYP], offy[DPAIRS][DHYP];
    bool use[DHYP];
    for (int hi = 0; hi < DHYP; ++hi) {
        const float h = DENSE_HYP[hi];
        use[hi] = h < zs - 1.0f;
        const float gg = use[hi] ? h / (zs - h) : 0.0f;
        for (int k = 0; k < np; ++k) { offx[k][hi] = static_cast<int>(lrintf(gg * sws[k].bx)); offy[k][hi] = static_cast<int>(lrintf(gg * sws[k].by)); }
    }
    for (int k = 0; k < np; ++k) {
        int min_ox = 0, max_ox = 0, min_oy = 0, max_oy = 0;
        for (int hi = 0; hi < DHYP; ++hi) {
            if (!use[hi]) continue;
            if (offx[k][hi] < min_ox) min_ox = offx[k][hi];
            if (offx[k][hi] > max_ox) max_ox = offx[k][hi];
            if (offy[k][hi] < min_oy) min_oy = offy[k][hi];
            if (offy[k][hi] > max_oy) max_oy = offy[k][hi];
        }
        const int y0 = 12 + min_oy - 2 > 0 ? 12 + min_oy - 2 : 0;
        const int y1 = 108 + max_oy + 2 < H - 1 ? 108 + max_oy + 2 : H - 1;
        const int x0 = 14 + min_ox - 2 > 0 ? 14 + min_ox - 2 : 0;
        const int x1 = 146 + max_ox + 2 < W - 1 ? 146 + max_ox + 2 : W - 1;
        dense_warp(g->img[sws[k].sk], sws[k], D->wk[k], D->vk[k], y0, y1, x0, x1);
    }
    const int min_pairs = np >= 2 ? 2 : 1;
    const float ccx = (W - 1) * 0.5f, ccy = (H - 1) * 0.5f;
    const float cy = cosf(ps.yaw + g->yaw_off), sy = sinf(ps.yaw + g->yaw_off);
    const float ku_s = -g->ku * (1.0f / 160.0f), kv_s = -g->kv * (1.0f / 120.0f);
    const float u_bias = 0.5f - g->u_off - PXR * ps.pitch - 159.5f;
    const float v_bias = 0.5f - g->v_off + PXR * ps.roll - 119.5f;
    const float inv_cell = 1.0f / SENTAI_RELIEF_CELL_M;
    // Pixel by pixel, all pairs and heights at once: the work stays within a few image rows (the work area is
    // in SDRAM; a version that swept whole images per height took 290 ms per keyframe on the board).
    for (int y = 12; y <= H - 12; y += DENSE_STRIDE) {
        const float vn = (static_cast<float>(y) - ccy) / (H * 0.5f);
        const float rem = RIM * RIM - vn * vn;
        if (!(rem > 0.0f)) continue;
        const float r_y = kv_s * (2.0f * static_cast<float>(y) + v_bias);
        const float dx_max = sqrtf(rem) * (W * 0.5f);
        for (int x = 14; x <= W - 14; x += DENSE_STRIDE) {
            if (fabsf(static_cast<float>(x) - ccx) >= dx_max) continue;
            int32_t ss = 0, ss2 = 0;                                         // keyframe patch: 9 taps of 5x5
            int pv[DTAP];
            {
                int idx = 0;
                for (int dy = -2; dy <= 2; dy += 2) {
                    const uint8_t* p = im_s + (y + dy) * W + x;
                    for (int dx = -2; dx <= 2; dx += 2) { const int v = p[dx]; pv[idx++] = v; ss += v; ss2 += v * v; }
                }
            }
            const int32_t num_v = 9 * ss2 - ss * ss;
            if (num_v < 324) continue;                                       // vs < DENSE_REG * 0.25 (= 4.0), no texture
            const float vs = static_cast<float>(num_v) * (1.0f / 81.0f);
            const float scale = 1.0f / sqrtf(static_cast<float>(num_v + 1296));
            int zm[DTAP];
            for (int t = 0; t < DTAP; ++t) zm[t] = pv[t] * DTAP - ss;        // zero-mean
            // Stage 1: Evaluate ground (hi=0, offset 0,0) across all pairs first.
            float cost0 = 0.0f;
            int cnt0 = 0;
            const int idx0 = y * W + x;
            for (int k = 0; k < np; ++k) {
                float ck = 0.0f;
                if (dense_zncc9(D->wk[k], D->vk[k], idx0, zm, scale, &ck)) { cost0 += ck; cnt0++; }
            }
            if (cnt0 < min_pairs) continue;
            const float c0_ground = cost0 / static_cast<float>(cnt0);
            float margin = 0.0f;
            int hi_best = 0;
            // Contrast-invariant ground-match early-out: skip elevated & neg heights when ground matches well.
            if (c0_ground - DENSE_REG / (vs + DENSE_REG) > DENSE_C0_SKIP) {
                float cost[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
                int cnt[5] = {0, 0, 0, 0, 0};
                for (int k = 0; k < np; ++k) {
                    const uint8_t* wk = D->wk[k];
                    const uint8_t* vk = D->vk[k];
                    for (int hi = 1; hi <= 4; ++hi) {
                        if (!use[hi]) continue;
                        const int yk = y + offy[k][hi], xk = x + offx[k][hi];
                        if (yk < 2 || yk >= H - 2 || xk < 2 || xk >= W - 2) continue;
                        float ck = 0.0f;
                        if (dense_zncc9(wk, vk, yk * W + xk, zm, scale, &ck)) { cost[hi] += ck; cnt[hi]++; }
                    }
                }
                float c_best = 1e9f;
                for (int hi = 1; hi <= 4; ++hi) {
                    if (cnt[hi] < min_pairs) continue;
                    const float ch = cost[hi] / static_cast<float>(cnt[hi]);
                    if (ch < c_best) { c_best = ch; hi_best = hi; }
                }
                if (hi_best == 0) continue;
                float c0 = c0_ground;
                // Exact negative-height skip: only evaluate hi=5 (-0.5m) when an elevated height beat ground.
                if (use[5] && c_best < c0_ground) {
                    float c5 = 0.0f;
                    int n5 = 0;
                    for (int k = 0; k < np; ++k) {
                        const int yk = y + offy[k][5], xk = x + offx[k][5];
                        if (yk < 2 || yk >= H - 2 || xk < 2 || xk >= W - 2) continue;
                        float ck = 0.0f;
                        if (dense_zncc9(D->wk[k], D->vk[k], yk * W + xk, zm, scale, &ck)) { c5 += ck; n5++; }
                    }
                    if (n5 >= min_pairs) {
                        const float cneg = c5 / static_cast<float>(n5);
                        if (cneg < c0) c0 = cneg;
                    }
                }
                margin = c0 - c_best > 0.0f ? c0 - c_best : 0.0f;
            }
            const float dz = zs - (margin > DENSE_MARGIN ? DENSE_HYP[hi_best] : 0.0f);
            const float f = ku_s * (2.0f * static_cast<float>(x) + u_bias);
            const int gi = static_cast<int>(floorf((ps.n + (f * cy - r_y * sy) * dz - gm->n0) * inv_cell));
            const int gj = static_cast<int>(floorf((ps.e + (f * sy + r_y * cy) * dz - gm->e0) * inv_cell));
            if (gi < 0 || gi >= GRID || gj < 0 || gj >= GRID) continue;
            if (D->rn[gi][gj] >= 60000) { D->rn[gi][gj] = 30000; D->rsum[gi][gj] *= 0.5f; }
            D->rsum[gi][gj] += margin; D->rn[gi][gj]++;
        }
    }
}

void hist_add(int gi, int gj, float h) {
    int b = static_cast<int>((h - SENTAI_RELIEF_H_LO_M) / SENTAI_RELIEF_BIN_M);
    if (b < 0) b = 0;
    if (b >= BINS) b = BINS - 1;
    uint8_t* cell = gm->hist[gi][gj];
    if (cell[b] == 255)
        for (int i = 0; i < BINS; ++i) cell[i] = static_cast<uint8_t>(cell[i] >> 1);
    cell[b]++;
    gm->chunk_dirty[(gi / SENTAI_RELIEF_CHUNK) * (GRID / SENTAI_RELIEF_CHUNK) + gj / SENTAI_RELIEF_CHUNK] = 1;
}

int solve_corners(uint32_t s, int nc) {
    const sentai_relief_pose_t& ps = g->pose[ring_slot(s)];
    const float zs = ps.alt, cy = cosf(ps.yaw + g->yaw_off), sy = sinf(ps.yaw + g->yaw_off);
    const float ku_s = -g->ku * (1.0f / 160.0f), kv_s = -g->kv * (1.0f / 120.0f);
    const float inv_cell = 1.0f / SENTAI_RELIEF_CELL_M;
    int added = 0;
    for (int i = 0; i < nc; ++i) {
        const int m = g->cnt[i];
        if (m < MIN_NB) continue;
        float sbb = 0.0f, srb = 0.0f;
        for (int j = 0; j < m; ++j) {
            sbb += g->base[i][j][0] * g->base[i][j][0] + g->base[i][j][1] * g->base[i][j][1];
            srb += g->res[i][j][0] * g->base[i][j][0] + g->res[i][j][1] * g->base[i][j][1];
        }
        if (sqrtf(sbb / static_cast<float>(m)) < 5.0f) continue;
        float gain = srb / (sbb > 1e-9f ? sbb : 1e-9f);
        float e[MAXNB];
        for (int it = 0; it < 4; ++it) {
            float num = 0.0f, den = 0.0f;
            for (int j = 0; j < m; ++j) {
                const float ex = g->res[i][j][0] - gain * g->base[i][j][0], ey = g->res[i][j][1] - gain * g->base[i][j][1];
                e[j] = norm2f(ex, ey);
                const float w = e[j] <= 0.4f ? 1.0f : 0.4f / e[j];
                num += w * (g->res[i][j][0] * g->base[i][j][0] + g->res[i][j][1] * g->base[i][j][1]);
                den += w * (g->base[i][j][0] * g->base[i][j][0] + g->base[i][j][1] * g->base[i][j][1]);
            }
            if (it < 3) gain = num / (den > 1e-9f ? den : 1e-9f);
        }
        if (median_of(e, m) >= 0.55f || gain <= -0.35f || gain >= 0.75f) continue;
        const float h = zs * gain / (1.0f + gain);
        if (h <= -0.8f || h >= 3.5f) continue;
        const float u = (g->p0[i][0] + 0.5f) * 2.0f - 0.5f - g->u_off - PXR * ps.pitch;
        const float v = (g->p0[i][1] + 0.5f) * 2.0f - 0.5f - g->v_off + PXR * ps.roll;
        const float f = ku_s * (u - 159.5f), r = kv_s * (v - 119.5f);
        const float wn = ps.n + (f * cy - r * sy) * (zs - h), we = ps.e + (f * sy + r * cy) * (zs - h);
        const int gi = static_cast<int>(floorf((wn - gm->n0) * inv_cell));
        const int gj = static_cast<int>(floorf((we - gm->e0) * inv_cell));
        g->st.points++; ++added;
        if (gi < 0 || gi >= GRID || gj < 0 || gj >= GRID) { g->st.points_off_grid++; continue; }
        hist_add(gi, gj, h);
    }
    return added;
}

int solve_keyframe(uint32_t s) {
    const sentai_relief_pose_t& ps = g->pose[ring_slot(s)];
    if (ps.alt < KEY_ALT_MIN || ps.alt > ALT_MAX) return 0;
    uint32_t nb[MAXNB];
    const int n_nb = select_neighbours(s, nb);
    if (n_nb < MIN_NB) { g->st.key_no_nb++; return 0; }
    const uint8_t* im = g->img[ring_slot(s)];
    g->st.us_corners = 0; g->st.us_warp = 0; g->st.us_track = 0; g->st.us_plane = 0;
    const uint32_t t_k = now_us();
    g_lk_half = ps.alt > HI_ALT_M ? 3 : LK_HALF_MAX;
    const int nc = detect_corners(im, g->p0, ps.alt);
    g->st.us_corners = now_us() - t_k;
    g->st.last_corners = static_cast<uint32_t>(nc);
    if (nc < MIN_CORNERS) { g->st.key_no_corners++; return 0; }
    Pyr pyr_s;
    const int ss = ring_slot(s);
    pyr_s.lv[0] = g->img[ss]; pyr_s.w[0] = W; pyr_s.h[0] = H;
    pyr_s.lv[1] = nullptr; pyr_s.w[1] = 0; pyr_s.h[1] = 0;
    pyr_s.lv[2] = nullptr; pyr_s.w[2] = 0; pyr_s.h[2] = 0;
    precompute_key_templates(pyr_s, nc);
    memset(g->cnt, 0, sizeof(g->cnt));
    if (gd != nullptr) gd->np = 0;
    g->key_yaw_sum = 0.0f; g->key_yaw_n = 0;
    int used = 0;
    for (int j = 0; j < n_nb; ++j) {
        g->st.pairs_tried++;
        if (solve_pair(s, nb[j], pyr_s, nc)) { ++used; g->st.pairs_used++; }
    }
    g->st.last_nb = static_cast<uint32_t>(used);
    if (used < MIN_NB) { g->st.key_no_nb++; return 0; }
    g->st.keyframes++;
    // Heading self-calibration: the pairs of a keyframe agree on how far the pose heading is off (PX4 yaw
    // bias + mount yaw: 7.2 deg on this rig, 3.2 deg before the level offsets were zeroed; EXP-s289).  An
    // integrator moves yaw_off a twentieth of the way per keyframe, limited to +-0.3 rad.
    if (g->key_yaw_n >= MIN_NB) {
        float e = g->key_yaw_sum / static_cast<float>(g->key_yaw_n);
        e = e < -0.1f ? -0.1f : (e > 0.1f ? 0.1f : e);
        // Nadir camera only: in the rectified forward view the same angle is not a heading error (host test:
        // s2 0.893 -> 0.841, s3 0.923 -> 0.844 when the forward camera also corrected itself).
        if (g == gm) g->yaw_off -= YAW_GAIN * e;
        g->yaw_off = g->yaw_off < -0.3f ? -0.3f : (g->yaw_off > 0.3f ? 0.3f : g->yaw_off);
    }
    g->st.yaw_off = g->yaw_off;
    if (gd != nullptr && g == gm && gd->np > 0) {
        const uint32_t t0 = now_us();
        dense_residual(s);
        g->st.us_dense = now_us() - t0;
    }
    return solve_corners(s, nc);
}

}  // namespace

extern "C" {

size_t sentai_relief_arena_bytes(void) { return sizeof(Ctx); }

RELIEF_COLD int sentai_relief_init(void* arena, size_t bytes, float n0, float e0) {
    if (arena == nullptr || bytes < sizeof(Ctx) || (reinterpret_cast<uintptr_t>(arena) & 7u) != 0) return SENTAI_RELIEF_E_ARG;
    if (!isfinite(n0) || !isfinite(e0)) return SENTAI_RELIEF_E_ARG;
    g = static_cast<Ctx*>(arena);
    memset(g, 0, sizeof(Ctx));
    g->magic = MAGIC; g->n0 = n0; g->e0 = e0; g->ku = 0.5607f; g->kv = 0.4205f;
    gm = g; g_ctx[0] = g; g_ctx[1] = nullptr; gd = nullptr;
    return SENTAI_RELIEF_OK;
}

size_t sentai_relief_dense_bytes(void) { return sizeof(Dense); }

RELIEF_COLD int sentai_relief_set_dense(void* arena, size_t bytes) {
    if (gm == nullptr || gm->magic != MAGIC) return SENTAI_RELIEF_E_ARG;
    if (arena == nullptr) { gd = nullptr; return SENTAI_RELIEF_OK; }
    if (bytes < sizeof(Dense) || (reinterpret_cast<uintptr_t>(arena) & 7u) != 0) return SENTAI_RELIEF_E_ARG;
    Dense* d = static_cast<Dense*>(arena);
    memset(d, 0, sizeof(Dense));
    d->magic = MAGIC; gd = d;
    return SENTAI_RELIEF_OK;
}

RELIEF_COLD int sentai_relief_add_camera(void* arena, size_t bytes) {
    if (gm == nullptr || gm->magic != MAGIC) return SENTAI_RELIEF_E_ARG;
    if (arena == nullptr || arena == gm || bytes < sizeof(Ctx) || (reinterpret_cast<uintptr_t>(arena) & 7u) != 0) return SENTAI_RELIEF_E_ARG;
    Ctx* c = static_cast<Ctx*>(arena);
    memset(c, 0, sizeof(Ctx));
    c->magic = MAGIC; c->n0 = gm->n0; c->e0 = gm->e0; c->ku = 0.5607f; c->kv = 0.4205f;
    g_ctx[1] = c;
    return SENTAI_RELIEF_OK;
}

int sentai_relief_select(int cam) {
    if (cam < 0 || cam > 1 || g_ctx[cam] == nullptr) return SENTAI_RELIEF_E_ARG;
    g = g_ctx[cam];
    return SENTAI_RELIEF_OK;
}

RELIEF_COLD int sentai_relief_set_yaw_offset(float rad) {
    if (g == nullptr || g->magic != MAGIC || !(rad > -0.3f && rad < 0.3f)) return SENTAI_RELIEF_E_ARG;
    g->yaw_off = rad;
    return SENTAI_RELIEF_OK;
}

RELIEF_COLD int sentai_relief_set_max_yaw_change(float rad) {
    if (g == nullptr || g->magic != MAGIC || !(rad >= 0.0f && rad < 4.0f)) return SENTAI_RELIEF_E_ARG;
    g->max_dyaw = rad;
    return SENTAI_RELIEF_OK;
}

static RELIEF_COLD bool relief_fwd_args_ok(float roll, float pitch, const float* m, float f0, float f1) {
    if (!isfinite(roll) || !isfinite(pitch) || !isfinite(f0) || !isfinite(f1) ||
        fabsf(f1 - f0) < 1e-4f ||
        !isfinite(m[0]) || !isfinite(m[1]) || !isfinite(m[2]) || !isfinite(m[3]) ||
        !isfinite(m[4]) || !isfinite(m[5]) || !isfinite(m[6]) || !isfinite(m[7]) ||
        fabsf(m[0]) < 1e-4f || fabsf(m[1]) < 1e-4f) {
        return false;
    }
    return true;
}

RELIEF_COLD void sentai_relief_fwd_view(float f0, float f1, float* ku, float* kv, float* u_off_px) {
    if (!isfinite(f0) || !isfinite(f1) || fabsf(f1 - f0) < 1e-4f) {
        if (ku) *ku = 0.0f;
        if (kv) *kv = 0.0f;
        if (u_off_px) *u_off_px = 0.0f;
        return;
    }
    const float k = (f1 - f0) * 0.5f * 160.0f / 159.5f;
    if (ku) *ku = k;
    if (kv) *kv = 0.75f * k;                       // square ground pixels
    if (u_off_px) *u_off_px = f1 * 160.0f / k - 159.5f;
}

// One 3x3 homography per frame takes a pixel (U, V) of the forward view to the 320x240 source (the whole
// chain level ray -> body -> camera is linear in the ray); it is evaluated exactly every 4 pixels and
// stepped in 16.16 fixed point in between (largest error 0.03 source px; AgentNeon, rectify_opt).
void sentai_relief_rectify_fwd(const uint8_t* src320, float roll, float pitch, const float* m, float f0, float f1, uint8_t* dst160) {
    if (src320 == nullptr || m == nullptr || dst160 == nullptr) return;
    if (!relief_fwd_args_ok(roll, pitch, m, f0, f1)) return;
    float ku, kv, uo;
    sentai_relief_fwd_view(f0, f1, &ku, &kv, &uo);
    const float ro = roll * m[7], pi = pitch * m[7];
    const float cr = cosf(ro), sr = sinf(ro), cp = cosf(pi), sp = sinf(pi);
    const float cyc = cosf(m[6]), syc = sinf(m[6]), ct = cosf(m[4]), st = sinf(m[4]), crc = cosf(m[5]), src = sinf(m[5]);
    const float isx = 1.0f / m[0], isy = 1.0f / m[1];
    // level ray = (forward au * U + bu, right av * V + bv, down 1)
    const float au = -ku * 2.0f / 160.0f, bu = -ku * (0.5f - uo - 159.5f) / 160.0f;
    const float av = -kv * 2.0f / 120.0f, bv = -kv * (0.5f - 119.5f) / 120.0f;
    float col[3][3];                                   // source (x * w, y * w, w) of the unit rays forward, right, down
    for (int k = 0; k < 3; ++k) {
        const float f1l = (k == 0) ? 1.0f : 0.0f, r1 = (k == 1) ? 1.0f : 0.0f, d1 = (k == 2) ? 1.0f : 0.0f;
        const float f = cp * f1l - sp * d1, mm = sp * f1l + cp * d1, r = cr * r1 + sr * mm, d = -sr * r1 + cr * mm;
        const float fa = cyc * f + syc * r, ra = -syc * f + cyc * r;
        const float rz = ct * fa + st * d, ry1 = -st * fa + ct * d;
        const float rxn = crc * ra + src * ry1, ryn = -src * ra + crc * ry1;
        col[k][0] = (-160.0f * isy) * ryn + (160.0f * m[2] + 159.5f) * rz;
        col[k][1] = (120.0f * isx) * rxn + (120.0f * m[3] + 119.5f) * rz;
        col[k][2] = rz;
    }
    float hm[3][3];
    for (int k = 0; k < 3; ++k) {
        hm[k][0] = col[0][k] * au; hm[k][1] = col[1][k] * av; hm[k][2] = col[0][k] * bu + col[1][k] * bv + col[2][k];
    }
    const int SPAN = 4;
    const int32_t MAX_X = (319 << 16) - 64, MAX_Y = (239 << 16) - 64;
    const float dhx = hm[0][0] * SPAN, dhy = hm[1][0] * SPAN, dhw = hm[2][0] * SPAN;
    for (int V = 0; V < H; ++V) {
        float hx = hm[0][1] * static_cast<float>(V) + hm[0][2], hy = hm[1][1] * static_cast<float>(V) + hm[1][2], hw = hm[2][1] * static_cast<float>(V) + hm[2][2];
        float inv = 1.0f / (hw > 0.05f ? hw : 0.05f);
        float fx = hx * inv, fy = hy * inv;            // limited before the conversion: far outside the camera the value does not fit 16.16
        fx = fx < -1000.0f ? -1000.0f : (fx > 1000.0f ? 1000.0f : fx); fy = fy < -1000.0f ? -1000.0f : (fy > 1000.0f ? 1000.0f : fy);
        int32_t x0 = static_cast<int32_t>(fx * 65536.0f), y0 = static_cast<int32_t>(fy * 65536.0f);
        uint8_t* dst = dst160 + V * W;
        for (int U = 0; U < W; U += SPAN) {
            hx += dhx; hy += dhy; hw += dhw;
            inv = 1.0f / (hw > 0.05f ? hw : 0.05f);
            fx = hx * inv; fy = hy * inv;
            fx = fx < -1000.0f ? -1000.0f : (fx > 1000.0f ? 1000.0f : fx); fy = fy < -1000.0f ? -1000.0f : (fy > 1000.0f ? 1000.0f : fy);
            const int32_t x1 = static_cast<int32_t>(fx * 65536.0f), y1 = static_cast<int32_t>(fy * 65536.0f);
            const int32_t dx = (x1 - x0) / SPAN, dy = (y1 - y0) / SPAN;
            int32_t sx = x0, sy = y0;
            const bool inside = x0 >= 0 && x1 >= 0 && x0 < MAX_X && x1 < MAX_X && y0 >= 0 && y1 >= 0 && y0 < MAX_Y && y1 < MAX_Y;
            for (int k = 0; k < SPAN; ++k, sx += dx, sy += dy) {
                int32_t qx = sx, qy = sy;
                if (!inside) {                         // outside the camera: repeat the border
                    qx = qx < 0 ? 0 : (qx > MAX_X ? MAX_X : qx); qy = qy < 0 ? 0 : (qy > MAX_Y ? MAX_Y : qy);
                }
                const int xi = qx >> 16, yi = qy >> 16, ax = (qx >> 8) & 255, ay = (qy >> 8) & 255;
                const uint8_t* p = src320 + yi * 320 + xi;
                const int top = (p[0] << 8) + ax * (p[1] - p[0]), bot = (p[320] << 8) + ax * (p[321] - p[320]);
                dst[U + k] = static_cast<uint8_t>(((top << 8) + ay * (bot - top) + 32768) >> 16);
            }
            x0 = x1; y0 = y1;
        }
    }
}

RELIEF_COLD int sentai_relief_set_camera(float ku, float kv, float u_off_px, float v_off_px) {
    if (g == nullptr || g->magic != MAGIC) return SENTAI_RELIEF_E_ARG;
    if (!(ku > 0.1f && ku < 2.0f && kv > 0.1f && kv < 2.0f) || !isfinite(u_off_px) || !isfinite(v_off_px)) return SENTAI_RELIEF_E_ARG;
    g->ku = ku; g->kv = kv; g->u_off = u_off_px; g->v_off = v_off_px;
    return SENTAI_RELIEF_OK;
}

int sentai_relief_push(const uint8_t* img160, const sentai_relief_pose_t* pose) {
    if (g == nullptr || g->magic != MAGIC || img160 == nullptr || pose == nullptr) return SENTAI_RELIEF_E_ARG;
    if (!isfinite(pose->n) || !isfinite(pose->e) || !isfinite(pose->alt) || !isfinite(pose->roll) || !isfinite(pose->pitch) || !isfinite(pose->yaw))
        return SENTAI_RELIEF_E_POSE;
    const uint32_t s = g->count;
    // Frame selection by baseline (as keyframes are chosen in SVO / REMODE, Forster et al. 2014): a frame that
    // moved less than STEP_MIN of the height since the last one kept adds no parallax and only shortens the
    // distance the ring of frames spans.  High or slow flight therefore keeps fewer frames per second.
    if (s > 0 && STEP_MIN > 0.0f) {
        const sentai_relief_pose_t& last = g->pose[ring_slot(s - 1)];
        if (norm2f(pose->n - last.n, pose->e - last.e) < STEP_MIN * pose->alt) { g->st.frames_skipped++; return 0; }
    }
    const int sl = ring_slot(s);
    memcpy(g->img[sl], img160, NPIX);
    g->pose[sl] = *pose;
    g->count = s + 1;
    g->st.frames = g->count;
    if (s % KEY_STEP != (KEY_STEP > 1 ? 1 : 0) || s < 25) return 0;
    return solve_keyframe(s);
}

RELIEF_COLD int sentai_relief_cell(int gi, int gj, int pct, int min_count, float* h_m) {
    if (gm == nullptr || gm->magic != MAGIC || h_m == nullptr || gi < 0 || gi >= GRID || gj < 0 || gj >= GRID || pct < 1 || pct > 100)
        return SENTAI_RELIEF_E_ARG;
    const uint8_t* cell = gm->hist[gi][gj];
    int tot = 0;
    for (int i = 0; i < BINS; ++i) tot += cell[i];
    if (tot < min_count || tot == 0) return 0;
    const int need = (tot * pct + 99) / 100;
    int acc = 0, b = BINS - 1;
    for (int i = 0; i < BINS; ++i) {
        acc += cell[i];
        if (acc >= need) { b = i; break; }
    }
    *h_m = SENTAI_RELIEF_H_LO_M + (static_cast<float>(b) + 0.5f) * SENTAI_RELIEF_BIN_M;
    return 1;
}

// Landing rule (AgentNeon, landing_rules; checked with pad_pick.py on six flights): a cell is safe when its
// 90th percentile is below 0.3 m and none of its 4 neighbours is flagged at 0.5 m (85th percentile).  A cell
// that holds ground and the skirt of an obstacle reads low itself, but its neighbour gives it away.
static inline bool dense_is_obs(int gi, int gj) {
    return gd != nullptr && gi >= 0 && gi < GRID && gj >= 0 && gj < GRID &&
           gd->rn[gi][gj] >= DENSE_MIN_PIX &&
           gd->rsum[gi][gj] >= DENSE_VETO * static_cast<float>(gd->rn[gi][gj]);
}

// Monotonic sparse/dense safe-cell rule (U8_MONO*; AgentNeon, agent2/safe_rule_b1980; rescaled 4/9 for stride=3).
// Falls back bit-exact to b1988 when dense evidence is off (gd == nullptr).
RELIEF_COLD int sentai_relief_cell_safe(int gi, int gj) {
    if (gm == nullptr || gm->magic != MAGIC || gi < 0 || gi >= GRID || gj < 0 || gj >= GRID) return 0;
    float h = 0.0f;
    if (sentai_relief_cell(gi, gj, 90, 1, &h) == 1 && h >= 0.3f) return 0;
    const bool ctr_sp = sentai_relief_cell(gi, gj, 90, 5, &h) == 1;
    const bool ctr_dn = gd != nullptr && gd->rn[gi][gj] >= DENSE_CTR_PIX;
    if (!ctr_sp && !ctr_dn) return 0;
    for (int di = -1; di <= 1; ++di)
        for (int dj = -1; dj <= 1; ++dj)
            if (dense_is_obs(gi + di, gj + dj)) return 0;
    static const int8_t d[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
    for (int k = 0; k < 4; ++k) {
        const int ni = gi + d[k][0], nj = gj + d[k][1];
        if (ni < 0 || ni >= GRID || nj < 0 || nj >= GRID) return 0;
        if (sentai_relief_cell(ni, nj, 85, 2, &h) == 1) {
            if (h >= 0.5f) return 0;
        } else {
            if (gd == nullptr || gd->rn[ni][nj] < DENSE_NB_PIX) return 0;
            if (sentai_relief_cell(ni, nj, 90, 1, &h) == 1 && h >= 0.3f) return 0;
        }
    }
    return 1;
}

// Landing pad: centre of the largest square of safe cells (hazard-map site selection, Johnson et al. 2002;
// largest-square dynamic programme), the one nearest to (ref_n, ref_e) among equals.  Returns the side of the
// square in cells (0 = no safe cell), negative on a bad argument.  One caller at a time (uses a work area in
// the map context); reads the histogram only.
RELIEF_COLD int sentai_relief_pick_pad_ex(float ref_n, float ref_e, float max_r,
                                          const float* extra_xy, int n_extra, float excl_r,
                                          float* pad_n, float* pad_e) {
    if (gm == nullptr || gm->magic != MAGIC || pad_n == nullptr || pad_e == nullptr ||
        !isfinite(ref_n) || !isfinite(ref_e)) return SENTAI_RELIEF_E_ARG;
    const bool use_max_r = isfinite(max_r) && max_r > 0.0f;
    const float max_r2 = use_max_r ? (max_r * max_r) : 0.0f;
    const bool use_extra = (extra_xy != nullptr && n_extra > 0 && isfinite(excl_r) && excl_r > 0.0f);
    const float excl_r2 = use_extra ? (excl_r * excl_r) : 0.0f;
    int best = 0;
    float best_d = 0.0f;
    for (int i = 0; i < GRID; ++i) {
        const float cell_n = gm->n0 + (static_cast<float>(i) + 0.5f) * SENTAI_RELIEF_CELL_M;
        for (int j = 0; j < GRID; ++j) {
            int v = 0;
            bool ok = (sentai_relief_cell_safe(i, j) == 1);
            if (ok && use_extra) {
                const float cell_e = gm->e0 + (static_cast<float>(j) + 0.5f) * SENTAI_RELIEF_CELL_M;
                for (int k = 0; k < n_extra; ++k) {
                    const float dn = cell_n - extra_xy[2 * k];
                    const float de = cell_e - extra_xy[2 * k + 1];
                    if (dn * dn + de * de < excl_r2) { ok = false; break; }
                }
            }
            if (ok) {
                v = 1;
                if (i > 0 && j > 0) {
                    int m = gm->pad_sq[i - 1][j];
                    if (gm->pad_sq[i][j - 1] < m) m = gm->pad_sq[i][j - 1];
                    if (gm->pad_sq[i - 1][j - 1] < m) m = gm->pad_sq[i - 1][j - 1];
                    v = 1 + m;
                    if (v > 250) v = 250;
                }
            }
            gm->pad_sq[i][j] = static_cast<uint8_t>(v);
            if (v == 0 || v < best) continue;
            // (i, j) is the far corner of a v x v square
            const float cn = gm->n0 + (static_cast<float>(i) + 1.0f - 0.5f * static_cast<float>(v)) * SENTAI_RELIEF_CELL_M;
            const float ce = gm->e0 + (static_cast<float>(j) + 1.0f - 0.5f * static_cast<float>(v)) * SENTAI_RELIEF_CELL_M;
            const float dd = (cn - ref_n) * (cn - ref_n) + (ce - ref_e) * (ce - ref_e);
            if (use_max_r && dd > max_r2) continue;
            if (v > best || dd < best_d) { best = v; best_d = dd; *pad_n = cn; *pad_e = ce; }
        }
    }
    return best;
}

RELIEF_COLD int sentai_relief_pick_pad(float ref_n, float ref_e, float* pad_n, float* pad_e) {
    return sentai_relief_pick_pad_ex(ref_n, ref_e, 0.0f, nullptr, 0, 0.0f, pad_n, pad_e);
}

const uint8_t* sentai_relief_hist(void) { return (gm != nullptr && gm->magic == MAGIC) ? &gm->hist[0][0][0] : nullptr; }
RELIEF_COLD int sentai_relief_pop_dirty_chunk(uint32_t now_ms, uint32_t min_gap_ms, int* chunk_out, int16_t* bx_dm, int16_t* by_dm,
                                              sentai_relief_box_t* out, int max_out) {
    if (gm == nullptr || gm->magic != MAGIC || chunk_out == nullptr || bx_dm == nullptr || by_dm == nullptr || out == nullptr || max_out < 1) {
        return SENTAI_RELIEF_E_ARG;
    }
    const int per_side = GRID / SENTAI_RELIEF_CHUNK;
    for (int n = 0; n < SENTAI_RELIEF_CHUNKS; ++n) {   // round robin from the chunk after the last one sent
        const int c = static_cast<int>((gm->chunk_cursor + 1u + static_cast<uint32_t>(n)) % SENTAI_RELIEF_CHUNKS);
        if (!gm->chunk_dirty[c]) continue;
        if (gm->chunk_sent_ms[c] != 0u && (now_ms - gm->chunk_sent_ms[c]) < min_gap_ms) continue;
        gm->chunk_dirty[c] = 0;
        gm->chunk_sent_ms[c] = now_ms != 0u ? now_ms : 1u;
        gm->chunk_cursor = static_cast<uint32_t>(c);
        const int ci0 = (c / per_side) * SENTAI_RELIEF_CHUNK, cj0 = (c % per_side) * SENTAI_RELIEF_CHUNK;
        const float cell_dm = SENTAI_RELIEF_CELL_M * 10.0f;
        const int16_t ox = static_cast<int16_t>(lrintf(gm->n0 * 10.0f + static_cast<float>(ci0) * cell_dm));
        const int16_t oy = static_cast<int16_t>(lrintf(gm->e0 * 10.0f + static_cast<float>(cj0) * cell_dm));
        int nb = 0;
        for (int i = 0; i < SENTAI_RELIEF_CHUNK; ++i) {
            int run_cls = -1, run_dz = 0, run_j0 = 0;      // current run along east: class, height, first cell
            for (int j = 0; j <= SENTAI_RELIEF_CHUNK; ++j) {
                int cls = -1, dz = 0;
                float hm = 0.0f;
                if (j < SENTAI_RELIEF_CHUNK && sentai_relief_cell(ci0 + i, cj0 + j, 85, 2, &hm) == 1) {
                    cls = hm >= SENTAI_RELIEF_OBSTACLE_M ? 1 : 0;
                    dz = cls == 1 ? static_cast<int>(ceilf(hm / SENTAI_RELIEF_CELL_M)) : 0;
                }
                if (cls == run_cls && dz == run_dz) continue;
                if (run_cls >= 0 && nb < max_out) {
                    sentai_relief_box_t& b = out[nb++];
                    b.x0_dm = static_cast<int16_t>(ox + static_cast<int16_t>(static_cast<float>(i) * cell_dm));
                    b.y0_dm = static_cast<int16_t>(oy + static_cast<int16_t>(static_cast<float>(run_j0) * cell_dm));
                    b.z0_dm = 0;
                    b.dx_dm = static_cast<int16_t>(cell_dm);
                    b.dy_dm = static_cast<int16_t>(static_cast<float>(j - run_j0) * cell_dm);
                    b.dz_dm = static_cast<int16_t>(static_cast<float>(run_dz) * cell_dm);
                    b.cls = static_cast<uint8_t>(run_cls);
                }
                run_cls = cls; run_dz = dz; run_j0 = j;
            }
        }
        *chunk_out = c; *bx_dm = ox; *by_dm = oy;
        if (nb > 0) return nb;
    }
    return 0;
}

void sentai_relief_set_clock(uint32_t (*now_us_fn)(void)) { g_clock = now_us_fn; }

RELIEF_COLD int sentai_relief_residual(int gi, int gj, float* mean, int* n) {
    if (gm == nullptr || gm->magic != MAGIC || mean == nullptr || n == nullptr || gi < 0 || gi >= GRID || gj < 0 || gj >= GRID) return SENTAI_RELIEF_E_ARG;
    if (gd == nullptr) { *n = 0; *mean = 0.0f; return SENTAI_RELIEF_E_ARG; }     // dense evidence not switched on
    *n = gd->rn[gi][gj];
    *mean = *n > 0 ? gd->rsum[gi][gj] / static_cast<float>(*n) : 0.0f;
    return SENTAI_RELIEF_OK;
}

RELIEF_COLD int sentai_relief_get_stats(sentai_relief_stats_t* out) {
    if (g == nullptr || g->magic != MAGIC || out == nullptr) return SENTAI_RELIEF_E_ARG;
    *out = g->st;
    return SENTAI_RELIEF_OK;
}

RELIEF_COLD int sentai_relief_get_stats_cam(int cam, sentai_relief_stats_t* out) {
    if (cam < 0 || cam > 1 || out == nullptr) return SENTAI_RELIEF_E_ARG;
    const Ctx* c = g_ctx[cam];
    if (c == nullptr || c->magic != MAGIC) return SENTAI_RELIEF_E_ARG;
    *out = c->st;
    return SENTAI_RELIEF_OK;
}

void sentai_relief_downsample2(const uint8_t* src320, uint8_t* dst160) {
    if (src320 == nullptr || dst160 == nullptr) return;
    for (int y = 0; y < H; ++y) {
        const uint8_t* a = src320 + (2 * y) * (2 * W);
        const uint8_t* b = a + 2 * W;
        for (int x = 0; x < W; ++x) dst160[y * W + x] = static_cast<uint8_t>((a[2 * x] + a[2 * x + 1] + b[2 * x] + b[2 * x + 1] + 2) >> 2);
    }
}

}  // extern "C"
