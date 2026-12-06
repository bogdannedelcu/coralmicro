// agent2/cpp_opt/sentai_relief_opt.cc -- Host-only optimization benchmark copy of sentai_relief.cc.
// Compile-time flags (all default to exact baseline sentai_relief.cc behavior):
//   -DOPT_LEVELS=2          (1 or 2)
//   -DOPT_LK_HALF=5         (5=11x11, 4=9x9, 3=7x7)
//   -DOPT_LK_MAX_ITER=20    (20, 10, 8, 6)
//   -DOPT_RANSAC_ITERS=100  (100, 60)
//   -DOPT_RANSAC_EARLY=0    (1 = stop early if best > 0.72*n, 1 refit optional)
//   -DOPT_RANSAC_REFITS=2   (2 or 1)
//   -DOPT_MAXC=220          (220, 160)
//   -DOPT_MAXNB=10          (10, 8)
//   -DOPT_BWD_WARM_L0=0     (1 = warm-start backward LK at lv=0 with (-vx, -vy), skip lv=1!)
//   -DOPT_FWD_ONLY_SAD=0    (>0 = skip backward LK, reject if mean |tpl-win| >= OPT_FWD_ONLY_SAD grey levels)
//   -DOPT_PRECOMP_TPL=0     (1 = precompute keyframe templates, gradients & inverse Hessian ONCE per keyframe)
//   -DOPT_NOWARP=0          (1 = NO full-image warp_rigid & NO per-neighbor build_pyr; direct rotated patch sampling!)
//   -DOPT_EARLY_ABORT=0     (1 = abort corner loop early if n_ok + remaining < 20)
//   -DOPT_DUMP_DIST=0       (1 = print LK iteration & residual shift distributions to stderr)
#include "sentai_relief.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef OPT_LEVELS
#define OPT_LEVELS 2
#endif
#ifndef OPT_LK_HALF
#define OPT_LK_HALF 5
#endif
#ifndef OPT_LK_MAX_ITER
#define OPT_LK_MAX_ITER 20
#endif
#ifndef OPT_RANSAC_ITERS
#define OPT_RANSAC_ITERS 100
#endif
#ifndef OPT_RANSAC_EARLY
#define OPT_RANSAC_EARLY 0
#endif
#ifndef OPT_RANSAC_REFITS
#define OPT_RANSAC_REFITS 2
#endif
#ifndef OPT_MAXC
#define OPT_MAXC SENTAI_RELIEF_MAX_CORNERS
#endif
#ifndef OPT_MAXNB
#define OPT_MAXNB SENTAI_RELIEF_MAX_NB
#endif
#ifndef OPT_BWD_WARM_L0
#define OPT_BWD_WARM_L0 0
#endif
#ifndef OPT_FWD_ONLY_SAD
#define OPT_FWD_ONLY_SAD 0
#endif
#ifndef OPT_PRECOMP_TPL
#define OPT_PRECOMP_TPL 0
#endif
#ifndef OPT_NOWARP
#define OPT_NOWARP 0
#endif
#ifndef OPT_EARLY_ABORT
#define OPT_EARLY_ABORT 0
#endif
#ifndef OPT_DUMP_DIST
#define OPT_DUMP_DIST 0
#endif

namespace {

constexpr int W = SENTAI_RELIEF_W, H = SENTAI_RELIEF_H, NPIX = W * H;
constexpr int RING = SENTAI_RELIEF_RING;
constexpr int MAXC = OPT_MAXC, MAXNB = OPT_MAXNB;
constexpr int GRID = SENTAI_RELIEF_GRID, BINS = SENTAI_RELIEF_BINS;
constexpr int MAX_LEVELS = 3;
constexpr int LEVELS = OPT_LEVELS;
constexpr int LK_HALF = OPT_LK_HALF;
constexpr int LK_N = 2 * LK_HALF + 1;
constexpr int LK_AREA = LK_N * LK_N;
constexpr int LK_MAX_ITER = OPT_LK_MAX_ITER;
constexpr int MAX_CAND = 4800;
constexpr int RANSAC_ITERS = OPT_RANSAC_ITERS;
constexpr int KEY_STEP = 4;
constexpr int MIN_NB = 4;
constexpr int MIN_CORNERS = 25;
constexpr float PXR = 285.36f;
constexpr float RIM = 0.82f;
constexpr float ALT_MIN = 3.0f, ALT_MAX = 14.5f, KEY_ALT_MIN = 3.5f, DALT_MAX = 0.35f;
constexpr float BASE_MIN = 0.04f, BASE_MAX = 0.18f;
constexpr float FB_MAX = 0.5f;
constexpr float RANSAC_PX = 0.7f;
constexpr float INLIER_MIN = 0.42f;
constexpr float SCALE_MIN = 0.72f, SCALE_MAX = 1.25f;

struct Pyr {
    const uint8_t* lv[MAX_LEVELS];
    int w[MAX_LEVELS], h[MAX_LEVELS];
};

// Precomputed keyframe corner template (used when OPT_PRECOMP_TPL=1)
struct KeyTpl {
    uint8_t ok[2];
    int16_t tpl[2][LK_AREA];
    int16_t ix[2][LK_AREA];
    int16_t iy[2][LK_AREA];
    float h_xx[2], h_xy[2], h_yy[2]; // inv_H * kb pre-multiplied!
};

struct Ctx {
    uint32_t magic;
    float n0, e0, ku, kv, u_off, v_off;
    uint32_t count;
    sentai_relief_stats_t st;
    sentai_relief_pose_t pose[RING];
    uint8_t img[RING][NPIX];
#if OPT_NOWARP && (OPT_LEVELS > 1)
    uint8_t img_l1[RING][NPIX / 4];   // built ONCE on push (153 KB SDRAM) instead of 10x/keyframe!
#endif
    uint8_t key_l1[NPIX / 4], key_l2[NPIX / 16];
    uint8_t warp[NPIX], warp_l1[NPIX / 4], warp_l2[NPIX / 16];
    uint8_t tmp[NPIX / 2];
    float eig[NPIX];
    int16_t gx[NPIX], gy[NPIX];
    uint8_t blocked[NPIX];
    uint16_t cand[MAX_CAND];
    float p0[MAXC][2];
#if OPT_PRECOMP_TPL
    KeyTpl kt[MAXC];
#endif
    float res[MAXC][MAXNB][2];
    float base[MAXC][MAXNB][2];
    uint8_t cnt[MAXC];
    uint8_t hist[GRID][GRID][BINS];
};

constexpr uint32_t MAGIC = 0x52454C46u;
Ctx* g = nullptr;
uint32_t (*g_clock)(void) = nullptr;
inline uint32_t now_us() { return g_clock != nullptr ? g_clock() : 0u; }

#if OPT_DUMP_DIST
uint32_t g_iter_hist_fwd[22] = {0};
uint32_t g_iter_hist_bwd[22] = {0};
uint32_t g_shift_hist[40] = {0};     // all fwd tracks (0.5 px bins up to 20 px)
uint32_t g_shift_ok_hist[40] = {0};  // FB-passed tracks ONLY (0.5 px bins up to 20 px)
struct DistDumper {
    ~DistDumper() {
        auto dump_q = [](const char* name, const uint32_t* h, int n, float scale) {
            uint64_t tot = 0; for (int i = 0; i < n; ++i) tot += h[i];
            if (!tot) return;
            auto qv = [&](double q) {
                uint64_t a = 0, tgt = (uint64_t)(q * tot);
                for (int i = 0; i < n; ++i) { a += h[i]; if (a >= tgt) return i * scale; }
                return (n - 1) * scale;
            };
            fprintf(stderr, "DIST %s (n=%llu): p50=%.1f p75=%.1f p90=%.1f p95=%.1f p99=%.1f\n",
                    name, (unsigned long long)tot, qv(0.5), qv(0.75), qv(0.9), qv(0.95), qv(0.99));
        };
        dump_q("fwd_iters", g_iter_hist_fwd, 22, 1.0f);
        dump_q("bwd_iters", g_iter_hist_bwd, 22, 1.0f);
        dump_q("res_shift_all_px", g_shift_hist, 40, 0.5f);
        dump_q("res_shift_fb_ok_px", g_shift_ok_hist, 40, 0.5f);
    }
} g_dist_dumper;
#endif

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

void pyr_down(const uint8_t* src, int w, int h, uint8_t* dst, uint8_t* tmp) {
    const int w2 = w / 2, h2 = h / 2;
    for (int y = 0; y < h; ++y) {
        const uint8_t* s = src + y * w;
        uint8_t* t = tmp + y * w2;
        for (int x = 0; x < w2; ++x) {
            const int c = 2 * x;
            const int xm2 = c - 2 < 0 ? 0 : c - 2, xm1 = c - 1 < 0 ? 0 : c - 1;
            const int xp1 = c + 1 >= w ? w - 1 : c + 1, xp2 = c + 2 >= w ? w - 1 : c + 2;
            t[x] = static_cast<uint8_t>((s[xm2] + 4 * s[xm1] + 6 * s[c] + 4 * s[xp1] + s[xp2] + 8) >> 4);
        }
    }
    for (int y = 0; y < h2; ++y) {
        const int c = 2 * y;
        const int ym2 = c - 2 < 0 ? 0 : c - 2, ym1 = c - 1 < 0 ? 0 : c - 1;
        const int yp1 = c + 1 >= h ? h - 1 : c + 1, yp2 = c + 2 >= h ? h - 1 : c + 2;
        for (int x = 0; x < w2; ++x) {
            dst[y * w2 + x] = static_cast<uint8_t>((tmp[ym2 * w2 + x] + 4 * tmp[ym1 * w2 + x] + 6 * tmp[c * w2 + x] +
                                                    4 * tmp[yp1 * w2 + x] + tmp[yp2 * w2 + x] + 8) >> 4);
        }
    }
}

void build_pyr(const uint8_t* l0, uint8_t* l1, uint8_t* l2, uint8_t* tmp, Pyr* p) {
    if (LEVELS > 1) pyr_down(l0, W, H, l1, tmp);
    if (LEVELS > 2) pyr_down(l1, W / 2, H / 2, l2, tmp);
    p->lv[0] = l0; p->w[0] = W;     p->h[0] = H;
    p->lv[1] = l1; p->w[1] = W / 2; p->h[1] = H / 2;
    p->lv[2] = l2; p->w[2] = W / 4; p->h[2] = H / 4;
}

void warp_rigid(const uint8_t* src, uint8_t* dst, float a, float b, float tx, float ty) {
    const int32_t da = static_cast<int32_t>(a * 65536.0f), db = static_cast<int32_t>(b * 65536.0f);
    for (int y = 0; y < H; ++y) {
        int32_t sx = static_cast<int32_t>((-b * static_cast<float>(y) + tx) * 65536.0f);
        int32_t sy = static_cast<int32_t>((a * static_cast<float>(y) + ty) * 65536.0f);
        uint8_t* d = dst + y * W;
        for (int x = 0; x < W; ++x, sx += da, sy += db) {
            const int ix = sx >> 16, iy = sy >> 16;
            if (sx < 0 || sy < 0 || ix >= W - 1 || iy >= H - 1) { d[x] = 0; continue; }
            const int fx = (sx >> 8) & 255, fy = (sy >> 8) & 255;
            const uint8_t* p = src + iy * W + ix;
            const int top = p[0] * 256 + fx * (p[1] - p[0]);
            const int bot = p[W] * 256 + fx * (p[W + 1] - p[W]);
            d[x] = static_cast<uint8_t>((top * 256 + fy * (bot - top) + 32768) >> 16);
        }
    }
}

bool patch(const uint8_t* im, int w, int h, float cx, float cy, int half, int16_t* out) {
    const int n = 2 * half + 1;
    const float fx0 = cx - static_cast<float>(half), fy0 = cy - static_cast<float>(half);
    if (!(fx0 >= 0.0f) || !(fy0 >= 0.0f)) return false;
    const int ix = static_cast<int>(fx0), iy = static_cast<int>(fy0);
    if (ix + n >= w || iy + n >= h) return false;
    const int ax = static_cast<int>((fx0 - static_cast<float>(ix)) * 256.0f), ay = static_cast<int>((fy0 - static_cast<float>(iy)) * 256.0f);
    const int w00 = (256 - ax) * (256 - ay), w01 = ax * (256 - ay), w10 = (256 - ax) * ay, w11 = ax * ay;
    for (int r = 0; r < n; ++r) {
        const uint8_t* p = im + (iy + r) * w + ix;
        const uint8_t* q = p + w;
        int16_t* o = out + r * n;
        for (int c = 0; c < n; ++c)
            o[c] = static_cast<int16_t>((w00 * p[c] + w01 * p[c + 1] + w10 * q[c] + w11 * q[c + 1] + 1024) >> 11);
    }
    return true;
}

#if OPT_NOWARP
// Sample a rotated bilinear patch directly from raw neighbor image `im` (w x h) without warping the whole frame!
// Warped coordinate (wx, wy) maps to raw coordinate: sx = ca*wx - sa*wy + tx, sy = sa*wx + ca*wy + ty.
// Uses 16.16 fixed-point stepping along each row (2 additions/px, identical speed to unrotated patch!).
bool patch_rot(const uint8_t* im, int w, int h, float wx_c, float wy_c, int half,
               float ca, float sa, float tx, float ty, int16_t* out) {
    // Fast path: when |dyaw| < ~1.1 deg (ca ~ 1, |sa| < 0.02), corner error over half=5px is < 0.1 px!
    // Delegate directly to axis-aligned patch() with hoisted bilinear weights!
    if (fabsf(sa) < 0.02f) {
        const float sx_c = ca * wx_c - sa * wy_c + tx;
        const float sy_c = sa * wx_c + ca * wy_c + ty;
        return patch(im, w, h, sx_c, sy_c, half, out);
    }
    const int n = 2 * half + 1;
    const float wx0 = wx_c - static_cast<float>(half), wy0 = wy_c - static_cast<float>(half);
    const float sx00 = ca * wx0 - sa * wy0 + tx;
    const float sy00 = sa * wx0 + ca * wy0 + ty;
    // Fast bounding-box OOB check on the 4 corners of the patch
    const float span = static_cast<float>(n - 1);
    const float sx10 = sx00 + ca * span, sy10 = sy00 + sa * span;
    const float sx01 = sx00 - sa * span, sy01 = sy00 + ca * span;
    const float sx11 = sx10 - sa * span, sy11 = sy10 + ca * span;
    const float minx = fminf(fminf(sx00, sx10), fminf(sx01, sx11));
    const float maxx = fmaxf(fmaxf(sx00, sx10), fmaxf(sx01, sx11));
    const float miny = fminf(fminf(sy00, sy10), fminf(sy01, sy11));
    const float maxy = fmaxf(fmaxf(sy00, sy10), fmaxf(sy01, sy11));
    if (!(minx >= 0.0f) || !(miny >= 0.0f) || maxx >= static_cast<float>(w - 1) || maxy >= static_cast<float>(h - 1))
        return false;
    const int32_t dcx = static_cast<int32_t>(ca * 65536.0f), dcy = static_cast<int32_t>(sa * 65536.0f);
    const int32_t drx = static_cast<int32_t>(-sa * 65536.0f), dry = static_cast<int32_t>(ca * 65536.0f);
    int32_t rx0 = static_cast<int32_t>(sx00 * 65536.0f), ry0 = static_cast<int32_t>(sy00 * 65536.0f);
    for (int r = 0; r < n; ++r, rx0 += drx, ry0 += dry) {
        int32_t sx = rx0, sy = ry0;
        int16_t* o = out + r * n;
        for (int c = 0; c < n; ++c, sx += dcx, sy += dcy) {
            const int ix = sx >> 16, iy = sy >> 16;
            const int fx = (sx >> 8) & 255, fy = (sy >> 8) & 255;
            const uint8_t* p = im + iy * w + ix;
            const int top = (p[0] << 8) + fx * (p[1] - p[0]);
            const int bot = (p[w] << 8) + fx * (p[w + 1] - p[w]);
            o[c] = static_cast<int16_t>(((top << 8) + fy * (bot - top) + 1024) >> 11);
        }
    }
    return true;
}
#endif

int detect_corners(const uint8_t* im, float (*out)[2]) {
    const float cx = (W - 1) * 0.5f, cy = (H - 1) * 0.5f;
    const int x0 = static_cast<int>(cx - RIM * W * 0.5f) - 1, x1 = static_cast<int>(cx + RIM * W * 0.5f) + 2;
    const int y0 = static_cast<int>(cy - RIM * H * 0.5f) - 1, y1 = static_cast<int>(cy + RIM * H * 0.5f) + 2;
    for (int y = y0 - 1; y <= y1 + 1; ++y) {
        for (int x = x0 - 1; x <= x1 + 1; ++x) {
            const uint8_t* p = im + y * W + x;
            g->gx[y * W + x] = static_cast<int16_t>((p[-W + 1] + 2 * p[1] + p[W + 1]) - (p[-W - 1] + 2 * p[-1] + p[W - 1]));
            g->gy[y * W + x] = static_cast<int16_t>((p[W - 1] + 2 * p[W] + p[W + 1]) - (p[-W - 1] + 2 * p[-W] + p[-W + 1]));
        }
    }
    float vmax = 0.0f;
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            int sxx = 0, syy = 0, sxy = 0;
            for (int dy = -1; dy <= 1; ++dy) {
                const int16_t* px = g->gx + (y + dy) * W + x;
                const int16_t* py = g->gy + (y + dy) * W + x;
                for (int dx = -1; dx <= 1; ++dx) {
                    const int gx = px[dx], gy = py[dx];
                    sxx += gx * gx; syy += gy * gy; sxy += gx * gy;
                }
            }
            const float a = static_cast<float>(sxx), c = static_cast<float>(syy), b = static_cast<float>(sxy);
            const float e = 0.5f * (a + c) - sqrtf(0.25f * (a - c) * (a - c) + b * b);
            g->eig[y * W + x] = e;
            const float un = (static_cast<float>(x) - cx) / (W * 0.5f), vn = (static_cast<float>(y) - cy) / (H * 0.5f);
            if (un * un + vn * vn < RIM * RIM && e > vmax) vmax = e;
        }
    }
    const float thr = 0.01f * vmax;
    int nc = 0;
    for (int y = y0 + 1; y < y1; ++y) {
        for (int x = x0 + 1; x < x1; ++x) {
            const float e = g->eig[y * W + x];
            if (e <= thr || e <= 0.0f) continue;
            const float un = (static_cast<float>(x) - cx) / (W * 0.5f), vn = (static_cast<float>(y) - cy) / (H * 0.5f);
            if (un * un + vn * vn >= RIM * RIM) continue;
            const float* q = g->eig + y * W + x;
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

#if OPT_PRECOMP_TPL
void precompute_key_templates(const Pyr& pyr_s, int nc) {
    int16_t raw[(LK_N + 2) * (LK_N + 2)];
    const int n2 = LK_N + 2;
    const float k = 1.0f / (64.0f * 64.0f);
    const float kb = 1.0f / (32.0f * 64.0f);
    for (int i = 0; i < nc; ++i) {
        KeyTpl& kt = g->kt[i];
        kt.ok[0] = 0; kt.ok[1] = 0;
        const float px = g->p0[i][0], py = g->p0[i][1];
        for (int lv = 0; lv < LEVELS; ++lv) {
            const float s = 1.0f / static_cast<float>(1 << lv);
            const float cx = px * s, cy = py * s;
            bool got = false;
            if (lv == 0) {
                // Exact integer corner! Zero bilinear math needed!
                const int ix = static_cast<int>(px) - (LK_HALF + 1);
                const int iy = static_cast<int>(py) - (LK_HALF + 1);
                if (ix >= 0 && iy >= 0 && ix + n2 <= W && iy + n2 <= H) {
                    for (int r = 0; r < n2; ++r) {
                        const uint8_t* p = pyr_s.lv[0] + (iy + r) * W + ix;
                        int16_t* o = raw + r * n2;
                        for (int c = 0; c < n2; ++c) o[c] = static_cast<int16_t>(p[c] << 5);
                    }
                    got = true;
                }
            } else {
                got = patch(pyr_s.lv[lv], pyr_s.w[lv], pyr_s.h[lv], cx, cy, LK_HALF + 1, raw);
            }
            if (!got) continue;
            int64_t sxx = 0, sxy = 0, syy = 0;
            for (int r = 0; r < LK_N; ++r) {
                const int16_t* t = raw + (r + 1) * n2 + 1;
                for (int c = 0; c < LK_N; ++c) {
                    const int dx = t[c + 1] - t[c - 1], dy = t[c + n2] - t[c - n2];
                    kt.tpl[lv][r * LK_N + c] = t[c];
                    kt.ix[lv][r * LK_N + c] = static_cast<int16_t>(dx);
                    kt.iy[lv][r * LK_N + c] = static_cast<int16_t>(dy);
                    sxx += dx * dx; sxy += dx * dy; syy += dy * dy;
                }
            }
            const float gxx = static_cast<float>(sxx) * k, gxy = static_cast<float>(sxy) * k, gyy = static_cast<float>(syy) * k;
            const float det = gxx * gyy - gxy * gxy;
            const float min_eig = 0.5f * (gxx + gyy) - sqrtf(0.25f * (gxx - gyy) * (gxx - gyy) + gxy * gxy);
            if (det > 1e-3f && min_eig > 1.0f * LK_AREA) {
                const float inv_kb = kb / det;
                kt.h_xx[lv] = gyy * inv_kb;
                kt.h_xy[lv] = gxy * inv_kb;
                kt.h_yy[lv] = gxx * inv_kb;
                kt.ok[lv] = 1;
            }
        }
    }
}
#endif

// Forward tracking: keyframe corner i -> neighbor (either warped pyr_k or direct rotated raw pyr_k!)
bool lk_track_fwd(const Pyr& pyr_s, const Pyr& pyr_k, int ci, float px, float py,
                  float ca, float sa, float tx, float ty, float* qx, float* qy, int* out_sad) {
    (void)pyr_s; (void)ci; (void)ca; (void)sa; (void)tx; (void)ty;
    int16_t win[LK_AREA];
#if !OPT_PRECOMP_TPL
    int16_t tpl_raw[(LK_N + 2) * (LK_N + 2)], ix_loc[LK_AREA], iy_loc[LK_AREA];
#endif
    float vx = 0.0f, vy = 0.0f;
    int last_sad = 999999;
    for (int lv = LEVELS - 1; lv >= 0; --lv) {
        const float s = 1.0f / static_cast<float>(1 << lv);
        const float cx = px * s, cy = py * s;
        bool done = false;
#if OPT_PRECOMP_TPL
        const KeyTpl& kt = g->kt[ci];
        if (kt.ok[lv]) {
            const int16_t* tpl_p = kt.tpl[lv];
            const int16_t* ix_p = kt.ix[lv];
            const int16_t* iy_p = kt.iy[lv];
            const float hxx = kt.h_xx[lv], hxy = kt.h_xy[lv], hyy = kt.h_yy[lv];
            done = true;
            const float tx_l = tx * s, ty_l = ty * s;
            int it = 0;
            for (; it < LK_MAX_ITER; ++it) {
#if OPT_NOWARP
                if (!patch_rot(pyr_k.lv[lv], pyr_k.w[lv], pyr_k.h[lv], cx + vx, cy + vy, LK_HALF, ca, sa, tx_l, ty_l, win)) { done = false; break; }
#else
                if (!patch(pyr_k.lv[lv], pyr_k.w[lv], pyr_k.h[lv], cx + vx, cy + vy, LK_HALF, win)) { done = false; break; }
#endif
                int64_t sbx = 0, sby = 0;
                int32_t sad = 0;
                for (int idx = 0; idx < LK_AREA; ++idx) {
                    const int d = tpl_p[idx] - win[idx];
                    sbx += static_cast<int32_t>(d) * ix_p[idx];
                    sby += static_cast<int32_t>(d) * iy_p[idx];
                    if (OPT_FWD_ONLY_SAD > 0) sad += d < 0 ? -d : d;
                }
                last_sad = sad;
                const float fbx = static_cast<float>(sbx), fby = static_cast<float>(sby);
                const float dx = hxx * fbx - hxy * fby, dy = hyy * fby - hxy * fbx;
                vx += dx; vy += dy;
                if (dx * dx + dy * dy < 0.03f * 0.03f) { ++it; break; }
            }
#if OPT_DUMP_DIST
            if (lv == 0 && done) g_iter_hist_fwd[it <= 20 ? it : 21]++;
#endif
        }
#else
        if (patch(pyr_s.lv[lv], pyr_s.w[lv], pyr_s.h[lv], cx, cy, LK_HALF + 1, tpl_raw)) {
            int64_t sxx = 0, sxy = 0, syy = 0;
            const int n2 = LK_N + 2;
            for (int r = 0; r < LK_N; ++r) {
                const int16_t* t = tpl_raw + (r + 1) * n2 + 1;
                for (int c = 0; c < LK_N; ++c) {
                    const int dx = t[c + 1] - t[c - 1], dy = t[c + n2] - t[c - n2];
                    ix_loc[r * LK_N + c] = static_cast<int16_t>(dx); iy_loc[r * LK_N + c] = static_cast<int16_t>(dy);
                    sxx += dx * dx; sxy += dx * dy; syy += dy * dy;
                }
            }
            const float k = 1.0f / (64.0f * 64.0f);
            const float gxx = static_cast<float>(sxx) * k, gxy = static_cast<float>(sxy) * k, gyy = static_cast<float>(syy) * k;
            const float det = gxx * gyy - gxy * gxy;
            const float min_eig = 0.5f * (gxx + gyy) - sqrtf(0.25f * (gxx - gyy) * (gxx - gyy) + gxy * gxy);
            if (det > 1e-3f && min_eig > 1.0f * LK_AREA) {
                const float inv = 1.0f / det;
                const float kb = 1.0f / (32.0f * 64.0f);
                const float tx_l = tx * s, ty_l = ty * s;
                done = true;
                int it = 0;
                for (; it < LK_MAX_ITER; ++it) {
#if OPT_NOWARP
                    if (!patch_rot(pyr_k.lv[lv], pyr_k.w[lv], pyr_k.h[lv], cx + vx, cy + vy, LK_HALF, ca, sa, tx_l, ty_l, win)) { done = false; break; }
#else
                    if (!patch(pyr_k.lv[lv], pyr_k.w[lv], pyr_k.h[lv], cx + vx, cy + vy, LK_HALF, win)) { done = false; break; }
#endif
                    int64_t sbx = 0, sby = 0;
                    int32_t sad = 0;
                    for (int r = 0; r < LK_N; ++r) {
                        const int16_t* t = tpl_raw + (r + 1) * n2 + 1;
                        const int16_t* wr = win + r * LK_N;
                        const int16_t* gxr = ix_loc + r * LK_N;
                        const int16_t* gyr = iy_loc + r * LK_N;
                        int32_t rx = 0, ry = 0;
                        for (int c = 0; c < LK_N; ++c) {
                            const int d = t[c] - wr[c];
                            rx += d * gxr[c]; ry += d * gyr[c];
                            if (OPT_FWD_ONLY_SAD > 0) sad += d < 0 ? -d : d;
                        }
                        sbx += rx; sby += ry;
                    }
                    last_sad = sad;
                    const float bx = static_cast<float>(sbx) * kb, by = static_cast<float>(sby) * kb;
                    const float dx = inv * (gyy * bx - gxy * by), dy = inv * (gxx * by - gxy * bx);
                    vx += dx; vy += dy;
                    if (dx * dx + dy * dy < 0.03f * 0.03f) { ++it; break; }
                }
#if OPT_DUMP_DIST
                if (lv == 0 && done) g_iter_hist_fwd[it <= 20 ? it : 21]++;
#endif
            }
        }
#endif
        if (lv == 0) {
            if (!done) return false;
        } else {
            vx *= 2.0f; vy *= 2.0f;
        }
    }
    *qx = px + vx; *qy = py + vy;
    if (out_sad) *out_sad = last_sad;
#if OPT_DUMP_DIST
    const int sb = static_cast<int>(hypotf(vx, vy) * 2.0f);
    g_shift_hist[sb < 39 ? sb : 39]++;
#endif
    return isfinite(*qx) && isfinite(*qy);
}

// Backward tracking: neighbor (x1, y1) -> keyframe (xb, yb).
// When OPT_BWD_WARM_L0=1, starts at level 0 directly with initial guess (-vx_fwd, -vy_fwd)!
bool lk_track_bwd(const Pyr& pyr_k, const Pyr& pyr_s, float x1, float y1, float init_vx, float init_vy,
                  float ca, float sa, float tx, float ty, float* qx, float* qy) {
    (void)ca; (void)sa; (void)tx; (void)ty;
    int16_t tpl[(LK_N + 2) * (LK_N + 2)], win[LK_AREA], ix[LK_AREA], iy[LK_AREA];
#if OPT_BWD_WARM_L0
    const int start_lv = 0;
    float vx = init_vx, vy = init_vy;
#else
    (void)init_vx; (void)init_vy;
    const int start_lv = LEVELS - 1;
    float vx = 0.0f, vy = 0.0f;
#endif
    for (int lv = start_lv; lv >= 0; --lv) {
        const float s = 1.0f / static_cast<float>(1 << lv);
        const float cx = x1 * s, cy = y1 * s;
        const float tx_l = tx * s, ty_l = ty * s;
        bool done = false;
#if OPT_NOWARP
        const bool got_t = patch_rot(pyr_k.lv[lv], pyr_k.w[lv], pyr_k.h[lv], cx, cy, LK_HALF + 1, ca, sa, tx_l, ty_l, tpl);
#else
        const bool got_t = patch(pyr_k.lv[lv], pyr_k.w[lv], pyr_k.h[lv], cx, cy, LK_HALF + 1, tpl);
#endif
        if (got_t) {
            int64_t sxx = 0, sxy = 0, syy = 0;
            const int n2 = LK_N + 2;
            for (int r = 0; r < LK_N; ++r) {
                const int16_t* t = tpl + (r + 1) * n2 + 1;
                for (int c = 0; c < LK_N; ++c) {
                    const int dx = t[c + 1] - t[c - 1], dy = t[c + n2] - t[c - n2];
                    ix[r * LK_N + c] = static_cast<int16_t>(dx); iy[r * LK_N + c] = static_cast<int16_t>(dy);
                    sxx += dx * dx; sxy += dx * dy; syy += dy * dy;
                }
            }
            const float k = 1.0f / (64.0f * 64.0f);
            const float gxx = static_cast<float>(sxx) * k, gxy = static_cast<float>(sxy) * k, gyy = static_cast<float>(syy) * k;
            const float det = gxx * gyy - gxy * gxy;
            const float min_eig = 0.5f * (gxx + gyy) - sqrtf(0.25f * (gxx - gyy) * (gxx - gyy) + gxy * gxy);
            if (det > 1e-3f && min_eig > 1.0f * LK_AREA) {
                const float inv = 1.0f / det;
                const float kb = 1.0f / (32.0f * 64.0f);
                done = true;
                int it = 0;
                for (; it < LK_MAX_ITER; ++it) {
                    if (!patch(pyr_s.lv[lv], pyr_s.w[lv], pyr_s.h[lv], cx + vx, cy + vy, LK_HALF, win)) { done = false; break; }
                    int64_t sbx = 0, sby = 0;
                    for (int r = 0; r < LK_N; ++r) {
                        const int16_t* t = tpl + (r + 1) * n2 + 1;
                        const int16_t* wr = win + r * LK_N;
                        const int16_t* gxr = ix + r * LK_N;
                        const int16_t* gyr = iy + r * LK_N;
                        int32_t rx = 0, ry = 0;
                        for (int c = 0; c < LK_N; ++c) {
                            const int d = t[c] - wr[c];
                            rx += d * gxr[c]; ry += d * gyr[c];
                        }
                        sbx += rx; sby += ry;
                    }
                    const float bx = static_cast<float>(sbx) * kb, by = static_cast<float>(sby) * kb;
                    const float dx = inv * (gyy * bx - gxy * by), dy = inv * (gxx * by - gxy * bx);
                    vx += dx; vy += dy;
                    if (dx * dx + dy * dy < 0.03f * 0.03f) { ++it; break; }
                }
#if OPT_DUMP_DIST
                if (lv == 0 && done) g_iter_hist_bwd[it <= 20 ? it : 21]++;
#endif
            }
        }
        if (lv == 0) {
            if (!done) return false;
        } else {
            vx *= 2.0f; vy *= 2.0f;
        }
    }
    *qx = x1 + vx; *qy = y1 + vy;
    return isfinite(*qx) && isfinite(*qy);
}

struct Hom { double h[9]; };

inline void hom_apply(const Hom& m, double x, double y, double* u, double* v) {
    const double d = m.h[6] * x + m.h[7] * y + m.h[8];
    const double inv = fabs(d) > 1e-12 ? 1.0 / d : 0.0;
    *u = (m.h[0] * x + m.h[1] * y + m.h[2]) * inv;
    *v = (m.h[3] * x + m.h[4] * y + m.h[5]) * inv;
}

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

int hom_ransac(const float (*src_px)[2], const float (*dst_px)[2], int n, Hom* out, uint8_t* inl) {
    float src[MAXC][2], dst[MAXC][2];
    int16_t idx[MAXC];
    const double sc = 1.0 / 80.0;
    for (int i = 0; i < n; ++i) {
        src[i][0] = static_cast<float>((src_px[i][0] - 80.0) * sc); src[i][1] = static_cast<float>((src_px[i][1] - 60.0) * sc);
        dst[i][0] = static_cast<float>((dst_px[i][0] - 80.0) * sc); dst[i][1] = static_cast<float>((dst_px[i][1] - 60.0) * sc);
    }
    const double thr2 = (RANSAC_PX * sc) * (RANSAC_PX * sc);
    uint32_t rng = 0x1234567u;
    int best = 0;
    Hom hb;
    memset(&hb, 0, sizeof(hb));
    const int early_thr = static_cast<int>(0.72f * static_cast<float>(n));
    for (int it = 0; it < RANSAC_ITERS; ++it) {
        int16_t pick[4];
        bool ok = true;
        for (int j = 0; j < 4; ++j) {
            rng = rng * 1664525u + 1013904223u;
            pick[j] = static_cast<int16_t>((rng >> 8) % static_cast<uint32_t>(n));
            for (int k = 0; k < j; ++k) ok = ok && pick[k] != pick[j];
        }
        Hom hc;
        if (!ok || !hom_fit(src, dst, pick, 4, &hc)) continue;
        int cnt = 0;
        for (int i = 0; i < n; ++i) {
            double u, v;
            hom_apply(hc, src[i][0], src[i][1], &u, &v);
            const double du = u - dst[i][0], dv = v - dst[i][1];
            cnt += (du * du + dv * dv < thr2) ? 1 : 0;
        }
        if (cnt > best) {
            best = cnt; hb = hc;
#if OPT_RANSAC_EARLY
            if (best >= early_thr && it >= 12) break;
#endif
        }
    }
    if (best < 8) return 0;
    int n_in = 0;
    for (int pass = 0; pass < OPT_RANSAC_REFITS; ++pass) {
        n_in = 0;
        for (int i = 0; i < n; ++i) {
            double u, v;
            hom_apply(hb, src[i][0], src[i][1], &u, &v);
            const double du = u - dst[i][0], dv = v - dst[i][1];
            inl[i] = (du * du + dv * dv < thr2) ? 1 : 0;
            if (inl[i]) idx[n_in++] = static_cast<int16_t>(i);
        }
        Hom hr;
        if (n_in < 8 || !hom_fit(src, dst, idx, n_in, &hr)) return 0;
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
        const float b = hypotf(pk.n - ps.n, pk.e - ps.e);
        if (b < BASE_MIN * ps.alt || b > BASE_MAX * ps.alt) continue;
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
    const float cys = cosf(ps.yaw), sys = sinf(ps.yaw);
    const float df = tn * cys + te * sys, dr = -tn * sys + te * cys;
    const float bpx = (W / 4.0f) * df / (g->ku * zs), bpy = (H / 4.0f) * dr / (g->kv * zs);
    if (hypotf(bpx, bpy) < 2.2f) return false;
    const float dyaw = pk.yaw - ps.yaw, cyk = cosf(pk.yaw), syk = sinf(pk.yaw);
    const float dfk = tn * cyk + te * syk, drk = -tn * syk + te * cyk;
    const float du = (W / 2.0f) * dfk / (g->ku * zs) + (PXR / 2.0f) * (pk.pitch - ps.pitch);
    const float dv = (H / 2.0f) * drk / (g->kv * zs) - (PXR / 2.0f) * (pk.roll - ps.roll);
    const float c = cosf(-dyaw), sn = sinf(-dyaw), cx = W / 2.0f, cy = H / 2.0f;
    const float tx = cx - c * cx + sn * cy + du, ty = cy - sn * cx - c * cy + dv;

    const uint32_t t_a = now_us();
    Pyr pyr_k;
#if OPT_NOWARP
    // ZERO warp_rigid, ZERO per-neighbor build_pyr! Point straight at ring slot k!
    const int sk = ring_slot(k);
    pyr_k.lv[0] = g->img[sk]; pyr_k.w[0] = W; pyr_k.h[0] = H;
#if OPT_LEVELS > 1
    pyr_k.lv[1] = g->img_l1[sk]; pyr_k.w[1] = W / 2; pyr_k.h[1] = H / 2;
#else
    pyr_k.lv[1] = nullptr; pyr_k.w[1] = 0; pyr_k.h[1] = 0;
#endif
    pyr_k.lv[2] = nullptr; pyr_k.w[2] = 0; pyr_k.h[2] = 0;
#else
    warp_rigid(g->img[ring_slot(k)], g->warp, c, sn, tx, ty);
    build_pyr(g->warp, g->warp_l1, g->warp_l2, g->tmp, &pyr_k);
#endif
    const uint32_t t_b = now_us();
    g->st.us_warp += t_b - t_a;

    float a[MAXC][2], q0[MAXC][2];
    int16_t id[MAXC];
    int n_ok = 0;
    for (int i = 0; i < nc; ++i) {
#if OPT_EARLY_ABORT
        if (n_ok + (nc - i) < 20) break;
#endif
        float x1, y1, xb, yb;
        int sad = 0;
        if (!lk_track_fwd(pyr_s, pyr_k, i, g->p0[i][0], g->p0[i][1], c, sn, tx, ty, &x1, &y1, &sad)) continue;
        if (x1 < 4.0f || x1 >= W - 4.0f || y1 < 4.0f || y1 >= H - 4.0f) continue;
#if OPT_FWD_ONLY_SAD > 0
        // No backward LK: gate on mean abs photometric residual (tpl & win are in 1/32 grey levels)
        if (sad >= OPT_FWD_ONLY_SAD * 32 * LK_AREA) continue;
#else
        if (!lk_track_bwd(pyr_k, pyr_s, x1, y1, g->p0[i][0] - x1, g->p0[i][1] - y1, c, sn, tx, ty, &xb, &yb)) continue;
        const float ex = xb - g->p0[i][0], ey = yb - g->p0[i][1];
        if (ex * ex + ey * ey >= FB_MAX * FB_MAX) continue;
#endif
        a[n_ok][0] = x1; a[n_ok][1] = y1; q0[n_ok][0] = g->p0[i][0]; q0[n_ok][1] = g->p0[i][1];
#if OPT_DUMP_DIST
        const int sb_ok = static_cast<int>(hypotf(x1 - g->p0[i][0], y1 - g->p0[i][1]) * 2.0f);
        g_shift_ok_hist[sb_ok < 39 ? sb_ok : 39]++;
#endif
        id[n_ok++] = static_cast<int16_t>(i);
    }
    const uint32_t t_c = now_us();
    g->st.us_track += t_c - t_b;
    if (n_ok < 20) { g->st.pairs_lk_fail++; return false; }
    Hom hr;
    uint8_t inl[MAXC];
    const int n_in = hom_ransac(a, q0, n_ok, &hr, inl);
    g->st.us_plane += now_us() - t_c;
    if (n_in == 0 || static_cast<float>(n_in) < INLIER_MIN * static_cast<float>(n_ok)) { g->st.pairs_h_fail++; return false; }
    const double ccx = 79.0, ccy = 59.0;
    const double wx = ccx - tx, wy = ccy - ty;
    const double kx = c * wx + sn * wy, ky = -sn * wx + c * wy;
    double hx, hy;
    hom_apply(hr, kx, ky, &hx, &hy);
    const float hsx = static_cast<float>(0.5 * (hx - ccx)), hsy = static_cast<float>(0.5 * (hy - ccy));
    const float bix = -(hsx - (PXR / 4.0f) * (ps.pitch - pk.pitch)), biy = -(hsy + (PXR / 4.0f) * (ps.roll - pk.roll));
    const float scale = (bix * bpx + biy * bpy) / (bpx * bpx + bpy * bpy + 1e-6f);
    if (scale < SCALE_MIN || scale > SCALE_MAX) { g->st.pairs_scale_fail++; return false; }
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
    for (int i = 0; i < n_ok; ++i) {
        const int ci = id[i];
        const int j = g->cnt[ci];
        if (j >= MAXNB) continue;
        g->res[ci][j][0] = rx[i] - zx; g->res[ci][j][1] = ry[i] - zy;
        g->base[ci][j][0] = b160x; g->base[ci][j][1] = b160y;
        g->cnt[ci] = static_cast<uint8_t>(j + 1);
    }
    return true;
}

void hist_add(int gi, int gj, float h) {
    int b = static_cast<int>((h - SENTAI_RELIEF_H_LO_M) / SENTAI_RELIEF_BIN_M);
    if (b < 0) b = 0;
    if (b >= BINS) b = BINS - 1;
    uint8_t* cell = g->hist[gi][gj];
    if (cell[b] == 255)
        for (int i = 0; i < BINS; ++i) cell[i] = static_cast<uint8_t>(cell[i] >> 1);
    cell[b]++;
}

int solve_corners(uint32_t s, int nc) {
    const sentai_relief_pose_t& ps = g->pose[ring_slot(s)];
    const float zs = ps.alt, cy = cosf(ps.yaw), sy = sinf(ps.yaw);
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
                e[j] = hypotf(ex, ey);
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
        const float f = -g->ku * (u - 159.5f) / 160.0f, r = -g->kv * (v - 119.5f) / 120.0f;
        const float wn = ps.n + (f * cy - r * sy) * (zs - h), we = ps.e + (f * sy + r * cy) * (zs - h);
        const int gi = static_cast<int>(floorf((wn - g->n0) / SENTAI_RELIEF_CELL_M));
        const int gj = static_cast<int>(floorf((we - g->e0) / SENTAI_RELIEF_CELL_M));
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
    const int nc = detect_corners(im, g->p0);
    g->st.us_corners = now_us() - t_k;
    g->st.last_corners = static_cast<uint32_t>(nc);
    if (nc < MIN_CORNERS) { g->st.key_no_corners++; return 0; }
    Pyr pyr_s;
#if OPT_NOWARP
    const int ss = ring_slot(s);
    pyr_s.lv[0] = g->img[ss]; pyr_s.w[0] = W; pyr_s.h[0] = H;
#if OPT_LEVELS > 1
    pyr_s.lv[1] = g->img_l1[ss]; pyr_s.w[1] = W / 2; pyr_s.h[1] = H / 2;
#else
    pyr_s.lv[1] = nullptr; pyr_s.w[1] = 0; pyr_s.h[1] = 0;
#endif
    pyr_s.lv[2] = nullptr; pyr_s.w[2] = 0; pyr_s.h[2] = 0;
#else
    build_pyr(im, g->key_l1, g->key_l2, g->tmp, &pyr_s);
#endif
#if OPT_PRECOMP_TPL
    precompute_key_templates(pyr_s, nc);
#endif
    memset(g->cnt, 0, sizeof(g->cnt));
    int used = 0;
    for (int j = 0; j < n_nb; ++j) {
        g->st.pairs_tried++;
        if (solve_pair(s, nb[j], pyr_s, nc)) { ++used; g->st.pairs_used++; }
    }
    g->st.last_nb = static_cast<uint32_t>(used);
    if (used < MIN_NB) { g->st.key_no_nb++; return 0; }
    g->st.keyframes++;
    return solve_corners(s, nc);
}

}  // namespace

extern "C" {

size_t sentai_relief_arena_bytes(void) { return sizeof(Ctx); }

int sentai_relief_init(void* arena, size_t bytes, float n0, float e0) {
    if (arena == nullptr || bytes < sizeof(Ctx) || (reinterpret_cast<uintptr_t>(arena) & 7u) != 0) return SENTAI_RELIEF_E_ARG;
    if (!isfinite(n0) || !isfinite(e0)) return SENTAI_RELIEF_E_ARG;
    g = static_cast<Ctx*>(arena);
    memset(g, 0, sizeof(Ctx));
    g->magic = MAGIC; g->n0 = n0; g->e0 = e0; g->ku = 0.5607f; g->kv = 0.4205f;
    return SENTAI_RELIEF_OK;
}

int sentai_relief_set_camera(float ku, float kv, float u_off_px, float v_off_px) {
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
    const int sl = ring_slot(s);
    memcpy(g->img[sl], img160, NPIX);
#if OPT_NOWARP && (OPT_LEVELS > 1)
    pyr_down(g->img[sl], W, H, g->img_l1[sl], g->tmp);
#endif
    g->pose[sl] = *pose;
    g->count = s + 1;
    g->st.frames = g->count;
    if (s % KEY_STEP != 1 || s < 25) return 0;
    return solve_keyframe(s);
}

int sentai_relief_cell(int gi, int gj, int pct, int min_count, float* h_m) {
    if (g == nullptr || g->magic != MAGIC || h_m == nullptr || gi < 0 || gi >= GRID || gj < 0 || gj >= GRID || pct < 1 || pct > 100)
        return SENTAI_RELIEF_E_ARG;
    const uint8_t* cell = g->hist[gi][gj];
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

const uint8_t* sentai_relief_hist(void) { return (g != nullptr && g->magic == MAGIC) ? &g->hist[0][0][0] : nullptr; }
void sentai_relief_set_clock(uint32_t (*now_us_fn)(void)) { g_clock = now_us_fn; }

int sentai_relief_get_stats(sentai_relief_stats_t* out) {
    if (g == nullptr || g->magic != MAGIC || out == nullptr) return SENTAI_RELIEF_E_ARG;
    *out = g->st;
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
