// sentai_geom.cc -- Native C++ Dual-Camera (cam0 nadir + cam1 -45 deg) Multi-Resolution
// Sparse 3D Voxel Perception Engine for SentAI 58eb (i.MX RT1176 M7 @ 800 MHz).
//
// Unified multi-resolution 3D map (zero heap malloc, fixed static BSS tables):
//   - Level 0 (Macro 2.0m 3D Voxels (gn, ge, gz)): buildings, facades, floating tree
//     canopies, arches/bridges [z0..z1], rooftops, and below-home terrain (z < 0).
//   - Level 1 (Micro 0.5m Landing Grid (gn05, ge05)): probabilistic obs vs flat votes,
//     [z0..z1] micro-boxes, and real surface elevation z_surf (pedestrians, kiosks,
//     bollards, benches, and verified-flat clear pavement).
//
// Fed simultaneously by BOTH cam0 (-90 nadir) and cam1 (-45 oblique) directly from
// sentai_prep_copy_cam_gray() with zero MicroPython pixel allocations (~3-8 ms/tick!).

#include <math.h>
#include <stdint.h>
#include <string.h>

extern "C" {
int sentai_prep_copy_cam_gray(int cam_id, uint8_t* dst, uint32_t* seq_out);
}

#include "sentai_geom.h"
// sqrt / fabs / floor / round as single FPU instructions instead of libm
// calls through SDRAM veneers (the build uses -fno-builtin).
#include "sentai_fastmath.h"

namespace {

constexpr int kW = 80;
constexpr int kH = 60;
constexpr int kPix = kW * kH;  // 4800

constexpr float kPi = 3.14159265f;
constexpr float kTwoPi = 6.28318530f;
constexpr float kC45 = 0.70710678f;

// cam1 (-45 deg) ray affine & inverse on 80x60 pure-Y.  Calibrated on the HIL rig while it rendered at
// FOV 90 deg (validated to 0.6 px there); EXP-s280 rescaled it by tan(57.5)/tan(44.95) = 1.5723 for the
// rig's current FOV 115 deg.  Rig-specific (about 6 % wider than the bare lens): re-fit before real flight.
constexpr float C1_A00 =   0.02893f;
constexpr float C1_A01 =   0.44620f;
constexpr float C1_B0  =   0.00332f;
constexpr float C1_A10 = -0.60183f;
constexpr float C1_A11 =   0.02236f;
constexpr float C1_B1  = -0.01764f;
constexpr float C1_I00 =   0.08306f;
constexpr float C1_I01 = -1.65755f;
constexpr float C1_I10 =   2.23566f;
constexpr float C1_I11 =   0.10747f;

// cam0 (-90 deg nadir) pinhole model on the 80x60 frame, from the ChArUco lens calibration
// (f = 570.7 px at 640x480 -> tan half-FOV 0.5607 along u, 0.4205 along v; -u = forward, -v = right).
// EXP-s280: the earlier "Step-1" fit (0.3566 / 0.2983) was made with the HIL rig rendering at
// FOV 90 deg; since the rig renders at 115 deg (the value that reproduces the real lens) the measured
// ground motion is 70 px per unit of (move / height) on both axes, i.e. 0.571 / 0.429.
constexpr float C0_F0 = -0.5607f;
constexpr float C0_F1 =  0.0f;
constexpr float C0_FB =  0.0f;
constexpr float C0_R0 =  0.0f;
constexpr float C0_R1 = -0.4205f;
constexpr float C0_RB =  0.0f;

// px (80x60 frame) of ground shift per rad of tilt change = 40 / 0.5607 = 30 / 0.4205
constexpr float C0_PX_RAD = 71.34f;

constexpr float C0_TX_F =  1.7835f;
constexpr float C0_TX_R =  0.0f;
constexpr float C0_TY_F =  0.0f;
constexpr float C0_TY_R =  2.3781f;

inline float clampf(float v, float lo, float hi) {
    if (isnan(v)) return lo;
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline float wrap_pi(float a) {
    if (!isfinite(a)) return 0.0f;
    return remainderf(a, kTwoPi);
}

inline int16_t floor_div_int(float v, float step) {
    return static_cast<int16_t>(sentai_floorf(v / step));
}

inline int16_t clamp_i16(int v, int lo, int hi) {
    return static_cast<int16_t>((v < lo) ? lo : ((v > hi) ? hi : v));
}

// 5x5 separable integer box high-pass on 80x60 pure-Y8 (~0.15 ms on M7 @ 800 MHz)
static int16_t s_hsum[kPix];

void highpass_80x60(const uint8_t* g, int8_t* out_hp) {
    for (int y = 0; y < kH; ++y) {
        const uint8_t* row = g + y * kW;
        int16_t* hrow = s_hsum + y * kW;
        int g0 = row[0], g1 = row[1], g2 = row[2];
        hrow[0] = static_cast<int16_t>(g0 + g0 + g0 + g1 + g2);
        hrow[1] = static_cast<int16_t>(g0 + g0 + g1 + g2 + row[3]);
        for (int x = 2; x < kW - 2; ++x) {
            hrow[x] = static_cast<int16_t>(row[x - 2] + row[x - 1] + row[x] + row[x + 1] + row[x + 2]);
        }
        int ge1 = row[kW - 1], ge2 = row[kW - 2];
        hrow[kW - 2] = static_cast<int16_t>(row[kW - 4] + row[kW - 3] + ge2 + ge1 + ge1);
        hrow[kW - 1] = static_cast<int16_t>(row[kW - 3] + ge2 + ge1 + ge1 + ge1);
    }
    memset(out_hp, 0, 2 * kW);
    memset(out_hp + (kH - 2) * kW, 0, 2 * kW);
    for (int y = 2; y < kH - 2; ++y) {
        const int16_t* r0 = s_hsum + (y - 2) * kW;
        const int16_t* r1 = s_hsum + (y - 1) * kW;
        const int16_t* r2 = s_hsum + y * kW;
        const int16_t* r3 = s_hsum + (y + 1) * kW;
        const int16_t* r4 = s_hsum + (y + 2) * kW;
        const uint8_t* grow = g + y * kW;
        int8_t* orow = out_hp + y * kW;
        for (int x = 0; x < kW; ++x) {
            int mean = (r0[x] + r1[x] + r2[x] + r3[x] + r4[x]) / 25;
            int v = static_cast<int>(grow[x]) - mean;
            if (v > 127) v = 127;
            else if (v < -127) v = -127;
            orow[x] = static_cast<int8_t>(v);
        }
    }
}

inline float bilin_80x60(const int8_t* hp, float fx, float fy) {
    int ix = static_cast<int>(fx);
    int iy = static_cast<int>(fy);
    if (ix < 0 || ix >= kW - 1 || iy < 0 || iy >= kH - 1) return 0.0f;
    float wx = fx - static_cast<float>(ix);
    float wy = fy - static_cast<float>(iy);
    int ib = iy * kW + ix;
    float omx = 1.0f - wx;
    float omy = 1.0f - wy;
    return (hp[ib] * omx + hp[ib + 1] * wx) * omy +
           (hp[ib + kW] * omx + hp[ib + kW + 1] * wx) * wy;
}

inline bool cam1_proj_rigid(float x1, float y1, float alt1,
                            float df, float dr, float dz,
                            float ct, float st, float dpitch, float droll,
                            float zc, float* x2_out, float* y2_out) {
    float un = (x1 - 40.0f) * 0.025f;
    float vn = (y1 - 30.0f) * 0.0333333f;
    float rx1 = C1_A00 * un + C1_A01 * vn + C1_B0;
    float ry1 = C1_A10 * un + C1_A11 * vn + C1_B1;
    if (zc <= 0.0f) {
        float denom = kC45 * (1.0f + ry1);
        if (denom < 0.08f) denom = 0.08f;
        zc = clampf(alt1 / denom, 4.0f, 80.0f);
    }
    float pf = zc * kC45 * (1.0f - ry1);
    float pr = zc * rx1;
    float pd = zc * kC45 * (1.0f + ry1);

    float qf = pf - df;
    float qr = pr - dr;
    float qd = pd + dz;

    float pf2 = qf * ct + qr * st;
    float pr2 = -qf * st + qr * ct;
    float pd2 = qd;

    if (dpitch != 0.0f || droll != 0.0f) {
        float pf3 = pf2 - dpitch * pd2;
        float pd3 = pd2 + dpitch * pf2 - droll * pr2;
        float pr3 = pr2 + droll * pd2;
        pf2 = pf3; pr2 = pr3; pd2 = pd3;
    }
    float zc2 = kC45 * (pf2 + pd2);
    if (zc2 < 0.5f) return false;
    float rx2 = pr2 / zc2;
    float ry2 = (kC45 * (pd2 - pf2)) / zc2;
    float dxr = rx2 - C1_B0;
    float dyr = ry2 - C1_B1;
    *x2_out = 40.0f + 40.0f * (C1_I00 * dxr + C1_I01 * dyr);
    *y2_out = 30.0f + 30.0f * (C1_I10 * dxr + C1_I11 * dyr);
    return true;
}

// =========================================================================
// Unified Multi-Resolution 3D Voxel Storage (Static BSS, Zero Malloc)
// =========================================================================

// Level 0: 2.0m Macro 3D Voxels (gn, ge, gz), supporting z in [-20m .. +60m]
constexpr int kNavCap = 2048;  // power of 2
struct NavVoxel {
    uint8_t used;
    uint8_t confirmed;
    uint16_t hits;
    int16_t gn;
    int16_t ge;
    int16_t gz;        // 2.0m vertical voxel index: z in [gz*2, (gz+1)*2]
    int32_t last_pid;  // -1 once confirmed across >=2 distinct pairs
};

// Track which (gn, ge) columns have newly confirmed Level-0 voxels to stream as boxes
constexpr int kNavColCap = 512;
struct NavColDirty {
    uint8_t used;
    uint8_t dirty;
    int16_t gn;
    int16_t ge;
};

// Level 1: 0.5m Micro Landing Grid (gn05, ge05), probabilistic obs vs flat + [z0..z1] + z_surf
// EXP-s287: robot-centric rolling window with direct modulo indexing (Usenko 2017, Nav2 rolling costmap):
// 128 x 128 cells of 0.5 m = 64 x 64 m, world-aligned.  A slot belongs to cell (gn, ge) only while the
// stored coordinates match AND the cell is inside the window around the last pose; everything else reads as
// "unknown", so data never aliases back in when the window moves.
constexpr int kLandWin = 128;                    // power of 2
constexpr int kLandCap = kLandWin * kLandWin;
constexpr int kLandHalf = kLandWin / 2;
constexpr uint16_t kLandStaleS = 10;             // not observed for longer: "stale" (STVL: 5-15 s for local maps)
struct LandCell {
    uint8_t used;
    uint8_t haz_sent;
    uint8_t flt_sent;
    uint8_t reserved;
    int16_t gn;
    int16_t ge;
    uint16_t obs_votes;
    uint16_t flat_votes;
    int16_t z0_dm;     // min obstacle height in decimeters (0.1m)
    int16_t z1_dm;     // max obstacle height in decimeters (0.1m)
    int16_t zsurf_dm;  // measured ground/surface elevation in decimeters (can be < 0!)
    uint16_t res_n;    // cam0 residual layer: number of pixel samples accumulated in this cell
    uint16_t seen_s;   // time of the last observation, seconds (mod 65536)
    uint32_t res_sum;  // cam0 residual layer: sum of normalised residuals (Q4: 16 = median of the pair)
};

// cam0 residual layer (EXP-s280 sections 7-9): a cell is classified from the mean normalised residual of
// all pixels that fell into it over many frame pairs.  Thresholds in Q4 (16 = the pair's median residual).
constexpr uint16_t kResMinN   = 24;    // samples needed before the residual decides the cell
#ifndef SENTAI_RES_MAXN
#define SENTAI_RES_MAXN 4000
#endif
constexpr uint16_t kResMaxN   = SENTAI_RES_MAXN;  // above this both sums are halved (bounded, favours recent pairs)
constexpr uint32_t kResHazQ4  = 30;    // mean >= this -> obstacle
constexpr uint32_t kResFlatQ4 = 22;    // mean <= this -> verified flat

static NavVoxel s_nav[kNavCap];
static NavColDirty s_nav_cols[kNavColCap];
static LandCell s_land[kLandCap];
static int16_t s_win_gn = 0, s_win_ge = 0;       // window centre = cell of the last pose
static uint16_t s_now_s = 0;                     // time of the current step, seconds

inline uint32_t land_slot(int16_t gn, int16_t ge) {
    return ((static_cast<uint32_t>(gn) & (kLandWin - 1)) << 7) | (static_cast<uint32_t>(ge) & (kLandWin - 1));
}
inline bool land_in_window(int gn, int ge) {
    const int dn = gn - s_win_gn, de = ge - s_win_ge;
    return dn >= -kLandHalf && dn < kLandHalf && de >= -kLandHalf && de < kLandHalf;
}
inline bool land_live(const LandCell& c) { return c.used && land_in_window(c.gn, c.ge); }
inline bool land_stale(const LandCell& c) { return static_cast<uint16_t>(s_now_s - c.seen_s) > kLandStaleS; }

static int32_t s_pair_id = 0;
static uint32_t s_pairs_c[2] = {0, 0};
static float s_vis_agl = -1.0f;
static float s_z_surf = 0.0f;

// Simultaneous cached keyframes for cam0 (nadir) & cam1 (-45 oblique)
struct CamKf {
    bool valid;
    uint32_t seq;
    uint32_t t_ms;
    float n, e, alt, yaw, pitch, roll;
    int8_t hp[kPix];
};
static CamKf s_kf[2];
static uint8_t s_tmp_gray[kPix];
static int8_t s_tmp_hp[kPix];

// Helix frame buffers in static SDRAM (36+36 frames = 346 KB -> covers full 360 deg x 3 turns with ZERO blind sector!)
constexpr int kMaxHx = 36;
struct HxFrame {
    float alt, yaw, lx, ly, pitch, roll;
    int8_t hp[kPix];
};
static HxFrame s_hx_t1[kMaxHx];
static HxFrame s_hx_t2[kMaxHx];
static int s_hx_n1 = 0;
static int s_hx_n2 = 0;

// Hash helpers
inline uint32_t hash3(int16_t a, int16_t b, int16_t c) {
    uint32_t h = static_cast<uint32_t>(static_cast<uint16_t>(a)) * 73856093u ^
                 static_cast<uint32_t>(static_cast<uint16_t>(b)) * 19349663u ^
                 static_cast<uint32_t>(static_cast<uint16_t>(c)) * 83492791u;
    return h;
}

inline uint32_t hash2(int16_t a, int16_t b) {
    uint32_t h = static_cast<uint32_t>(static_cast<uint16_t>(a)) * 73856093u ^
                 static_cast<uint32_t>(static_cast<uint16_t>(b)) * 19349663u;
    return h;
}

void mark_nav_col_dirty(int16_t gn, int16_t ge) {
    uint32_t idx = hash2(gn, ge) & (kNavColCap - 1);
    for (int p = 0; p < kNavColCap; ++p) {
        NavColDirty& c = s_nav_cols[(idx + p) & (kNavColCap - 1)];
        if (!c.used) {
            c.used = 1; c.dirty = 1; c.gn = gn; c.ge = ge;
            return;
        }
        if (c.gn == gn && c.ge == ge) {
            c.dirty = 1;
            return;
        }
    }
}

NavVoxel* nav_find(int16_t gn, int16_t ge, int16_t gz) {
    uint32_t idx = hash3(gn, ge, gz) & (kNavCap - 1);
    for (int p = 0; p < 64; ++p) {
        NavVoxel& v = s_nav[(idx + p) & (kNavCap - 1)];
        if (!v.used) return nullptr;
        if (v.gn == gn && v.ge == ge && v.gz == gz) return &v;
    }
    return nullptr;
}

// =========================================================================
// SOTA Sparse Bitmask Chunks (8x8x8 uint64_t) + Real-Time 3D Greedy Box Merging
//   - Macro chunks (res=2.0m -> 16x16x16m, cid 100..163): cls=2 buildings & canopies
//   - Micro chunks (res=0.5m ->  4x 4x 4m, cid 200..263): cls=1 peds/walls + cls=0 ground boxes
// =========================================================================
inline int16_t div_floor8(int16_t v) { return (v >= 0) ? (v >> 3) : static_cast<int16_t>(-(((-v) + 7) >> 3)); }
inline int mod8(int16_t v) { return static_cast<int>(v) - (static_cast<int>(div_floor8(v)) << 3); }

constexpr int kMacroChunkCap = 64;
constexpr int kMicroChunkCap = 64;

struct MacroChunk {
    uint8_t used;
    uint8_t dirty;
    uint8_t tx_cnt;
    int16_t cn, ce, cz;   // chunk coords in 8-voxel (16m) units
    uint32_t last_tx_ms;
    uint64_t occ[8];      // [lz] bit (ln*8 + le) -> 2.0m solid voxel
};

struct MicroChunk {
    uint8_t used;
    uint8_t dirty;
    uint8_t tx_cnt;
    int16_t cn, ce, cz;   // chunk coords in 8-voxel (4m) units
    int16_t zsurf_dm;     // mean ground surface elevation in dm (0.1m)
    uint32_t last_tx_ms;
    uint64_t occ[8];      // [lz] bit (ln*8 + le) -> 0.5m solid micro-voxel (cls=1)
    uint64_t gnd;         // bit (ln*8 + le) -> 0.5m verified-flat ground tile (cls=0)
};

static MacroChunk s_mchunks[kMacroChunkCap];
static MicroChunk s_uchunks[kMicroChunkCap];
static uint32_t   s_last_step_ms = 0;

MacroChunk* mchunk_get_or_create(int16_t cn, int16_t ce, int16_t cz) {
    uint32_t idx = hash3(cn, ce, cz) & (kMacroChunkCap - 1);
    for (int p = 0; p < kMacroChunkCap; ++p) {
        MacroChunk& c = s_mchunks[(idx + p) & (kMacroChunkCap - 1)];
        if (!c.used) {
            memset(&c, 0, sizeof(c));
            c.used = 1; c.cn = cn; c.ce = ce; c.cz = cz;
            return &c;
        }
        if (c.cn == cn && c.ce == ce && c.cz == cz) return &c;
    }
    return nullptr;
}

MicroChunk* uchunk_get_or_create(int16_t cn, int16_t ce, int16_t cz) {
    uint32_t idx = hash3(cn, ce, cz) & (kMicroChunkCap - 1);
    for (int p = 0; p < kMicroChunkCap; ++p) {
        MicroChunk& c = s_uchunks[(idx + p) & (kMicroChunkCap - 1)];
        if (!c.used) {
            memset(&c, 0, sizeof(c));
            c.used = 1; c.cn = cn; c.ce = ce; c.cz = cz;
            return &c;
        }
        if (c.cn == cn && c.ce == ce && c.cz == cz) return &c;
    }
    return nullptr;
}

void chunk_set_macro_voxel(int16_t gn, int16_t ge, int16_t gz) {
    int16_t cn = div_floor8(gn), ce = div_floor8(ge), cz = div_floor8(gz);
    MacroChunk* ch = mchunk_get_or_create(cn, ce, cz);
    if (!ch) return;
    int ln = mod8(gn), le = mod8(ge), lz = mod8(gz);
    uint64_t bit = 1ULL << (ln * 8 + le);
    if (!(ch->occ[lz] & bit)) {
        ch->occ[lz] |= bit;
        ch->dirty = 1;
    }
}

void chunk_clear_macro_voxel(int16_t gn, int16_t ge, int16_t gz) {
    int16_t cn = div_floor8(gn), ce = div_floor8(ge), cz = div_floor8(gz);
    uint32_t idx = hash3(cn, ce, cz) & (kMacroChunkCap - 1);
    for (int p = 0; p < kMacroChunkCap; ++p) {
        MacroChunk& ch = s_mchunks[(idx + p) & (kMacroChunkCap - 1)];
        if (!ch.used) return;
        if (ch.cn == cn && ch.ce == ce && ch.cz == cz) {
            int ln = mod8(gn), le = mod8(ge), lz = mod8(gz);
            uint64_t bit = 1ULL << (ln * 8 + le);
            if (ch.occ[lz] & bit) {
                ch.occ[lz] &= ~bit;
                ch.dirty = 1;
            }
            return;
        }
    }
}

// JPL Free-Space Carving: any macro voxel sitting right inside the drone's actual physical
// occupied envelope (r_xy <= 1.9m, |z - alt| <= 1.8m) is proven FREE AIR and carved out!
void carve_drone_free_space(float lx, float ly, float alt) {
    for (int i = 0; i < kNavCap; ++i) {
        NavVoxel& v = s_nav[i];
        if (!v.used || !v.confirmed) continue;
        float vx = v.gn * 2.0f + 1.0f;
        float vy = v.ge * 2.0f + 1.0f;
        float dx = vx - lx, dy = vy - ly;
        if (dx * dx + dy * dy > 3.61f) continue;  // 1.9m horizontal envelope
        float z0 = (v.gz == 1) ? 0.0f : static_cast<float>(v.gz * 2);
        float z1 = static_cast<float>((v.gz + 1) * 2);
        if (alt >= z0 - 1.2f && alt <= z1 + 1.2f) {
            v.confirmed = 0;
            v.hits = 0;
            v.last_pid = 0;
            mark_nav_col_dirty(v.gn, v.ge);
            chunk_clear_macro_voxel(v.gn, v.ge, v.gz);
        }
    }
}

int land_class_fwd(const LandCell& c);

void chunk_sync_micro_cell(const LandCell& c) {
    int16_t cn = div_floor8(c.gn), ce = div_floor8(c.ge);
    int ln = mod8(c.gn), le = mod8(c.ge);
    uint64_t bit = 1ULL << (ln * 8 + le);
    const int cls = land_class_fwd(c);
    bool haz = (cls == 1);
    bool flt = (cls == 2);
    if (!haz && !flt) return;

    int16_t zbase_dm = c.zsurf_dm;
    int16_t cz = 0;
    MicroChunk* ch = uchunk_get_or_create(cn, ce, cz);
    if (!ch) return;
    if (haz) {
        if (ch->gnd & bit) { ch->gnd &= ~bit; ch->dirty = 1; }
        int iz0 = (c.z0_dm < 30000) ? ((c.z0_dm - zbase_dm) / 5) : 0;
        int iz1 = (c.z1_dm > -30000) ? ((c.z1_dm - zbase_dm + 4) / 5) : 3;
        if (iz0 < 0) iz0 = 0;
        if (iz0 > 7) iz0 = 7;
        if (iz1 <= iz0) iz1 = iz0 + 1;
        if (iz1 > 8) iz1 = 8;
        bool changed = false;
        for (int iz = iz0; iz < iz1; ++iz) {
            if (!(ch->occ[iz] & bit)) { ch->occ[iz] |= bit; changed = true; }
        }
        if (changed) ch->dirty = 1;
    } else if (flt) {
        for (int iz = 0; iz < 8; ++iz) {            // a cell re-classified as ground loses its obstacle column
            if (ch->occ[iz] & bit) { ch->occ[iz] &= ~bit; ch->dirty = 1; }
        }
        if (!(ch->gnd & bit)) {
            ch->gnd |= bit;
            ch->zsurf_dm = zbase_dm;
            ch->dirty = 1;
        }
    }
}

// True 3D Octree Bottom-Up Cubic Merging on an 8x8x8 bitmask chunk (<25 us on Cortex-M7!):
//   - Fuses full 8x8x8 -> 4x4x4 -> 2x2x2 octants into true proportional CUBES (dx == dy == dz)
//     so dense walls/crowds/buildings grow seamlessly from small cubes into bigger cubes!
//   - Packs remaining 1x1x1 vertical stacks compactly over 57.6k radio (Web Console renders as stacked cubes!).
int octree_merge_8x8x8(const uint64_t occ_in[8], int16_t base_x_dm, int16_t base_y_dm, int16_t base_z_dm,
                       int16_t step_dm, uint8_t cls, sentai_geom_aabb_t* out, int max_out) {
    uint64_t rem[8];
    memcpy(rem, occ_in, sizeof(rem));
    int cnt = 0;

    // Level 3: full 8x8x8 cube
    bool all8 = true;
    for (int iz = 0; iz < 8; ++iz) if (rem[iz] != ~0ULL) { all8 = false; break; }
    if (all8 && cnt < max_out) {
        int16_t s = static_cast<int16_t>(8 * step_dm);
        int16_t z0 = base_z_dm, dz_dm = s;
        if (cls == 2 && z0 == 20) { z0 = 0; dz_dm = static_cast<int16_t>(dz_dm + 20); }
        out[cnt++] = {base_x_dm, base_y_dm, z0, s, s, dz_dm, cls};
        return cnt;
    }

    // Level 2: full 4x4x4 cubes
    for (int iz0 = 0; iz0 < 8 && cnt < max_out; iz0 += 4) {
        for (int in0 = 0; in0 < 8 && cnt < max_out; in0 += 4) {
            for (int ie0 = 0; ie0 < 8 && cnt < max_out; ie0 += 4) {
                uint64_t rmask = 0x0FULL << ie0;
                uint64_t rect = 0;
                for (int r = 0; r < 4; ++r) rect |= (rmask << ((in0 + r) * 8));
                bool ok = true;
                for (int z = 0; z < 4; ++z) if ((rem[iz0 + z] & rect) != rect) { ok = false; break; }
                if (ok) {
                    for (int z = 0; z < 4; ++z) rem[iz0 + z] &= ~rect;
                    int16_t s = static_cast<int16_t>(4 * step_dm);
                    int16_t z0 = static_cast<int16_t>(base_z_dm + iz0 * step_dm);
                    int16_t dz_dm = s;
                    if (cls == 2 && z0 == 20) { z0 = 0; dz_dm = static_cast<int16_t>(dz_dm + 20); }
                    out[cnt++] = {static_cast<int16_t>(base_x_dm + in0 * step_dm),
                                  static_cast<int16_t>(base_y_dm + ie0 * step_dm),
                                  z0, s, s, dz_dm, cls};
                }
            }
        }
    }

    // Level 1: full 2x2x2 cubes (0.5^3 -> 1.0^3 micro, 2.0^3 -> 4.0^3 macro!)
    for (int iz0 = 0; iz0 < 8 && cnt < max_out; iz0 += 2) {
        for (int in0 = 0; in0 < 8 && cnt < max_out; in0 += 2) {
            for (int ie0 = 0; ie0 < 8 && cnt < max_out; ie0 += 2) {
                uint64_t rmask = 0x03ULL << ie0;
                uint64_t rect = (rmask << (in0 * 8)) | (rmask << ((in0 + 1) * 8));
                if ((rem[iz0] & rect) == rect && (rem[iz0 + 1] & rect) == rect) {
                    rem[iz0] &= ~rect;
                    rem[iz0 + 1] &= ~rect;
                    int16_t s = static_cast<int16_t>(2 * step_dm);
                    int16_t z0 = static_cast<int16_t>(base_z_dm + iz0 * step_dm);
                    int16_t dz_dm = s;
                    if (cls == 2 && z0 == 20) { z0 = 0; dz_dm = static_cast<int16_t>(dz_dm + 20); }
                    out[cnt++] = {static_cast<int16_t>(base_x_dm + in0 * step_dm),
                                  static_cast<int16_t>(base_y_dm + ie0 * step_dm),
                                  z0, s, s, dz_dm, cls};
                }
            }
        }
    }

    // Level 0: remaining 1x1x1 cubes (compactly packed vertically per column for 57.6k radio;
    // Web Console automatically draws slender dx==dy<dz columns as clean stacked individual cubes!)
    for (int iz = 0; iz < 8 && cnt < max_out; ++iz) {
        while (rem[iz] && cnt < max_out) {
            int b = __builtin_ctzll(rem[iz]);
            uint64_t bit = 1ULL << b;
            int in0 = b >> 3;
            int ie0 = b & 7;
            int dz = 1;
            while (iz + dz < 8 && (rem[iz + dz] & bit)) dz++;
            for (int z = 0; z < dz; ++z) rem[iz + z] &= ~bit;
            int16_t z0 = static_cast<int16_t>(base_z_dm + iz * step_dm);
            int16_t dz_dm = static_cast<int16_t>(dz * step_dm);
            if (cls == 2 && z0 == 20) { z0 = 0; dz_dm = static_cast<int16_t>(dz_dm + 20); }
            out[cnt++] = {static_cast<int16_t>(base_x_dm + in0 * step_dm),
                          static_cast<int16_t>(base_y_dm + ie0 * step_dm),
                          z0, step_dm, step_dm, dz_dm, cls};
        }
    }
    return cnt;
}

// True 2D Quadtree Square Merging on verified ground layer (cls=0: square slabs 0.5 -> 1.0 -> 2.0 -> 4.0m!)
int quadtree_merge_gnd_8x8(uint64_t gnd_in, int16_t base_x_dm, int16_t base_y_dm, int16_t zsurf_dm,
                           int16_t step_dm, sentai_geom_aabb_t* out, int max_out) {
    uint64_t rem = gnd_in;
    int cnt = 0;
    if (rem == ~0ULL && cnt < max_out) {
        int16_t s = static_cast<int16_t>(8 * step_dm);
        out[cnt++] = {base_x_dm, base_y_dm, static_cast<int16_t>(zsurf_dm - 2), s, s, 2, 0};
        return cnt;
    }
    for (int sz = 4; sz >= 2 && rem && cnt < max_out; sz >>= 1) {
        uint64_t rmask0 = (1ULL << sz) - 1ULL;
        for (int in0 = 0; in0 < 8 && cnt < max_out; in0 += sz) {
            for (int ie0 = 0; ie0 < 8 && cnt < max_out; ie0 += sz) {
                uint64_t rect = 0;
                uint64_t rmask = rmask0 << ie0;
                for (int r = 0; r < sz; ++r) rect |= (rmask << ((in0 + r) * 8));
                if ((rem & rect) == rect) {
                    rem &= ~rect;
                    int16_t s = static_cast<int16_t>(sz * step_dm);
                    out[cnt++] = {static_cast<int16_t>(base_x_dm + in0 * step_dm),
                                  static_cast<int16_t>(base_y_dm + ie0 * step_dm),
                                  static_cast<int16_t>(zsurf_dm - 2), s, s, 2, 0};
                }
            }
        }
    }
    while (rem && cnt < max_out) {
        int b = __builtin_ctzll(rem);
        rem &= ~(1ULL << b);
        int in0 = b >> 3, ie0 = b & 7;
        out[cnt++] = {static_cast<int16_t>(base_x_dm + in0 * step_dm),
                      static_cast<int16_t>(base_y_dm + ie0 * step_dm),
                      static_cast<int16_t>(zsurf_dm - 2), step_dm, step_dm, 2, 0};
    }
    return cnt;
}


bool nav_fuse_voxel(int16_t gn, int16_t ge, int16_t gz, int32_t pid) {
    if (gz < -10 || gz > 30) return false;
    uint32_t idx = hash3(gn, ge, gz) & (kNavCap - 1);
    NavVoxel* slot = nullptr;
    for (int p = 0; p < 64; ++p) {
        NavVoxel& v = s_nav[(idx + p) & (kNavCap - 1)];
        if (!v.used) {
            v.used = 1;
            v.confirmed = 0;
            v.hits = 1;
            v.gn = gn; v.ge = ge; v.gz = gz;
            v.last_pid = pid;
            slot = &v;
            break;
        }
        if (v.gn == gn && v.ge == ge && v.gz == gz) {
            if (v.hits < 60000) v.hits++;
            if (v.last_pid != pid) v.last_pid = -1;
            slot = &v;
            break;
        }
    }
    if (!slot) return false;

    // Confirm across >=2 distinct pairs on:
    //   1) exact (gn, ge, gz), OR
    //   2) horizontal same-height (dz == 0) 3x3 neighbor from a different pair, OR
    //   3) same-column |dz| == 1 ONLY against an UNCONFIRMED raw neighbor (confirms the LOWER gz
    //      to absorb +-1 voxel Turn1->2 vs Turn2->3 Z-jitter on tall facades with ZERO upward staircase creep!).
    if (slot->last_pid != -1) {
        for (int dn = -1; dn <= 1 && slot->last_pid != -1; ++dn) {
            for (int de = -1; de <= 1; ++de) {
                if (dn == 0 && de == 0) continue;
                NavVoxel* nb = nav_find(gn + dn, ge + de, gz);
                if (nb && nb->hits > 0 && nb->last_pid != pid) {
                    slot->last_pid = -1;
                    break;
                }
            }
        }
    }
    if (slot->last_pid != -1 && gz >= 2) {
        NavVoxel* nb_up = nav_find(gn, ge, gz + 1);
        if (nb_up && !nb_up->confirmed && nb_up->hits > 0 && nb_up->last_pid != pid) {
            slot->last_pid = -1;
        } else {
            NavVoxel* nb_dn = nav_find(gn, ge, gz - 1);
            if (nb_dn && !nb_dn->confirmed && nb_dn->hits > 0 && nb_dn->last_pid != pid) {
                // Confirm the LOWER voxel (gz - 1) instead of climbing upward!
                nb_dn->last_pid = -1;
                nb_dn->confirmed = 1;
                mark_nav_col_dirty(gn, ge);
                chunk_set_macro_voxel(gn, ge, gz - 1);
                return true;
            }
        }
    }
    if (slot->last_pid == -1 && !slot->confirmed) {
        slot->confirmed = 1;
        mark_nav_col_dirty(gn, ge);
        chunk_set_macro_voxel(gn, ge, gz);
        return true;
    }
    return false;
}

LandCell* land_get_or_create(int16_t gn, int16_t ge) {
    if (!land_in_window(gn, ge)) return nullptr;
    LandCell& c = s_land[land_slot(gn, ge)];
    if (c.used && c.gn == gn && c.ge == ge) return &c;
    c.used = 1;                                   // free slot, or a cell that left the window: start over
    c.haz_sent = 0; c.flt_sent = 0; c.reserved = 0;
    c.gn = gn; c.ge = ge;
    c.obs_votes = 0; c.flat_votes = 0;
    c.z0_dm = 32000; c.z1_dm = -32000; c.zsurf_dm = 0;
    c.res_n = 0; c.res_sum = 0; c.seen_s = s_now_s;
    return &c;
}

LandCell* land_find(int16_t gn, int16_t ge) {
    if (!land_in_window(gn, ge)) return nullptr;
    LandCell& c = s_land[land_slot(gn, ge)];
    return (c.used && c.gn == gn && c.ge == ge) ? &c : nullptr;
}

inline void land_add_obs(int16_t gn, int16_t ge, float h_m, uint16_t weight, float z_surf_m) {
    LandCell* c = land_get_or_create(gn, ge);
    if (!c) return;
    if (c->obs_votes < 60000) c->obs_votes += weight;
    c->seen_s = s_now_s;
    int16_t z_hi = clamp_i16(static_cast<int>(sentai_roundf(h_m * 10.0f)), -200, 600);
    // Low obstacles from nadir/close-range default base near z_surf unless elevated canopy/overhang
    int16_t z_lo = clamp_i16(static_cast<int>(sentai_roundf((h_m > 3.2f ? (h_m - 1.5f) : z_surf_m) * 10.0f)), -200, 600);
    if (z_lo < c->z0_dm) c->z0_dm = z_lo;
    if (z_hi > c->z1_dm) c->z1_dm = z_hi;
    if (c->flat_votes == 0) {
        c->zsurf_dm = clamp_i16(static_cast<int>(sentai_roundf(z_surf_m * 10.0f)), -200, 600);
    }
    chunk_sync_micro_cell(*c);
}

inline void land_add_flat(int16_t gn, int16_t ge, float z_surf_m) {
    LandCell* c = land_get_or_create(gn, ge);
    if (!c) return;
    if (c->flat_votes < 60000) c->flat_votes++;
    c->seen_s = s_now_s;
    int16_t zs = clamp_i16(static_cast<int>(sentai_roundf(z_surf_m * 10.0f)), -200, 600);
    if (c->flat_votes == 1) c->zsurf_dm = zs;
    else c->zsurf_dm = static_cast<int16_t>((static_cast<int>(c->zsurf_dm) * 3 + zs) / 4);
    chunk_sync_micro_cell(*c);
}

// 0 = unknown, 1 = obstacle, 2 = verified flat.  The residual layer decides once it has enough samples,
// the vote counters (cam1, climb solver) decide otherwise.
inline int land_class(const LandCell& c) {
    if (!land_live(c)) return 0;
    if (c.res_n >= kResMinN) {
        const uint32_t mean_q4 = c.res_sum / c.res_n;
        if (mean_q4 >= kResHazQ4) return 1;
        if (mean_q4 <= kResFlatQ4) return 2;
        return 0;
    }
    if (c.obs_votes >= 2 && (static_cast<uint32_t>(c.obs_votes) * 2u >= c.flat_votes)) return 1;
    if (c.flat_votes >= 3 && c.obs_votes == 0) return 2;
    return 0;
}

int land_class_fwd(const LandCell& c) { return land_class(c); }

inline bool is_land_haz(const LandCell& c) { return land_class(c) == 1; }
inline bool is_land_flat(const LandCell& c) { return land_class(c) == 2; }

// =========================================================================
// Solver 1: Helix Soft-Yaw Visual Lock + True 3D Voxel Extraction (cam1)
// =========================================================================

float hx_eval_dyaw(const int8_t* hp1, const int8_t* hp2, float alt1,
                   float df, float dr, float dz, float dy_rad,
                   float dpitch, float droll, int step) {
    float ct = cosf(dy_rad), st = sinf(dy_rad);
    float zc_mid = clampf(alt1 / (1.5f * kC45), 14.0f, 42.0f);
    float s_diff = 0.0f, s_norm = 0.0f;
    int cnt = 0;
    for (int y = 10; y <= 50; y += step) {
        for (int x = 12; x <= 68; x += step) {
            float va = static_cast<float>(hp1[y * kW + x]);
            float xg, yg, xb, yb;
            if (!cam1_proj_rigid(x, y, alt1, df, dr, dz, ct, st, dpitch, droll, 0.0f, &xg, &yg)) continue;
            if (!cam1_proj_rigid(x, y, alt1, df, dr, dz, ct, st, dpitch, droll, zc_mid, &xb, &yb)) continue;
            if (xg < 3.0f || xg >= 76.0f || yg < 3.0f || yg >= 56.0f) continue;
            if (xb < 3.0f || xb >= 76.0f || yb < 3.0f || yb >= 56.0f) continue;
            float vg = bilin_80x60(hp2, xg, yg);
            float vb = bilin_80x60(hp2, xb, yb);
            float dg = sentai_fabsf(va - vg);
            float db = sentai_fabsf(va - vb);
            s_diff += (dg < db) ? dg : db;
            s_norm += sentai_fabsf(va) + 0.5f * (sentai_fabsf(vg) + sentai_fabsf(vb));
            cnt++;
        }
    }
    if (cnt < 35) return 99.0f;
    return s_diff / (s_norm + cnt * 2.0f);
}

struct Hit3D { float wn, we, he, pf; };
static Hit3D s_raw_hits[256];

int solve_helix_frame(int f2_idx, int* new_vox_out, float* dy_deg_out) {
    *new_vox_out = 0;
    *dy_deg_out = 0.0f;
    if (f2_idx < 0 || f2_idx >= s_hx_n2 || s_hx_n1 <= 0) return 0;
    const HxFrame& f2 = s_hx_t2[f2_idx];

    int cands[kMaxHx];
    int n_cands = 0;
    for (int k = 0; k < s_hx_n1; ++k) {
        float dz_k = f2.alt - s_hx_t1[k].alt;
        if (dz_k >= 3.2f && dz_k <= 11.8f && sentai_fabsf(wrap_pi(f2.yaw - s_hx_t1[k].yaw)) <= 0.22f) {
            cands[n_cands++] = k;
        }
    }
    if (n_cands == 0) return 0;

    float best_sc = 99.0f;
    int best_k = -1;
    float best_dy = 0.0f;
    for (int ci = 0; ci < n_cands; ++ci) {
        int k = cands[ci];
        const HxFrame& f1 = s_hx_t1[k];
        float dz = f2.alt - f1.alt;
        float dn = f2.lx - f1.lx, de = f2.ly - f1.ly;
        float cy1 = cosf(f1.yaw), sy1 = sinf(f1.yaw);
        float df = dn * cy1 + de * sy1;
        float dr = -dn * sy1 + de * cy1;
        float dp = f2.pitch - f1.pitch, drl = f2.roll - f1.roll;
        float dy_nom = wrap_pi(f2.yaw - f1.yaw);
        for (int deg = -6; deg <= 6; deg += 2) {
            float dy = dy_nom + deg * (kPi / 180.0f);
            float sc = hx_eval_dyaw(f1.hp, f2.hp, f1.alt, df, dr, dz, dy, dp, drl, 4);
            if (sc < best_sc) { best_sc = sc; best_k = k; best_dy = dy; }
        }
    }
    if (best_k < 0) return 0;

    const HxFrame& f1 = s_hx_t1[best_k];
    float dz = f2.alt - f1.alt;
    float dn = f2.lx - f1.lx, de = f2.ly - f1.ly;
    float cy = cosf(f1.yaw), sy = sinf(f1.yaw);
    float df = dn * cy + de * sy;
    float dr = -dn * sy + de * cy;
    float dp = f2.pitch - f1.pitch, drl = f2.roll - f1.roll;
    float c_dy = best_dy;
    best_sc = hx_eval_dyaw(f1.hp, f2.hp, f1.alt, df, dr, dz, c_dy, dp, drl, 3);
    const int fine_d[4] = {-2, -1, 1, 2};
    for (int i = 0; i < 4; ++i) {
        float dy = c_dy + fine_d[i] * (kPi / 180.0f);
        float sc = hx_eval_dyaw(f1.hp, f2.hp, f1.alt, df, dr, dz, dy, dp, drl, 3);
        if (sc < best_sc) { best_sc = sc; best_dy = dy; }
    }
    *dy_deg_out = best_dy * (180.0f / kPi);

    float ct = cosf(best_dy), st = sinf(best_dy);
    static const int8_t offs[9][2] = {
        {-2,-2},{0,-2},{2,-2},{-2,0},{0,0},{2,0},{-2,2},{0,2},{2,2}
    };
    float z_sc = (f1.alt <= 18.0f) ? 1.0f : clampf(f1.alt / 18.0f, 1.0f, 1.55f);
    static const float zcs_base[13] = {10.0f,12.5f,15.0f,18.0f,21.0f,24.5f,28.0f,32.0f,36.5f,41.5f,47.0f,53.0f,60.0f};
    float zcs[13];
    for (int zi = 0; zi < 13; ++zi) zcs[zi] = zcs_base[zi] * z_sc;

    int n_raw = 0;
    for (int y = 6; y <= 52; y += 3) {
        for (int x = 8; x <= 75; x += 3) {
            float tex = 0.0f;
            for (int o = 0; o < 9; ++o) tex += sentai_fabsf(static_cast<float>(f1.hp[(y + offs[o][1]) * kW + (x + offs[o][0])]));
            if (tex < 26.0f) continue;
            float xg = -100.0f, yg = -100.0f;
            bool gnd_ok = cam1_proj_rigid(x, y, f1.alt, df, dr, dz, ct, st, dp, drl, 0.0f, &xg, &yg) &&
                          (xg >= 3.0f && xg < 76.0f && yg >= 3.0f && yg < 56.0f);
            float sad_g = 1e9f;
            if (gnd_ok) {
                sad_g = 0.0f;
                for (int o = 0; o < 9; ++o) {
                    sad_g += sentai_fabsf(static_cast<float>(f1.hp[(y + offs[o][1]) * kW + (x + offs[o][0])]) -
                                   bilin_80x60(f2.hp, xg + offs[o][0], yg + offs[o][1]));
                }
                if (sad_g < 0.72f * (tex + 18.0f)) continue;
            }

            float b_sad = 1e9f;
            int b_k = -1;
            float b_xz = 0.0f, b_yz = 0.0f;
            float sads_k[13];
            for (int zi = 0; zi < 13; ++zi) {
                sads_k[zi] = 1e9f;
                float xz, yz;
                if (!cam1_proj_rigid(x, y, f1.alt, df, dr, dz, ct, st, dp, drl, zcs[zi], &xz, &yz)) continue;
                if (xz < 3.0f || xz >= 76.0f || yz < 3.0f || yz >= 56.0f) continue;
                float sc = 0.0f;
                for (int o = 0; o < 9; ++o) {
                    sc += sentai_fabsf(static_cast<float>(f1.hp[(y + offs[o][1]) * kW + (x + offs[o][0])]) -
                                bilin_80x60(f2.hp, xz + offs[o][0], yz + offs[o][1]));
                }
                sads_k[zi] = sc;
                if (sc < b_sad) { b_sad = sc; b_k = zi; b_xz = xz; b_yz = yz; }
            }
            if (b_k < 0) continue;
            if (gnd_ok) {
                // Require genuine parallax separation from ground plane to stop low-object Z-overestimation!
                float dpix_g = sentai_sqrtf((b_xz - xg) * (b_xz - xg) + (b_yz - yg) * (b_yz - yg));
                if (dpix_g < 2.4f) continue;
                float drop = (sad_g - b_sad) / (sad_g + 1.0f);
                if (drop < 0.40f || (b_sad / (tex + 18.0f)) > 0.54f) continue;
            } else {
                // Above ground-horizon (tall building facade in upper FOV): require crisp match & strong uniqueness
                if ((b_sad / (tex + 18.0f)) > 0.48f) continue;
            }
            float s2 = 1e9f;
            for (int zi = 0; zi < 13; ++zi) {
                if (abs(zi - b_k) >= 3 && sads_k[zi] < s2) s2 = sads_k[zi];
            }
            float uniq_thr = gnd_ok ? 0.11f : 0.14f;
            if (s2 < 1e8f && ((s2 - b_sad) / (s2 + 1.0f)) < uniq_thr) continue;

            float zc = zcs[b_k];
            float un = (x - 40.0f) * 0.025f;
            float vn = (y - 30.0f) * 0.0333333f;
            float rx = C1_A00 * un + C1_A01 * vn + C1_B0;
            float ry = C1_A10 * un + C1_A11 * vn + C1_B1;
            float pf = zc * kC45 * (1.0f - ry);
            float pr = zc * rx;
            float pd = zc * kC45 * (1.0f + ry);
            float he = f1.alt - pd;
            if (he < 2.4f || he > 34.0f || pf < 7.5f || pf > 56.0f) continue;
            // Reject close-range ceiling phantoms above/near drone altitude in open plaza
            if (pf < 18.0f && he > f1.alt - 3.5f) continue;
            // Close-range plaza hits (pf < 19m) over ground-visible rays need stronger ground-parallax
            // separation so 1.8m pedestrians/umbrellas aren't lifted to z=6..10m floating boxes!
            if (gnd_ok && pf < 19.0f) {
                float dpix_g2 = sentai_sqrtf((b_xz - xg) * (b_xz - xg) + (b_yz - yg) * (b_yz - yg));
                if (dpix_g2 < 3.1f) continue;
            }
            float wn = f1.lx + pf * cy - pr * sy;
            float we = f1.ly + pf * sy + pr * cy;
            // Never place a macro obstacle inside the drone's own immediate horizontal safety bubble (r < 2.8m)
            float ddn0 = wn - f1.lx, dde0 = we - f1.ly;
            if (ddn0 * ddn0 + dde0 * dde0 < 7.84f) continue;
            if (n_raw < 256) {
                s_raw_hits[n_raw++] = {wn, we, he, pf};
            }
        }
    }

    // Spatial cluster filter + insert TRUE 3D voxels (gn, ge, gz)!
    int32_t pid = ++s_pair_id;
    int new_v = 0;
    for (int i = 0; i < n_raw; ++i) {
        bool ok = false;
        for (int j = 0; j < n_raw; ++j) {
            if (i == j) continue;
            float ddn = s_raw_hits[i].wn - s_raw_hits[j].wn;
            float dde = s_raw_hits[i].we - s_raw_hits[j].we;
            if (ddn * ddn + dde * dde < 11.0f && sentai_fabsf(s_raw_hits[i].he - s_raw_hits[j].he) < 2.6f) {
                ok = true; break;
            }
        }
        if (!ok) continue;
        int16_t gn = floor_div_int(s_raw_hits[i].wn, 2.0f);
        int16_t ge = floor_div_int(s_raw_hits[i].we, 2.0f);
        int16_t gz = floor_div_int(s_raw_hits[i].he, 2.0f);
        if (nav_fuse_voxel(gn, ge, gz, pid)) new_v++;
    }
    *new_vox_out = new_v;
    return n_raw;
}

// =========================================================================
// Solver 2: cam1 (-45 deg) Forward + Close-Range 3D Voxel Extractor
// Contributes to BOTH Level 0 (2.0m buildings/canopies/arches) AND
// Level 1 (0.5m close-range kiosks/pedestrians/furniture at low altitude!)
// =========================================================================

// Surface elevation tracker (supports rooftops z>0 AND sunken rivers/quays z<0!)
// Temporal 2-frame consensus prevents single-frame low-alt pixel quantization glitches!
static float s_z_surf_cand = 0.0f;
static int s_z_surf_cnt = 0;

int solve_cam1_step(const int8_t* hpA, const int8_t* hpB,
                    float altA, float yawA, float lxA, float lyA,
                    float lxB, float lyB,
                    float df, float dr, float dz, float dyaw, float dpitch, float droll,
                    int32_t pid) {
    // Allow EITHER horizontal motion (bh >= 0.65m, |dz| <= 0.85*bh) OR clean vertical takeoff climb (dz >= +1.25m)!
    float bh = sentai_sqrtf(df * df + dr * dr);
    bool vclimb = (dz >= 1.25f && altA >= 2.8f && altA <= 13.5f &&
                   sentai_fabsf(dpitch) <= 0.06f && sentai_fabsf(droll) <= 0.06f && sentai_fabsf(dyaw) <= 0.07f);
    if (!vclimb && (bh < 0.65f || sentai_fabsf(dz) > 0.85f * bh)) return 0;
    float ct = cosf(dyaw), st = sinf(dyaw);
    float cy = cosf(yawA), sy = sinf(yawA);
    static const int8_t offs[9][2] = {
        {-2,-2},{0,-2},{2,-2},{-2,0},{0,0},{2,0},{-2,2},{0,2},{2,2}
    };
    const bool low_alt = (altA <= 14.5f);
    static const float zcs_hi[10] = {5.5f,7.5f,9.5f,12.0f,15.0f,19.0f,23.5f,29.0f,35.5f,43.0f};
    static const float zcs_lo[10] = {3.2f,4.4f,5.6f,7.0f,8.6f,10.5f,12.8f,15.5f,18.8f,22.5f};
    const float* zcs = low_alt ? zcs_lo : zcs_hi;

    int n_raw = 0;
    int stride = low_alt ? 3 : 4;
    for (int y = 8; y <= 52; y += stride) {
        for (int x = 10; x <= 70; x += stride) {
            float tex = 0.0f;
            for (int o = 0; o < 9; ++o) tex += sentai_fabsf(static_cast<float>(hpA[(y + offs[o][1]) * kW + (x + offs[o][0])]));
            if (tex < (low_alt ? 26.0f : 30.0f)) continue;

            float xg = -100.0f, yg = -100.0f;
            bool gnd_ok = cam1_proj_rigid(x, y, altA, df, dr, dz, ct, st, dpitch, droll, 0.0f, &xg, &yg) &&
                          (xg >= 3.0f && xg < 76.0f && yg >= 3.0f && yg < 56.0f);
            float sad_g = 1e9f;
            if (gnd_ok) {
                sad_g = 0.0f;
                for (int o = 0; o < 9; ++o) {
                    sad_g += sentai_fabsf(static_cast<float>(hpA[(y + offs[o][1]) * kW + (x + offs[o][0])]) -
                                   bilin_80x60(hpB, xg + offs[o][0], yg + offs[o][1]));
                }
                if (sad_g < 0.72f * (tex + 18.0f)) continue;
            }

            float b_sad = 1e9f;
            int b_k = -1;
            float b_xz = 0.0f, b_yz = 0.0f;
            float sads_k[10];
            for (int zi = 0; zi < 10; ++zi) {
                sads_k[zi] = 1e9f;
                float xz, yz;
                if (!cam1_proj_rigid(x, y, altA, df, dr, dz, ct, st, dpitch, droll, zcs[zi], &xz, &yz)) continue;
                if (xz < 3.0f || xz >= 76.0f || yz < 3.0f || yz >= 56.0f) continue;
                float sc = 0.0f;
                for (int o = 0; o < 9; ++o) {
                    sc += sentai_fabsf(static_cast<float>(hpA[(y + offs[o][1]) * kW + (x + offs[o][0])]) -
                                bilin_80x60(hpB, xz + offs[o][0], yz + offs[o][1]));
                }
                sads_k[zi] = sc;
                if (sc < b_sad) { b_sad = sc; b_k = zi; b_xz = xz; b_yz = yz; }
            }
            if (b_k < 0) continue;
            if (gnd_ok) {
                float dpix_g = sentai_sqrtf((b_xz - xg) * (b_xz - xg) + (b_yz - yg) * (b_yz - yg));
                if (dpix_g < 1.8f) continue;
                float drop = (sad_g - b_sad) / (sad_g + 1.0f);
                if (drop < 0.34f || (b_sad / (tex + 18.0f)) > 0.58f) continue;
            } else {
                if ((b_sad / (tex + 18.0f)) > 0.48f) continue;
            }
            float s2 = 1e9f;
            for (int zi = 0; zi < 10; ++zi) {
                if (abs(zi - b_k) >= 2 && sads_k[zi] < s2) s2 = sads_k[zi];
            }
            if (s2 < 1e8f && ((s2 - b_sad) / (s2 + 1.0f)) < (gnd_ok ? 0.08f : 0.13f)) continue;

            float zc = zcs[b_k];
            float un = (x - 40.0f) * 0.025f;
            float vn = (y - 30.0f) * 0.0333333f;
            float rx = C1_A00 * un + C1_A01 * vn + C1_B0;
            float ry = C1_A10 * un + C1_A11 * vn + C1_B1;
            float pf = zc * kC45 * (1.0f - ry);
            float pr = zc * rx;
            float pd = zc * kC45 * (1.0f + ry);
            float he = altA - pd;
            float min_h = low_alt ? 0.7f : 2.2f;
            float min_pf = low_alt ? 2.5f : 4.5f;
            if (he < min_h || he > 34.0f || pf < min_pf || pf > 38.0f) continue;
            if (zc < 9.5f && he > altA - 2.2f) continue;
            if (n_raw < 256) {
                s_raw_hits[n_raw++] = {lxA + pf * cy - pr * sy, lyA + pf * sy + pr * cy, he, pf};
            }
        }
    }

    int clustered = 0;
    float max_r2 = low_alt ? 2.25f : 12.25f;
    for (int i = 0; i < n_raw; ++i) {
        const Hit3D& h = s_raw_hits[i];
        float ddn_d = h.wn - lxB, dde_d = h.we - lyB;
        if (ddn_d * ddn_d + dde_d * dde_d < (low_alt ? 2.56f : 12.25f)) continue;
        bool ok = false;
        for (int j = 0; j < n_raw; ++j) {
            if (i == j) continue;
            float ddn = h.wn - s_raw_hits[j].wn, dde = h.we - s_raw_hits[j].we;
            if (ddn * ddn + dde * dde < max_r2 && sentai_fabsf(h.he - s_raw_hits[j].he) < 3.0f) {
                ok = true; break;
            }
        }
        if (!ok) continue;
        clustered++;
        if (h.he >= 2.4f) {
            int16_t gn = floor_div_int(h.wn, 2.0f);
            int16_t ge = floor_div_int(h.we, 2.0f);
            int16_t gz = floor_div_int(h.he, 2.0f);
            nav_fuse_voxel(gn, ge, gz, pid);
        }
        if (low_alt && h.he >= 0.7f && h.he <= 3.8f && h.pf <= 15.0f) {
            int16_t gn05 = floor_div_int(h.wn, 0.5f);
            int16_t ge05 = floor_div_int(h.we, 0.5f);
            land_add_obs(gn05, ge05, h.he, 2, s_z_surf);
        }
    }
    return clustered;
}

// =========================================================================
// Solver 3: cam0 (-90 deg nadir) Ground/River z_surf + Rooftop + 0.5m Micro Landing Grid
// =========================================================================

int solve_cam0_step(const int8_t* hpA, const int8_t* hpB,
                    float alt_m, float yawA, float kf_n, float kf_e,
                    float df, float dr, float dpitch, float droll,
                    int32_t pid) {
    if (alt_m < 4.0f) return 0;
    if (sentai_fabsf(dpitch) > 0.08f || sentai_fabsf(droll) > 0.08f) return 0;

    float tx = ((C0_TX_F * df + C0_TX_R * dr) / alt_m) * 40.0f;
    float ty = ((C0_TY_F * df + C0_TY_R * dr) / alt_m) * 30.0f;
    float tnorm = sentai_sqrtf(tx * tx + ty * ty);
    if (tnorm < 2.2f || tnorm > 32.0f) return 0;

    // Tilt between the two frames moves the whole ground image without any parallax: +C0_PX_RAD px along u
    // per rad of pitch change, -C0_PX_RAD px along v per rad of roll change (EXP-s280 dense fit: +92 / -95
    // with pose lag removed, geometry 71.3).  It shifts where the ground is searched, never the baseline.
    const float ax = C0_PX_RAD * dpitch;
    const float ay = -C0_PX_RAD * droll;

    // 1. Dominant surface shift (gx, gy) — searches wide at high alt (rooftops/rivers) or +-6px locally at low alt!
    int gx = static_cast<int>(sentai_roundf(tx + ax));
    int gy = static_cast<int>(sentai_roundf(ty + ay));
    float best_sc = 1e9f;
    const bool low_alt = (alt_m <= 14.5f);

    if (low_alt) {
        const int steps[2] = {2, 1};
        const int rads[2]  = {6, 1};
        for (int pass = 0; pass < 2; ++pass) {
            int bcx = gx, bcy = gy;
            for (int dy = bcy - rads[pass]; dy <= bcy + rads[pass]; dy += steps[pass]) {
                int y_lo = (8 + dy >= 6) ? 8 : (6 - dy);
                int y_hi = (52 + dy <= 54) ? 52 : (54 - dy);
                if (y_hi - y_lo < 12) continue;
                for (int dx = bcx - rads[pass]; dx <= bcx + rads[pass]; dx += steps[pass]) {
                    int x_lo = (10 + dx >= 8) ? 10 : (8 - dx);
                    int x_hi = (70 + dx <= 72) ? 70 : (72 - dx);
                    if (x_hi - x_lo < 16) continue;
                    int s_diff = 0, s_tex = 0, cnt = 0;
                    for (int y = y_lo; y < y_hi; y += 2) {
                        const int8_t* ra = hpA + y * kW;
                        const int8_t* rb = hpB + (y + dy) * kW + dx;
                        for (int x = x_lo; x < x_hi; x += 2) {
                            int va = ra[x], vb = rb[x];
                            int aa = (va >= 0) ? va : -va;
                            int ab = (vb >= 0) ? vb : -vb;
                            if (aa + ab < 6) continue;
                            int d = va - vb;
                            s_diff += (d >= 0) ? d : -d;
                            s_tex += aa + ab;
                            cnt++;
                        }
                    }
                    if (cnt < 18) continue;
                    float sc = static_cast<float>(s_diff) / static_cast<float>(s_tex + cnt * 4);
                    if (sc < best_sc) { best_sc = sc; gx = dx; gy = dy; }
                }
            }
        }
    } else {
        // High-altitude dominant plane search (catches BOTH tall rooftops z_surf > +2.5m AND sunken rivers/quays z_surf < -1.5m!)
        int best_s = 1000000000;
        for (int dy = -16; dy <= 16; dy += 2) {
            for (int dx = -20; dx <= 20; dx += 2) {
                int s = 0;
                for (int y = 22; y < 40; y += 2) {
                    const int8_t* ra = hpA + y * kW;
                    const int8_t* rb = hpB + (y + dy) * kW + dx;
                    for (int x = 26; x < 54; x += 2) {
                        int d = ra[x] - rb[x];
                        s += (d >= 0) ? d : -d;
                    }
                }
                if (s < best_s) { best_s = s; gx = dx; gy = dy; }
            }
        }
        int cx0 = gx, cy0 = gy;
        for (int dy = cy0 - 2; dy <= cy0 + 2; ++dy) {
            if (dy < -18 || dy > 18) continue;
            for (int dx = cx0 - 2; dx <= cx0 + 2; ++dx) {
                if (dx < -22 || dx > 22) continue;
                int s = 0;
                for (int y = 22; y < 40; y += 2) {
                    const int8_t* ra = hpA + y * kW;
                    const int8_t* rb = hpB + (y + dy) * kW + dx;
                    for (int x = 26; x < 54; x += 2) {
                        int d = ra[x] - rb[x];
                        s += (d >= 0) ? d : -d;
                    }
                }
                if (s < best_s) { best_s = s; gx = dx; gy = dy; }
            }
        }
        best_sc = 0.5f;
    }

    if (best_sc > 0.88f) return 0;

    float cy = cosf(yawA), sy = sinf(yawA);
    // Ground motion due to translation only (tilt part removed) -> comparable with the baseline (tx, ty).
    const float gtx = static_cast<float>(gx) - ax, gty = static_cast<float>(gy) - ay;
    float gnorm = sentai_sqrtf(gtx * gtx + gty * gty);
    float align = (gnorm > 0.5f && tnorm > 0.5f) ? ((gtx * tx + gty * ty) / (gnorm * tnorm)) : 0.0f;

    // 2. Measure real surface elevation z_surf directly under drone (rooftops z>0 & sunken rivers/quays z<0)
    // At low altitude (<= 12.5m), small pitch/roll residuals bias tnorm/gnorm by ~20-30%,
    // so lock z_surf=0.0m unless 3 consecutive high-confidence frames agree cleanly on a real >2.8m step!
    float z_surf = s_z_surf;
    if (low_alt) {
        if (align >= 0.94f && gnorm >= 5.0f && tnorm >= 7.0f && best_sc < 0.45f &&
            (gnorm < 0.65f * tnorm || gnorm > 1.45f * tnorm)) {
            float z_dom = clampf(alt_m * (tnorm / gnorm), 1.8f, alt_m + 14.0f);
            float z_est = alt_m - z_dom;
            if (sentai_fabsf(z_est) >= 2.8f) {
                if (s_z_surf_cnt > 0 && sentai_fabsf(z_est - s_z_surf_cand) < 1.5f) {
                    s_z_surf_cnt++;
                    s_z_surf_cand = 0.5f * (z_est + s_z_surf_cand);
                    if (s_z_surf_cnt >= 3) z_surf = s_z_surf_cand;
                } else {
                    s_z_surf_cand = z_est;
                    s_z_surf_cnt = 1;
                }
            } else {
                s_z_surf_cnt = 0; s_z_surf_cand = 0.0f; z_surf = 0.0f;
            }
        } else {
            s_z_surf_cnt = 0; s_z_surf_cand = 0.0f; z_surf = 0.0f;
        }
    } else if (align >= 0.92f && gnorm >= 4.0f && tnorm >= 6.0f && best_sc < 0.52f) {
        float z_dom = clampf(alt_m * (tnorm / gnorm), 1.8f, alt_m + 14.0f);
        float z_est = alt_m - z_dom;
        if (sentai_fabsf(z_est) < 2.0f) {
            s_z_surf_cand = 0.0f; s_z_surf_cnt = 0; z_surf = 0.0f;
        } else if (s_z_surf_cnt > 0 && sentai_fabsf(z_est - s_z_surf_cand) < 2.0f) {
            z_surf = 0.5f * (z_est + s_z_surf_cand);
            s_z_surf_cand = z_surf;
            if (s_z_surf_cnt < 10) s_z_surf_cnt++;
        } else {
            s_z_surf_cand = z_est; s_z_surf_cnt = 1;
        }
    }
    s_z_surf = z_surf;
    s_vis_agl = clampf(alt_m - z_surf, 1.5f, 65.0f);

    // Tall rooftop overflight (> 2.5m above takeoff): emit Level-0 2.0m roof voxels at exact gz!
    if (!low_alt && z_surf >= 2.5f && gnorm >= 1.42f * tnorm) {
        float z_dom = clampf(alt_m - z_surf, 1.8f, alt_m - 2.0f);
        static const int8_t offs9[9][2] = {{-2,-2},{0,-2},{2,-2},{-2,0},{0,0},{2,0},{-2,2},{0,2},{2,2}};
        int n_roof = 0;
        int16_t gz = floor_div_int(z_surf, 2.0f);
        for (int y = 12; y < 48; y += 6) {
            for (int x = 14; x < 66; x += 6) {
                int xb = x + gx, yb = y + gy;
                if (xb < 3 || xb >= 76 || yb < 3 || yb >= 56) continue;
                int tex = 0, sad = 0;
                for (int o = 0; o < 9; ++o) {
                    int va = hpA[(y + offs9[o][1]) * kW + (x + offs9[o][0])];
                    int vb = hpB[(yb + offs9[o][1]) * kW + (xb + offs9[o][0])];
                    tex += (va >= 0) ? va : -va;
                    int d = va - vb; sad += (d >= 0) ? d : -d;
                }
                if (tex < 30 || sad > 0.58f * (tex + 18)) continue;
                float un = (x - 40.0f) * 0.025f, vn = (y - 30.0f) * 0.0333333f;
                float d_fwd = (C0_F0 * un + C0_F1 * vn + C0_FB) * z_dom;
                float d_rgt = (C0_R0 * un + C0_R1 * vn + C0_RB) * z_dom;
                float on = kf_n + d_fwd * cy - d_rgt * sy;
                float oe = kf_e + d_fwd * sy + d_rgt * cy;
                nav_fuse_voxel(floor_div_int(on, 2.0f), floor_div_int(oe, 2.0f), gz, pid);
                n_roof++;
            }
        }
        return n_roof;
    }

    // 3. Low-altitude (4.0..11.8m): Compact 5-tap 3x3 patch -> Level 1 0.5m Probabilistic Landing Grid!
    // Replaced by the residual layer (Solver 4): the patch matcher scored at chance level in EXP-s280.
    if (low_alt) return 0;
    if (low_alt && tnorm >= 3.5f) {
        static const float hc_list[6] = {0.7f, 1.1f, 1.5f, 1.9f, 2.5f, 3.2f};
        float stx[6], sty[6], hcs[6];
        int nhc = 0;
        float z_gnd = clampf(alt_m - z_surf, 2.5f, 22.0f);
        for (int i = 0; i < 6; ++i) {
            if (hc_list[i] >= z_gnd - 1.5f) break;
            float al = hc_list[i] / (z_gnd - hc_list[i]);
            if (al * tnorm >= 1.2f && al * tnorm <= 22.0f) {
                hcs[nhc] = hc_list[i];
                stx[nhc] = al * tx;
                sty[nhc] = al * ty;
                nhc++;
            }
        }
        static const int8_t offs5[5][2] = {{0,-1},{-1,0},{0,0},{1,0},{0,1}};
        static const int8_t gjit[5][2]  = {{0,0},{-1,0},{1,0},{0,-1},{0,1}};
        struct RawL { float wn, we, h; uint8_t kind; };
        static RawL raw_l[256];
        int n_raw = 0;

        for (int y = 6; y < 54; y += 2) {
            float vn = (y - 30.0f) * 0.0333333f;
            float vn2 = vn * vn;
            for (int x = 8; x < 72; x += 2) {
                int xb0 = x + gx, yb0 = y + gy;
                if (xb0 < 4 || xb0 >= 76 || yb0 < 4 || yb0 >= 56) continue;
                float un = (x - 40.0f) * 0.025f;
                if (un * un + vn2 > 0.92f) continue;

                int tex = 0;
                for (int o = 0; o < 5; ++o) {
                    int v = hpA[(y + offs5[o][1]) * kW + (x + offs5[o][0])];
                    tex += (v >= 0) ? v : -v;
                }
                float thr_flat = 0.70f * static_cast<float>(tex + 10);
                int sad_g = 1000000;
                for (int j = 0; j < 5; ++j) {
                    int s = 0, xbj = xb0 + gjit[j][0], ybj = yb0 + gjit[j][1];
                    for (int o = 0; o < 5; ++o) {
                        int d = hpA[(y + offs5[o][1]) * kW + (x + offs5[o][0])] -
                                hpB[(ybj + offs5[o][1]) * kW + (xbj + offs5[o][0])];
                        s += (d >= 0) ? d : -d;
                    }
                    if (s < sad_g) sad_g = s;
                    if (sad_g < thr_flat) break;
                }
                if (sad_g < thr_flat) {
                    if (un * un + vn2 <= 0.84f && sad_g < 0.56f * static_cast<float>(tex + 12)) {
                        float d_fwd = (C0_F0 * un + C0_F1 * vn + C0_FB) * z_gnd;
                        float d_rgt = (C0_R0 * un + C0_R1 * vn + C0_RB) * z_gnd;
                        float wn = kf_n + d_fwd * cy - d_rgt * sy;
                        float we = kf_e + d_fwd * sy + d_rgt * cy;
                        land_add_flat(floor_div_int(wn, 0.5f), floor_div_int(we, 0.5f), z_surf);
                    }
                    continue;
                }
                if (tex < 16) continue;

                float best_sad = static_cast<float>(sad_g);
                float best_h = 0.0f;
                for (int hi = 0; hi < nhc; ++hi) {
                    float fx_c = xb0 + stx[hi], fy_c = yb0 + sty[hi];
                    if (fx_c < 2.0f || fx_c >= 77.0f || fy_c < 2.0f || fy_c >= 57.0f) break;
                    int ix = static_cast<int>(fx_c), iy = static_cast<int>(fy_c);
                    float wx = fx_c - ix, wy = fy_c - iy;
                    float omx = 1.0f - wx, omy = 1.0f - wy;
                    float w00 = omx * omy, w10 = wx * omy, w01 = omx * wy, w11 = wx * wy;
                    float sc = 0.0f;
                    for (int o = 0; o < 5; ++o) {
                        float va = static_cast<float>(hpA[(y + offs5[o][1]) * kW + (x + offs5[o][0])]);
                        int ib = (iy + offs5[o][1]) * kW + (ix + offs5[o][0]);
                        float vb = hpB[ib] * w00 + hpB[ib + 1] * w10 + hpB[ib + kW] * w01 + hpB[ib + kW + 1] * w11;
                        sc += sentai_fabsf(va - vb);
                    }
                    if (sc < best_sad) { best_sad = sc; best_h = hcs[hi]; }
                }
                float drop = (sad_g - best_sad) / (sad_g + 1.0f);
                uint8_t kind = 0;
                float h_use = 1.6f;
                if (best_h >= 0.7f && drop >= 0.34f && best_sad <= 0.60f * (tex + 10.0f)) {
                    kind = 1; h_use = best_h;
                } else if (tex >= 42 && sad_g >= 1.02f * (tex + 12.0f)) {
                    kind = 2; h_use = 1.6f;
                }
                if (kind > 0 && n_raw < 256) {
                    float z_obs = (z_gnd - h_use > 2.0f) ? (z_gnd - h_use) : 2.0f;
                    float d_fwd = (C0_F0 * un + C0_F1 * vn + C0_FB) * z_obs;
                    float d_rgt = (C0_R0 * un + C0_R1 * vn + C0_RB) * z_obs;
                    raw_l[n_raw++] = {kf_n + d_fwd * cy - d_rgt * sy, kf_e + d_fwd * sy + d_rgt * cy, z_surf + h_use, kind};
                }
            }
        }
        int kept = 0;
        for (int i = 0; i < n_raw; ++i) {
            bool ok = false;
            for (int j = 0; j < n_raw; ++j) {
                if (i == j) continue;
                float ddn = raw_l[i].wn - raw_l[j].wn, dde = raw_l[i].we - raw_l[j].we;
                if (ddn * ddn + dde * dde < 0.45f) { ok = true; break; }
            }
            if (!ok) continue;
            land_add_obs(floor_div_int(raw_l[i].wn, 0.5f), floor_div_int(raw_l[i].we, 0.5f),
                         raw_l[i].h, (raw_l[i].kind == 1) ? 2 : 1, z_surf);
            kept++;
        }
        return kept;
    }

    // 4. High-altitude open-ground epipolar nadir sweep -> Level 0 (2.0m 3D voxels)
    float err_gt = sentai_sqrtf((gtx - tx) * (gtx - tx) + (gty - ty) * (gty - ty));
    if (err_gt > 6.5f) return 0;
    float h_max = (alt_m - 2.0f < 26.0f) ? (alt_m - 2.0f) : 26.0f;
    float hcs[18], stx[18], sty[18];
    int nhc = 0;
    float h_step = (alt_m > 13.0f) ? 1.5f : 1.0f;
    for (float hc = 2.5f; hc <= h_max && nhc < 18; hc += h_step) {
        float al = hc / (alt_m - hc);
        if (al * tnorm <= 20.0f) { hcs[nhc] = hc; stx[nhc] = al * tx; sty[nhc] = al * ty; nhc++; }
    }
    if (nhc == 0) return 0;
    static const int8_t offs9[9][2] = {{-2,-2},{0,-2},{2,-2},{-2,0},{0,0},{2,0},{-2,2},{0,2},{2,2}};
    int n_hits = 0;
    for (int y = 8; y < 52; y += 4) {
        for (int x = 10; x < 70; x += 4) {
            int xb0 = x + gx, yb0 = y + gy;
            if (xb0 < 4 || xb0 >= 76 || yb0 < 4 || yb0 >= 56) continue;
            int tex = 0, sad0 = 0;
            for (int o = 0; o < 9; ++o) {
                int va = hpA[(y + offs9[o][1]) * kW + (x + offs9[o][0])];
                int vb = hpB[(yb0 + offs9[o][1]) * kW + (xb0 + offs9[o][0])];
                tex += (va >= 0) ? va : -va;
                int d = va - vb; sad0 += (d >= 0) ? d : -d;
            }
            if (tex < 32 || sad0 < 0.78f * (tex + 18)) continue;
            float best_sad = static_cast<float>(sad0), best_h = 0.0f;
            for (int hi = 0; hi < nhc; ++hi) {
                float fx_c = xb0 + stx[hi], fy_c = yb0 + sty[hi];
                if (fx_c < 3.0f || fx_c >= 76.0f || fy_c < 3.0f || fy_c >= 56.0f) break;
                int ix = static_cast<int>(fx_c), iy = static_cast<int>(fy_c);
                float wx = fx_c - ix, wy = fy_c - iy;
                float omx = 1.0f - wx, omy = 1.0f - wy;
                float w00 = omx * omy, w10 = wx * omy, w01 = omx * wy, w11 = wx * wy;
                float sc = 0.0f;
                for (int o = 0; o < 9; ++o) {
                    float va = static_cast<float>(hpA[(y + offs9[o][1]) * kW + (x + offs9[o][0])]);
                    int ib = (iy + offs9[o][1]) * kW + (ix + offs9[o][0]);
                    float vb = hpB[ib] * w00 + hpB[ib + 1] * w10 + hpB[ib + kW] * w01 + hpB[ib + kW + 1] * w11;
                    sc += sentai_fabsf(va - vb);
                }
                if (sc < best_sad) { best_sad = sc; best_h = hcs[hi]; }
            }
            float drop = (sad0 - best_sad) / (sad0 + 1.0f);
            if (best_h >= 2.5f && best_h < alt_m - 1.8f && drop >= 0.42f && best_sad <= 0.54f * (tex + 18)) {
                float z_obs = (alt_m - best_h > 2.0f) ? (alt_m - best_h) : 2.0f;
                float un = (x - 40.0f) * 0.025f, vn = (y - 30.0f) * 0.0333333f;
                float d_fwd = (C0_F0 * un + C0_F1 * vn + C0_FB) * z_obs;
                float d_rgt = (C0_R0 * un + C0_R1 * vn + C0_RB) * z_obs;
                float on = kf_n + d_fwd * cy - d_rgt * sy;
                float oe = kf_e + d_fwd * sy + d_rgt * cy;
                nav_fuse_voxel(floor_div_int(on, 2.0f), floor_div_int(oe, 2.0f), floor_div_int(best_h, 2.0f), pid);
                n_hits++;
            }
        }
    }
    return n_hits;
}

// Solver 3b: Pure-Geometry Vertical Takeoff Zoom-Out Stereo on cam0 (-90 nadir, ZERO TPU!)
// As drone climbs vertically from altA -> altB (dz >= 1.25m), ground shrinks by s_g = altA/altB
// while an elevated person/obstacle of height h shrinks stronger by s(h) = (altA - h)/(altB - h).
int solve_cam0_climb(const int8_t* hpA, const int8_t* hpB,
                     float altA, float altB, float yawA, float kf_n, float kf_e,
                     float df, float dr, float dpitch, float droll) {
    float dz = altB - altA;
    if (altA < 2.6f || altA > 11.5f || dz < 1.25f || dz > 3.2f) return 0;
    if (sentai_fabsf(dpitch) > 0.06f || sentai_fabsf(droll) > 0.06f) return 0;

    float cy = cosf(yawA), sy = sinf(yawA);
    // Calibrated cam0 principal point (d_fwd=0, d_rgt=0)
    constexpr float kX0 = 41.4f;
    constexpr float kY0 = 31.6f;
    float s_g = altA / altB;
    float tx_g = ((C0_TX_F * df + C0_TX_R * dr) / altB) * 40.0f;
    float ty_g = ((C0_TY_F * df + C0_TY_R * dr) / altB) * 30.0f;

    static const float hc_list[5] = {0.8f, 1.3f, 1.8f, 2.5f, 3.3f};
    float scales[5], txh[5], tyh[5], hcs[5];
    int nhc = 0;
    for (int i = 0; i < 5; ++i) {
        if (hc_list[i] >= altA - 1.3f) break;
        float zA = altA - hc_list[i];
        float zB = altB - hc_list[i];
        hcs[nhc] = hc_list[i];
        scales[nhc] = zA / zB;
        txh[nhc] = ((C0_TX_F * df + C0_TX_R * dr) / zB) * 40.0f;
        tyh[nhc] = ((C0_TY_F * df + C0_TY_R * dr) / zB) * 30.0f;
        nhc++;
    }
    if (nhc == 0) return 0;

    static const int8_t offs5[5][2] = {{0,-1},{-1,0},{0,0},{1,0},{0,1}};
    struct RawC { float wn, we, h; };
    static RawC raw_c[192];
    int n_raw = 0;

    for (int y = 6; y < 54; y += 2) {
        float dy0 = static_cast<float>(y) - kY0;
        float vn = (y - 30.0f) * 0.0333333f;
        for (int x = 8; x < 72; x += 2) {
            float dx0 = static_cast<float>(x) - kX0;
            float r2 = dx0 * dx0 + dy0 * dy0;
            if (r2 < 72.0f) continue;  // skip dead-center expansion cone (r < 8.5 px)
            float un = (x - 40.0f) * 0.025f;
            if (un * un + vn * vn > 0.90f) continue;

            int tex = 0;
            for (int o = 0; o < 5; ++o) {
                int v = hpA[(y + offs5[o][1]) * kW + (x + offs5[o][0])];
                tex += (v >= 0) ? v : -v;
            }
            if (tex < 14) continue;

            float xbg = kX0 + dx0 * s_g + tx_g;
            float ybg = kY0 + dy0 * s_g + ty_g;
            if (xbg < 3.0f || xbg >= 76.0f || ybg < 3.0f || ybg >= 56.0f) continue;

            float sad_g = 0.0f;
            for (int o = 0; o < 5; ++o) {
                float va = static_cast<float>(hpA[(y + offs5[o][1]) * kW + (x + offs5[o][0])]);
                float vb = bilin_80x60(hpB, xbg + offs5[o][0], ybg + offs5[o][1]);
                sad_g += sentai_fabsf(va - vb);
            }
            if (sad_g < 0.56f * static_cast<float>(tex + 12)) {
                // Clean ground match -> verified-flat tile right from takeoff!
                float d_fwd = (C0_F0 * un + C0_F1 * vn + C0_FB) * altA;
                float d_rgt = (C0_R0 * un + C0_R1 * vn + C0_RB) * altA;
                float wn = kf_n + d_fwd * cy - d_rgt * sy;
                float we = kf_e + d_fwd * sy + d_rgt * cy;
                land_add_flat(floor_div_int(wn, 0.5f), floor_div_int(we, 0.5f), s_z_surf);
                continue;
            }
            if (sad_g < 0.72f * static_cast<float>(tex + 10) || tex < 18) continue;

            float best_sad = sad_g;
            float best_h = 0.0f;
            float best_xb = xbg, best_yb = ybg;
            for (int hi = 0; hi < nhc; ++hi) {
                float xb = kX0 + dx0 * scales[hi] + txh[hi];
                float yb = kY0 + dy0 * scales[hi] + tyh[hi];
                if (xb < 3.0f || xb >= 76.0f || yb < 3.0f || yb >= 56.0f) continue;
                float sc = 0.0f;
                for (int o = 0; o < 5; ++o) {
                    float va = static_cast<float>(hpA[(y + offs5[o][1]) * kW + (x + offs5[o][0])]);
                    float vb = bilin_80x60(hpB, xb + offs5[o][0], yb + offs5[o][1]);
                    sc += sentai_fabsf(va - vb);
                }
                if (sc < best_sad) { best_sad = sc; best_h = hcs[hi]; best_xb = xb; best_yb = yb; }
            }
            float dpix = sentai_sqrtf((best_xb - xbg) * (best_xb - xbg) + (best_yb - ybg) * (best_yb - ybg));
            float drop = (sad_g - best_sad) / (sad_g + 1.0f);
            if (best_h >= 0.8f && dpix >= 1.5f && drop >= 0.36f &&
                best_sad <= 0.58f * static_cast<float>(tex + 10)) {
                float z_obs = (altA - best_h > 1.5f) ? (altA - best_h) : 1.5f;
                float d_fwd = (C0_F0 * un + C0_F1 * vn + C0_FB) * z_obs;
                float d_rgt = (C0_R0 * un + C0_R1 * vn + C0_RB) * z_obs;
                if (n_raw < 192) {
                    raw_c[n_raw++] = {kf_n + d_fwd * cy - d_rgt * sy, kf_e + d_fwd * sy + d_rgt * cy, s_z_surf + best_h};
                }
            }
        }
    }

    int kept = 0;
    for (int i = 0; i < n_raw; ++i) {
        bool ok = false;
        for (int j = 0; j < n_raw; ++j) {
            if (i == j) continue;
            float ddn = raw_c[i].wn - raw_c[j].wn, dde = raw_c[i].we - raw_c[j].we;
            if (ddn * ddn + dde * dde < 0.55f) { ok = true; break; }
        }
        if (!ok) continue;
        land_add_obs(floor_div_int(raw_c[i].wn, 0.5f), floor_div_int(raw_c[i].we, 0.5f),
                     raw_c[i].h, 2, s_z_surf);
        kept++;
    }
    return kept;
}

// Helper: compress confirmed Level-0 voxels at column (gn, ge) into contiguous 3D boxes [z0, z1]
// =========================================================================
// Solver 4: cam0 residual layer (0.5 m cells) -- EXP-s280 sections 7-9
//   1. register the ground between two nadir frames from the images (pose + tilt = first guess only),
//   2. dense residual of frame A against the registered frame B, normalised by its median,
//   3. every pixel adds its residual to the 0.5 m cell it sees; cells are classified from the mean.
// Whatever does not move like the ground (people, furniture) leaves a residual; flat texture does not.
// =========================================================================
#ifndef SENTAI_RES_RING
#define SENTAI_RES_RING 5
#endif
constexpr int kResRing = SENTAI_RES_RING;             // recent cam0 frames kept for pairing
constexpr float kResStepM = 0.30f;      // a new frame is taken every 0.30 m of travel
#ifndef SENTAI_RES_MINPX
#define SENTAI_RES_MINPX 5.0f
#endif
constexpr float kResMinPx = SENTAI_RES_MINPX;       // usable baseline, in px of ground motion on the 80x60 frame
#ifndef SENTAI_RES_MAXPX
#define SENTAI_RES_MAXPX 16.0f
#endif
constexpr float kResMaxPx = SENTAI_RES_MAXPX;
constexpr int kResSearch = 4;           // +-px search around the pose guess
#ifndef SENTAI_RES_OBJ_H
#define SENTAI_RES_OBJ_H 0.6f
#endif
#ifndef SENTAI_RES_CAMS
#define SENTAI_RES_CAMS 3
#endif
constexpr int kResCams = SENTAI_RES_CAMS;      // bit 0 = cam0, bit 1 = cam1 feed the residual layer
constexpr float kResObjH = SENTAI_RES_OBJ_H;   // m, assumed mid-height of whatever leaves a residual

struct ResKf {
    bool valid;
    uint32_t seq;
    uint32_t t_ms;
    float n, e, alt, yaw, pitch, roll;
    int8_t hp[kPix];
};
static ResKf s_rk[2][kResRing];
static int s_rk_next[2] = {0, 0};
static bool s_rk_have_last[2] = {false, false};
static float s_rk_last_n[2] = {0.0f, 0.0f}, s_rk_last_e[2] = {0.0f, 0.0f};
static uint32_t s_rk_last_seq[2] = {0, 0};
static int8_t s_res_hp[kPix];
static uint8_t s_res_gray[kPix];
static uint8_t s_res_d[kPix];           // |A - B| per pixel, 255 = not valid
static uint32_t s_res_pairs_c[2] = {0, 0};
#ifndef SENTAI_RES_C1_FWD
#define SENTAI_RES_C1_FWD 8.0f
#endif
constexpr float kResC1MaxFwdM = SENTAI_RES_C1_FWD;   // cam1 pixels whose ground point is farther ahead are not used

// EXP-s285: the cell lookup is done by the caller, which keeps the cell of
// the previous pixel (neighbouring pixels mostly fall into the same 0.5 m
// cell); the hash probe per pixel was 27 % of the mapper's time (EXP-s282).
void land_res_add_cell(LandCell* c, uint32_t q4, float z_surf_m) {
    if (!c) return;
    const int before = land_class(*c);
    if (c->res_n >= kResMaxN) { c->res_n = static_cast<uint16_t>(c->res_n / 2); c->res_sum /= 2u; }
    c->res_n++;
    c->res_sum += q4;
    c->seen_s = s_now_s;
    const int after = land_class(*c);
    if (after == before) return;
    c->zsurf_dm = clamp_i16(static_cast<int>(sentai_roundf(z_surf_m * 10.0f)), -200, 600);
    if (after == 1 && c->z1_dm < -30000) {          // height unknown from the residual alone: nominal 1.5 m column
        c->z0_dm = c->zsurf_dm;
        c->z1_dm = static_cast<int16_t>(c->zsurf_dm + 15);
    }
    c->haz_sent = 0; c->flt_sent = 0;
    chunk_sync_micro_cell(*c);
}

// Ground point (forward, right of the camera, metres) seen by cam1 pixel (x, y) from height z.
inline bool cam1_ground(float x, float y, float z, float* fwd_out, float* rgt_out) {
    const float un = (x - 40.0f) * 0.025f, vn = (y - 30.0f) * 0.0333333f;
    const float rx = C1_A00 * un + C1_A01 * vn + C1_B0;
    const float ry = C1_A10 * un + C1_A11 * vn + C1_B1;
    const float den = kC45 * (1.0f + ry);
    if (den < 0.25f) return false;                 // ray too close to the horizon
    const float zc = z / den;
    *fwd_out = zc * kC45 * (1.0f - ry);
    *rgt_out = zc * rx;
    return true;
}

// 3x3 sums of s_res_d, their median, then accumulation of every valid pixel into its 0.5 m cell.
static uint16_t s_res_s9[kPix];

int res_accumulate(int cid, const ResKf& A, float cy, float sy) {
    uint16_t hist[256];
    memset(hist, 0, sizeof(hist));
    int n_ok = 0;
    for (int y = 3; y < kH - 3; ++y) {
        for (int x = 3; x < kW - 3; ++x) {
            int acc = 0;
            bool ok = true;
            for (int oy = -1; oy <= 1 && ok; ++oy) {
                for (int ox = -1; ox <= 1; ++ox) {
                    const uint8_t v = s_res_d[(y + oy) * kW + (x + ox)];
                    if (v == 255) { ok = false; break; }
                    acc += v;
                }
            }
            if (!ok) { s_res_s9[y * kW + x] = 0xFFFF; continue; }
            s_res_s9[y * kW + x] = static_cast<uint16_t>(acc);
            const int b = acc / 9;
            hist[(b > 255) ? 255 : b]++;
            n_ok++;
        }
    }
    if (n_ok < ((cid == 0) ? 1200 : 700)) return 0;
    int med = 0, run = 0;
    for (int b = 0; b < 256; ++b) { run += hist[b]; if (run * 2 >= n_ok) { med = b; break; } }
    const uint32_t med9 = static_cast<uint32_t>(med) * 9u + 5u;      // +5: half a bin, never zero

    const float z = A.alt - s_z_surf;
    if (!isfinite(z) || z <= 0.1f) return 0;
    int added = 0;
    // Cell of the previous pixel, valid for this call only (no cell is
    // created or released by anyone else while the geom lock is held; a
    // failed lookup, nullptr, is remembered too and stays failed because
    // cells are never released during accumulation).
    bool have_last = false;
    int16_t last_gn = 0, last_ge = 0;
    LandCell* last_c = nullptr;
    for (int y = 3; y < kH - 3; ++y) {
        const float vn = (static_cast<float>(y) - 29.5f) * 0.0333333f;
        for (int x = 3; x < kW - 3; ++x) {
            const uint16_t a9 = s_res_s9[y * kW + x];
            if (a9 == 0xFFFF) continue;
            uint32_t q4 = (static_cast<uint32_t>(a9) * 16u) / med9;
            if (q4 > 255u) q4 = 255u;
            // A pixel that does not match the ground shows something above it, seen obliquely: its ground
            // position is closer to the camera's nadir point than the ground ray says.  kResObjH = assumed
            // mid-height of the object.
            float k_lay = 1.0f;
            if (q4 > 16u) k_lay = 1.0f - (kResObjH / z) * ((q4 >= 32u) ? 1.0f : (static_cast<float>(q4 - 16u) * 0.0625f));
            float d_fwd = 0.0f, d_rgt = 0.0f;
            if (cid == 0) {
                const float un = (static_cast<float>(x) - 39.5f) * 0.025f;
                if (un * un + vn * vn > 0.9f) continue;
                d_fwd = C0_F0 * un * z; d_rgt = C0_R1 * vn * z;
            } else {
                if (!cam1_ground(static_cast<float>(x), static_cast<float>(y), z, &d_fwd, &d_rgt)) continue;
            }
            d_fwd *= k_lay; d_rgt *= k_lay;
            const int16_t gn = static_cast<int16_t>(floor_div_int(A.n + d_fwd * cy - d_rgt * sy, 0.5f));
            const int16_t ge = static_cast<int16_t>(floor_div_int(A.e + d_fwd * sy + d_rgt * cy, 0.5f));
            if (!have_last || gn != last_gn || ge != last_ge) {
                last_c = land_get_or_create(gn, ge);
                last_gn = gn; last_ge = ge; have_last = true;
            }
            land_res_add_cell(last_c, q4, s_z_surf);
            added++;
        }
    }
    s_res_pairs_c[cid]++;
    return added;
}

// Mean truncated |A(x,y) - B(x+dx,y+dy)| on a stride-2 grid; returns 1e9 when the overlap is too small.
float res_reg_cost(const int8_t* hpA, const int8_t* hpB, int dx, int dy) {
    int sum = 0, cnt = 0;
    for (int y = 4; y < kH - 4; y += 2) {
        const int yb = y + dy;
        if (yb < 2 || yb >= kH - 2) continue;
        for (int x = 4; x < kW - 4; x += 2) {
            const int xb = x + dx;
            if (xb < 2 || xb >= kW - 2) continue;
            int d = hpA[y * kW + x] - hpB[yb * kW + xb];
            if (d < 0) d = -d;
            sum += (d > 24) ? 24 : d;
            cnt++;
        }
    }
    return (cnt >= 250) ? (static_cast<float>(sum) / static_cast<float>(cnt)) : 1e9f;
}

// Returns the number of pixels added to the grid (0 = pair not usable).
int solve_cam0_resid(const ResKf& A, const int8_t* hpB, float lx, float ly, float alt, float yaw,
                     float pitch, float roll) {
    const float dalt = sentai_fabsf(alt - A.alt);
    if (A.alt < 4.0f || dalt > 0.02f * A.alt) return 0;
    if (sentai_fabsf(wrap_pi(yaw - A.yaw)) > 0.03f) return 0;
    const float dpitch = pitch - A.pitch, droll = roll - A.roll;
    if (sentai_fabsf(dpitch) > 0.08f || sentai_fabsf(droll) > 0.08f) return 0;
    const float cy = cosf(A.yaw), sy = sinf(A.yaw);
    const float dn = lx - A.n, de = ly - A.e;
    const float df = dn * cy + de * sy, dr = -dn * sy + de * cy;
    const float tx = (C0_TX_F * df / A.alt) * 40.0f;
    const float ty = (C0_TY_R * dr / A.alt) * 30.0f;
    const float tnorm = sentai_sqrtf(tx * tx + ty * ty);
    if (tnorm < kResMinPx || tnorm > kResMaxPx) return 0;

    // 1. ground registration: integer search around the pose + tilt guess, then a parabola per axis
    const int cx0 = static_cast<int>(sentai_roundf(tx + C0_PX_RAD * dpitch));
    const int cy0 = static_cast<int>(sentai_roundf(ty - C0_PX_RAD * droll));
    float cost[2 * kResSearch + 1][2 * kResSearch + 1];
    float best = 1e9f, sum_all = 0.0f;
    int bi = 0, bj = 0, n_all = 0;
    for (int j = -kResSearch; j <= kResSearch; ++j) {
        for (int i = -kResSearch; i <= kResSearch; ++i) {
            const float c = res_reg_cost(A.hp, hpB, cx0 + i, cy0 + j);
            cost[j + kResSearch][i + kResSearch] = c;
            if (c < 1e8f) { sum_all += c; n_all++; }
            if (c < best) { best = c; bi = i; bj = j; }
        }
    }
    if (n_all < 20 || best > 0.85f * (sum_all / static_cast<float>(n_all))) return 0;   // no clear ground lock
    float gx = static_cast<float>(cx0 + bi), gy = static_cast<float>(cy0 + bj);
    if (bi > -kResSearch && bi < kResSearch) {
        const float cl = cost[bj + kResSearch][bi + kResSearch - 1], cr = cost[bj + kResSearch][bi + kResSearch + 1];
        const float den = cl + cr - 2.0f * best;
        if (cl < 1e8f && cr < 1e8f && den > 1e-4f) gx += clampf(0.5f * (cl - cr) / den, -0.5f, 0.5f);
    }
    if (bj > -kResSearch && bj < kResSearch) {
        const float cu = cost[bj + kResSearch - 1][bi + kResSearch], cd = cost[bj + kResSearch + 1][bi + kResSearch];
        const float den = cu + cd - 2.0f * best;
        if (cu < 1e8f && cd < 1e8f && den > 1e-4f) gy += clampf(0.5f * (cu - cd) / den, -0.5f, 0.5f);
    }

    // 2. dense residual |A - B(registered)|, bilinear in B
    const int ix0 = static_cast<int>(sentai_floorf(gx)), iy0 = static_cast<int>(sentai_floorf(gy));
    const float wx = gx - static_cast<float>(ix0), wy = gy - static_cast<float>(iy0);
    const float w00 = (1.0f - wx) * (1.0f - wy), w10 = wx * (1.0f - wy), w01 = (1.0f - wx) * wy, w11 = wx * wy;
    memset(s_res_d, 255, sizeof(s_res_d));
    for (int y = 2; y < kH - 2; ++y) {
        const int yb = y + iy0;
        if (yb < 2 || yb >= kH - 3) continue;
        for (int x = 2; x < kW - 2; ++x) {
            const int xb = x + ix0;
            if (xb < 2 || xb >= kW - 3) continue;
            const int ib = yb * kW + xb;
            const float vb = hpB[ib] * w00 + hpB[ib + 1] * w10 + hpB[ib + kW] * w01 + hpB[ib + kW + 1] * w11;
            float d = sentai_fabsf(static_cast<float>(A.hp[y * kW + x]) - vb);
            s_res_d[y * kW + x] = static_cast<uint8_t>((d > 254.0f) ? 254.0f : d);
        }
    }

    return res_accumulate(0, A, cy, sy);
}

// cam1 (45 deg forward): the ground moves differently in every pixel, so frame B is sampled through the
// rigid ground prediction of cam1_proj_rigid(); a global +-3 px shift on top absorbs pose lag and tilt error.
static int16_t s_c1_mx[kPix], s_c1_my[kPix];   // predicted B position of each A pixel, Q4 px; -32768 = none

int solve_cam1_resid(const ResKf& A, const int8_t* hpB, float lx, float ly, float alt, float yaw,
                     float pitch, float roll) {
    const float zA = A.alt - s_z_surf;
    const float dz = alt - A.alt;
    if (zA < 4.0f || sentai_fabsf(dz) > 0.02f * A.alt) return 0;
    const float dyaw = wrap_pi(yaw - A.yaw);
    if (sentai_fabsf(dyaw) > 0.03f) return 0;
    const float dpitch = pitch - A.pitch, droll = roll - A.roll;
    if (sentai_fabsf(dpitch) > 0.08f || sentai_fabsf(droll) > 0.08f) return 0;
    const float cy = cosf(A.yaw), sy = sinf(A.yaw);
    const float dn = lx - A.n, de = ly - A.e;
    const float bh = sentai_sqrtf(dn * dn + de * de);
    if (bh < 0.07f * zA || bh > 0.20f * zA) return 0;
    const float df = dn * cy + de * sy, dr = -dn * sy + de * cy;
    const float ct = cosf(dyaw), st = sinf(dyaw);

    for (int y = 0; y < kH; ++y) {
        for (int x = 0; x < kW; ++x) {
            const int i = y * kW + x;
            float xg = 0.0f, yg = 0.0f, gf = 0.0f, gr = 0.0f;
            s_c1_mx[i] = -32768;
            if (!cam1_ground(static_cast<float>(x), static_cast<float>(y), zA, &gf, &gr) || gf > kResC1MaxFwdM) continue;
            if (!cam1_proj_rigid(static_cast<float>(x), static_cast<float>(y), zA, df, dr, dz, ct, st,
                                 dpitch, droll, 0.0f, &xg, &yg)) continue;
            if (xg < -100.0f || xg > 180.0f || yg < -100.0f || yg > 160.0f) continue;
            s_c1_mx[i] = static_cast<int16_t>(sentai_roundf(xg * 16.0f));
            s_c1_my[i] = static_cast<int16_t>(sentai_roundf(yg * 16.0f));
        }
    }

    // 1. registration: best global shift on top of the prediction
    constexpr int kS = 3;
    float cost[2 * kS + 1][2 * kS + 1];
    float best = 1e9f, sum_all = 0.0f;
    int bi = 0, bj = 0, n_all = 0;
    for (int j = -kS; j <= kS; ++j) {
        for (int i = -kS; i <= kS; ++i) {
            int sum = 0, cnt = 0;
            for (int y = 2; y < kH - 2; y += 2) {
                for (int x = 2; x < kW - 2; x += 2) {
                    const int k = y * kW + x;
                    if (s_c1_mx[k] == -32768) continue;
                    const int xb = ((s_c1_mx[k] + 8) >> 4) + i, yb = ((s_c1_my[k] + 8) >> 4) + j;
                    if (xb < 2 || xb >= kW - 2 || yb < 2 || yb >= kH - 2) continue;
                    int d = A.hp[k] - hpB[yb * kW + xb];
                    if (d < 0) d = -d;
                    sum += (d > 24) ? 24 : d;
                    cnt++;
                }
            }
            const float c = (cnt >= 200) ? (static_cast<float>(sum) / static_cast<float>(cnt)) : 1e9f;
            cost[j + kS][i + kS] = c;
            if (c < 1e8f) { sum_all += c; n_all++; }
            if (c < best) { best = c; bi = i; bj = j; }
        }
    }
    if (n_all < 20 || best > 0.85f * (sum_all / static_cast<float>(n_all))) return 0;
    float gx = static_cast<float>(bi), gy = static_cast<float>(bj);
    if (bi > -kS && bi < kS) {
        const float cl = cost[bj + kS][bi + kS - 1], cr = cost[bj + kS][bi + kS + 1];
        const float den = cl + cr - 2.0f * best;
        if (cl < 1e8f && cr < 1e8f && den > 1e-4f) gx += clampf(0.5f * (cl - cr) / den, -0.5f, 0.5f);
    }
    if (bj > -kS && bj < kS) {
        const float cu = cost[bj + kS - 1][bi + kS], cd = cost[bj + kS + 1][bi + kS];
        const float den = cu + cd - 2.0f * best;
        if (cu < 1e8f && cd < 1e8f && den > 1e-4f) gy += clampf(0.5f * (cu - cd) / den, -0.5f, 0.5f);
    }

    // 2. dense residual through the registered prediction
    memset(s_res_d, 255, sizeof(s_res_d));
    for (int k = 0; k < kPix; ++k) {
        if (s_c1_mx[k] == -32768) continue;
        const float fx = static_cast<float>(s_c1_mx[k]) * 0.0625f + gx, fy = static_cast<float>(s_c1_my[k]) * 0.0625f + gy;
        if (fx < 2.0f || fx >= static_cast<float>(kW - 3) || fy < 2.0f || fy >= static_cast<float>(kH - 3)) continue;
        const float d = sentai_fabsf(static_cast<float>(A.hp[k]) - bilin_80x60(hpB, fx, fy));
        s_res_d[k] = static_cast<uint8_t>((d > 254.0f) ? 254.0f : d);
    }
    return res_accumulate(1, A, cy, sy);
}

// Called every step for one camera: takes a frame every kResStepM of travel and pairs it with the ring.
int resid_layer_step(int cid, float alt, float lx, float ly, float yaw, float pitch, float roll, uint32_t now_ms) {
    if (cid < 0 || cid > 1) return 0;
    if (alt < 4.0f || alt > 14.5f || sentai_fabsf(roll) > 0.14f || sentai_fabsf(pitch) > 0.14f) return 0;
    if (s_rk_have_last[cid]) {
        const float dn = lx - s_rk_last_n[cid], de = ly - s_rk_last_e[cid];
        if (dn * dn + de * de < kResStepM * kResStepM) return 0;
    }
    uint32_t seq = 0;
    if (sentai_prep_copy_cam_gray(cid, s_res_gray, &seq) != 0) return 0;
    if (s_rk_have_last[cid] && seq == s_rk_last_seq[cid]) return 0;
    uint8_t mx = 0;
    for (int i = 0; i < kPix; i += 16) if (s_res_gray[i] > mx) mx = s_res_gray[i];
    if (mx <= 15) return 0;
    highpass_80x60(s_res_gray, s_res_hp);
    int added = 0;
    for (int k = 0; k < kResRing; ++k) {
        const ResKf& A = s_rk[cid][k];
        if (!A.valid || (now_ms - A.t_ms) > 6000u) continue;
        added += (cid == 0) ? solve_cam0_resid(A, s_res_hp, lx, ly, alt, yaw, pitch, roll)
                            : solve_cam1_resid(A, s_res_hp, lx, ly, alt, yaw, pitch, roll);
    }
    ResKf& dst = s_rk[cid][s_rk_next[cid]];
    s_rk_next[cid] = (s_rk_next[cid] + 1) % kResRing;
    memcpy(dst.hp, s_res_hp, kPix);
    dst.valid = true; dst.seq = seq; dst.t_ms = now_ms;
    dst.n = lx; dst.e = ly; dst.alt = alt; dst.yaw = yaw; dst.pitch = pitch; dst.roll = roll;
    s_rk_have_last[cid] = true; s_rk_last_n[cid] = lx; s_rk_last_e[cid] = ly; s_rk_last_seq[cid] = seq;
    return added;
}

void resid_layer_reset() {
    for (int c = 0; c < 2; ++c) {
        for (int k = 0; k < kResRing; ++k) s_rk[c][k].valid = false;
        s_rk_next[c] = 0; s_rk_have_last[c] = false;
    }
}

int export_nav_col_boxes(int16_t gn, int16_t ge, sentai_geom_box_t* out, int max_out) {
    // Bitmask over gz in [-10..30] (41 bins)
    uint64_t mask = 0;
    for (int i = 0; i < kNavCap; ++i) {
        if (s_nav[i].used && s_nav[i].confirmed && s_nav[i].gn == gn && s_nav[i].ge == ge) {
            int bit = s_nav[i].gz + 10;
            if (bit >= 0 && bit < 42) mask |= (1ULL << bit);
        }
    }
    if (!mask) return 0;
    int cnt = 0;
    int b = 0;
    while (b < 42 && cnt < max_out) {
        if (!(mask & (1ULL << b))) { b++; continue; }
        int b0 = b;
        // Bridge 1-voxel vertical gap inside solid facades (2m) while preserving >=4m open passages/canopies!
        while (b < 42) {
            if (mask & (1ULL << b)) { b++; }
            else if (b + 1 < 42 && (mask & (1ULL << (b + 1)))) { b++; }
            else break;
        }
        int gz0 = b0 - 10;
        int gz1 = (b - 1) - 10;
        float z0 = static_cast<float>(gz0 * 2);
        // Ground-contact snap: if lowest voxel starts at z=2m (first above ground), anchor facade cleanly to 0m;
        // if lowest voxel starts at >=4m (tree canopy / bridge / archway!), KEEP IT FLOATING at z0 >= 4m!
        if (z0 == 2.0f) z0 = 0.0f;
        float z1 = static_cast<float>((gz1 + 1) * 2);
        out[cnt++] = {gn, ge, z0, z1};
    }
    return cnt;
}

}  // namespace

// =========================================================================
// C Public API for MicroPython binding (bindings/modsentai_geom.c)
// =========================================================================

extern "C" {

void sentai_geom_clear(void) {
    memset(s_nav, 0, sizeof(s_nav));
    memset(s_nav_cols, 0, sizeof(s_nav_cols));
    memset(s_land, 0, sizeof(s_land));
    memset(s_mchunks, 0, sizeof(s_mchunks));
    memset(s_uchunks, 0, sizeof(s_uchunks));
    s_kf[0].valid = false;
    s_kf[1].valid = false;
    resid_layer_reset();
    s_res_pairs_c[0] = s_res_pairs_c[1] = 0;
    s_pair_id = 0;
    s_pairs_c[0] = s_pairs_c[1] = 0;
    s_vis_agl = -1.0f;
    s_z_surf = 0.0f;
    s_z_surf_cand = 0.0f;
    s_z_surf_cnt = 0;
}

void sentai_geom_clear_land(void) {
    memset(s_land, 0, sizeof(s_land));
    memset(s_uchunks, 0, sizeof(s_uchunks));
    s_z_surf = 0.0f;
    s_z_surf_cand = 0.0f;
    s_z_surf_cnt = 0;
}

void sentai_geom_reset_kf(void) {
    s_kf[0].valid = false;
    s_kf[1].valid = false;
    resid_layer_reset();
}

void sentai_geom_hx_clear(void) {
    s_hx_n1 = 0;
    s_hx_n2 = 0;
}

int sentai_geom_hx_push(int is_t2, float alt, float yaw, float lx, float ly, float pitch, float roll, uint32_t* seq_out) {
    if (!isfinite(alt) || !isfinite(yaw) || !isfinite(lx) || !isfinite(ly) ||
        !isfinite(pitch) || !isfinite(roll)) {
        return -4;
    }
    uint32_t seq = 0;
    if (sentai_prep_copy_cam_gray(1, s_tmp_gray, &seq) != 0) return -1;
    // Basic brightness sanity check
    uint8_t mx = 0;
    for (int i = 0; i < kPix; i += 16) if (s_tmp_gray[i] > mx) mx = s_tmp_gray[i];
    if (mx <= 15) return -2;
    if (seq_out) *seq_out = seq;

    highpass_80x60(s_tmp_gray, s_tmp_hp);
    if (!is_t2) {
        if (s_hx_n1 >= kMaxHx) return -3;
        HxFrame& dst = s_hx_t1[s_hx_n1++];
        dst.alt = alt; dst.yaw = yaw; dst.lx = lx; dst.ly = ly; dst.pitch = pitch; dst.roll = roll;
        memcpy(dst.hp, s_tmp_hp, kPix);
        return s_hx_n1;
    } else {
        if (s_hx_n2 >= kMaxHx) return -3;
        HxFrame& dst = s_hx_t2[s_hx_n2++];
        dst.alt = alt; dst.yaw = yaw; dst.lx = lx; dst.ly = ly; dst.pitch = pitch; dst.roll = roll;
        memcpy(dst.hp, s_tmp_hp, kPix);
        return s_hx_n2;
    }
}

int sentai_geom_hx_solve_step(int f2_idx, int* new_vox_out, float* dy_deg_out) {
    return solve_helix_frame(f2_idx, new_vox_out, dy_deg_out);
}

void sentai_geom_hx_counts(int* n1_out, int* n2_out) {
    if (n1_out) *n1_out = s_hx_n1;
    if (n2_out) *n2_out = s_hx_n2;
}

// Step BOTH cameras simultaneously (cam0 nadir + cam1 -45 oblique) in C++!
int sentai_geom_step(float alt, float lx, float ly, float yaw, float pitch, float roll,
                     uint32_t now_ms, int cam_mask,
                     int* hits_c0_out, int* hits_c1_out,
                     float* vis_agl_out, float* z_surf_out) {
    if (!isfinite(alt) || !isfinite(lx) || !isfinite(ly) || !isfinite(yaw) ||
        !isfinite(pitch) || !isfinite(roll)) {
        if (hits_c0_out) *hits_c0_out = 0;
        if (hits_c1_out) *hits_c1_out = 0;
        return 0;
    }
    int ran_mask = 0;
    int hc0 = 0, hc1 = 0;
    s_last_step_ms = now_ms;
    s_now_s = static_cast<uint16_t>(now_ms / 1000u);
    s_win_gn = static_cast<int16_t>(floor_div_int(lx, 0.5f));
    s_win_ge = static_cast<int16_t>(floor_div_int(ly, 0.5f));
    if (alt < 2.6f) {
        s_kf[0].valid = s_kf[1].valid = false;
        if (hits_c0_out) *hits_c0_out = 0;
        if (hits_c1_out) *hits_c1_out = 0;
        if (vis_agl_out) *vis_agl_out = alt;
        if (z_surf_out) *z_surf_out = s_z_surf;
        return 0;
    }
    // Always carve away any phantom macro voxels inside the drone's own real occupied airspace!
    if (alt >= 3.8f) carve_drone_free_space(lx, ly, alt);

    for (int cid = 0; cid < 2; ++cid) {
        if (!(cam_mask & (1 << cid))) continue;
        CamKf& kf = s_kf[cid];
        float max_rp = (cid == 1) ? 0.20f : 0.14f;
        if (sentai_fabsf(roll) > max_rp || sentai_fabsf(pitch) > max_rp) {
            kf.valid = false;
            continue;
        }
        if (kf.valid) {
            float dn = lx - kf.n, de = ly - kf.e;
            float bh = sentai_sqrtf(dn * dn + de * de);
            float dyaw = sentai_fabsf(wrap_pi(yaw - kf.yaw));
            float dz_signed = alt - kf.alt;
            float dalt = sentai_fabsf(dz_signed);
            float dp = sentai_fabsf(pitch - kf.pitch);
            float drl = sentai_fabsf(roll - kf.roll);
            // During clean vertical takeoff climb (alt<=13.5m, dz>=0, bh<=1.0m), allow up to 2.8m climb baseline!
            // During descent or horizontal cruise, keep strict cam0 |dalt| <= 0.55m to prevent dive noise!
            bool allow_vclimb = (alt <= 13.5f && dz_signed >= -0.15f && bh <= 1.0f);
            float max_dalt = allow_vclimb ? 2.8f : ((cid == 1) ? 1.25f : 0.55f);
            if (dyaw > 0.09f || dalt > max_dalt || dp > 0.08f || drl > 0.08f ||
                (now_ms - kf.t_ms) > 4500u || bh > 6.5f) {
                kf.valid = false;
            }
        }
        if (!kf.valid) {
            uint32_t seq = 0;
            if (sentai_prep_copy_cam_gray(cid, s_tmp_gray, &seq) == 0) {
                uint8_t mx = 0;
                for (int i = 0; i < kPix; i += 16) if (s_tmp_gray[i] > mx) mx = s_tmp_gray[i];
                if (mx > 15) {
                    highpass_80x60(s_tmp_gray, kf.hp);
                    kf.valid = true; kf.seq = seq; kf.t_ms = now_ms;
                    kf.n = lx; kf.e = ly; kf.alt = alt;
                    kf.yaw = yaw; kf.pitch = pitch; kf.roll = roll;
                }
            }
            continue;
        }

        float dn = lx - kf.n, de = ly - kf.e;
        float bh = sentai_sqrtf(dn * dn + de * de);
        float dz_cur = alt - kf.alt;
        float min_bh = (cid == 1) ? clampf(0.14f * alt, 0.85f, 1.30f)
                                  : clampf(0.12f * alt, 0.65f, 1.50f);
        bool vclimb_ready = (dz_cur >= 1.35f && alt <= 13.5f && bh <= 1.0f &&
                             sentai_fabsf(pitch - kf.pitch) <= 0.06f && sentai_fabsf(roll - kf.roll) <= 0.06f &&
                             sentai_fabsf(wrap_pi(yaw - kf.yaw)) <= 0.07f);
        bool horiz_ready = (alt >= 3.8f && bh >= min_bh);
        if (!horiz_ready && !vclimb_ready) continue;

        uint32_t seqB = 0;
        if (sentai_prep_copy_cam_gray(cid, s_tmp_gray, &seqB) != 0 || seqB == kf.seq) continue;
        uint8_t mx = 0;
        for (int i = 0; i < kPix; i += 16) if (s_tmp_gray[i] > mx) mx = s_tmp_gray[i];
        if (mx <= 15) continue;

        // High-pass frame B ONCE (~0.15ms), reuse as next keyframe A!
        highpass_80x60(s_tmp_gray, s_tmp_hp);

        float kf_n = kf.n, kf_e = kf.e, kf_alt = kf.alt, kf_yaw = kf.yaw;
        float dyaw = wrap_pi(yaw - kf_yaw);
        float dpitch = pitch - kf.pitch;
        float droll = roll - kf.roll;
        float dz = alt - kf_alt;
        float cy = cosf(kf_yaw), sy = sinf(kf_yaw);
        float df = dn * cy + de * sy;
        float dr = -dn * sy + de * cy;

        int32_t pid = ++s_pair_id;
        s_pairs_c[cid]++;
        ran_mask |= (1 << cid);

        if (cid == 1) {
            hc1 = solve_cam1_step(kf.hp, s_tmp_hp, kf_alt, kf_yaw, kf_n, kf_e, lx, ly,
                                  df, dr, dz, dyaw, dpitch, droll, pid);
        } else {
            if (vclimb_ready && !horiz_ready) {
                // Pure-geometry vertical takeoff zoom-out stereo -> people + ground right from 2.6m!
                hc0 = solve_cam0_climb(kf.hp, s_tmp_hp, kf_alt, alt, kf_yaw, kf_n, kf_e,
                                       df, dr, dpitch, droll);
            } else if (sentai_fabsf(dz) <= 0.35f * bh) {
                float alt_m = 0.5f * (kf_alt + alt);
                hc0 = solve_cam0_step(kf.hp, s_tmp_hp, alt_m, kf_yaw, kf_n, kf_e,
                                      df, dr, dpitch, droll, pid);
            }
        }

        // Advance cached keyframe without recomputing high-pass!
        memcpy(kf.hp, s_tmp_hp, kPix);
        kf.seq = seqB; kf.t_ms = now_ms;
        kf.n = lx; kf.e = ly; kf.alt = alt;
        kf.yaw = yaw; kf.pitch = pitch; kf.roll = roll;
    }

    for (int cid = 0; cid < 2; ++cid) {
        if (!(cam_mask & kResCams & (1 << cid))) continue;
        const int added = resid_layer_step(cid, alt, lx, ly, yaw, pitch, roll, now_ms);
        if (added > 0) { ((cid == 0) ? hc0 : hc1) += added / 64; ran_mask |= (1 << cid); }
    }

    if (hits_c0_out) *hits_c0_out = hc0;
    if (hits_c1_out) *hits_c1_out = hc1;
    if (vis_agl_out) *vis_agl_out = (s_vis_agl > 0.0f) ? s_vis_agl : alt;
    if (z_surf_out) *z_surf_out = s_z_surf;
    return ran_mask;
}

int sentai_geom_pop_nav_dirty(sentai_geom_box_t* out, int max_out) {
    if (!out || max_out <= 0) return 0;
    int cnt = 0;
    for (int i = 0; i < kNavColCap && cnt < max_out; ++i) {
        if (!s_nav_cols[i].used || !s_nav_cols[i].dirty) continue;
        sentai_geom_box_t tmp[6];
        int nb = export_nav_col_boxes(s_nav_cols[i].gn, s_nav_cols[i].ge, tmp, 6);
        if (cnt + nb > max_out && cnt > 0) break;
        for (int j = 0; j < nb && cnt < max_out; ++j) out[cnt++] = tmp[j];
        s_nav_cols[i].dirty = 0;
    }
    return cnt;
}

int sentai_geom_all_nav_boxes(sentai_geom_box_t* out, int max_out) {
    if (!out || max_out <= 0) return 0;
    int cnt = 0;
    for (int i = 0; i < kNavColCap && cnt < max_out; ++i) {
        if (!s_nav_cols[i].used) continue;
        int nb = export_nav_col_boxes(s_nav_cols[i].gn, s_nav_cols[i].ge, out + cnt, max_out - cnt);
        cnt += nb;
    }
    return cnt;
}

int sentai_geom_pop_land_dirty(sentai_geom_box_t* haz_out, int max_haz,
                               sentai_geom_flat_t* flt_out, int max_flt,
                               int* n_flt_out) {
    if (!haz_out || max_haz < 0) max_haz = 0;
    if (!flt_out || max_flt < 0) max_flt = 0;
    int nh = 0, nf = 0;
    for (int i = 0; i < kLandCap; ++i) {
        LandCell& c = s_land[i];
        if (!c.used) continue;
        if (nh < max_haz && !c.haz_sent && is_land_haz(c)) {
            float z0 = (c.z0_dm < 30000) ? (c.z0_dm * 0.1f) : (c.zsurf_dm * 0.1f);
            float z1 = (c.z1_dm > -30000) ? (c.z1_dm * 0.1f) : (z0 + 1.6f);
            if (z1 < z0 + 0.5f) z1 = z0 + 0.8f;
            haz_out[nh++] = {c.gn, c.ge, z0, z1};
            c.haz_sent = 1;
        } else if (nf < max_flt && !c.flt_sent && is_land_flat(c)) {
            flt_out[nf++] = {c.gn, c.ge, c.zsurf_dm * 0.1f};
            c.flt_sent = 1;
        }
        if (nh >= max_haz && nf >= max_flt) break;
    }
    if (n_flt_out) *n_flt_out = nf;
    return nh;
}

static int export_chunk_at(int slot_idx, uint16_t* cid_out, sentai_geom_aabb_t* out, int max_out) {
    if (slot_idx < kMacroChunkCap) {
        const MacroChunk& ch = s_mchunks[slot_idx];
        if (!ch.used) return -1;
        if (cid_out) *cid_out = static_cast<uint16_t>(100 + slot_idx);
        return octree_merge_8x8x8(
            ch.occ,
            static_cast<int16_t>(ch.cn * 160),
            static_cast<int16_t>(ch.ce * 160),
            static_cast<int16_t>(ch.cz * 160),
            20, 2, out, max_out);
    } else {
        int ui = slot_idx - kMacroChunkCap;
        if (ui >= kMicroChunkCap) return -1;
        const MicroChunk& ch = s_uchunks[ui];
        if (!ch.used) return -1;
        if (cid_out) *cid_out = static_cast<uint16_t>(200 + ui);
        int n1 = octree_merge_8x8x8(
            ch.occ,
            static_cast<int16_t>(ch.cn * 40),
            static_cast<int16_t>(ch.ce * 40),
            static_cast<int16_t>(ch.cz * 40 + ch.zsurf_dm),
            5, 1, out, max_out);
        int n2 = quadtree_merge_gnd_8x8(
            ch.gnd,
            static_cast<int16_t>(ch.cn * 40),
            static_cast<int16_t>(ch.ce * 40),
            ch.zsurf_dm, 5, out + n1, max_out - n1);
        return n1 + n2;
    }
}

int sentai_geom_pop_dirty_chunk(uint16_t* cid_out, sentai_geom_aabb_t* out, int max_out) {
    if (cid_out) *cid_out = 0;
    if (!out || max_out <= 0) return 0;
    for (int i = 0; i < kMacroChunkCap; ++i) {
        MacroChunk& ch = s_mchunks[i];
        if (!ch.used || !ch.dirty) continue;
        if (ch.tx_cnt > 0 && s_last_step_ms > 0 && (s_last_step_ms - ch.last_tx_ms) < 1200u) continue;
        ch.dirty = 0;
        ch.tx_cnt = (ch.tx_cnt < 250) ? (ch.tx_cnt + 1) : 250;
        ch.last_tx_ms = s_last_step_ms;
        return export_chunk_at(i, cid_out, out, max_out);
    }
    for (int i = 0; i < kMicroChunkCap; ++i) {
        MicroChunk& ch = s_uchunks[i];
        if (!ch.used || !ch.dirty) continue;
        // Coalesce micro-chunk radio churn: first TX is immediate, subsequent re-broadcasts wait >=1400ms
        if (ch.tx_cnt > 0 && s_last_step_ms > 0 && (s_last_step_ms - ch.last_tx_ms) < 1400u) continue;
        ch.dirty = 0;
        ch.tx_cnt = (ch.tx_cnt < 250) ? (ch.tx_cnt + 1) : 250;
        ch.last_tx_ms = s_last_step_ms;
        return export_chunk_at(kMacroChunkCap + i, cid_out, out, max_out);
    }
    return 0;
}

int sentai_geom_all_chunks_next(int* cursor, uint16_t* cid_out, sentai_geom_aabb_t* out, int max_out) {
    if (!cursor || !out || max_out <= 0) return -1;
    int total = kMacroChunkCap + kMicroChunkCap;
    while (*cursor < total) {
        int idx = (*cursor)++;
        int n = export_chunk_at(idx, cid_out, out, max_out);
        if (n > 0) return n;
    }
    return -1;
}

int sentai_geom_chunk_meta(uint16_t cid, int16_t* bx_dm, int16_t* by_dm, int16_t* bz_dm, int16_t* step_dm) {
    if (cid >= 100 && cid < 100 + kMacroChunkCap) {
        const MacroChunk& ch = s_mchunks[cid - 100];
        if (!ch.used) return 0;
        if (bx_dm) *bx_dm = static_cast<int16_t>(ch.cn * 160);
        if (by_dm) *by_dm = static_cast<int16_t>(ch.ce * 160);
        if (bz_dm) *bz_dm = static_cast<int16_t>(ch.cz * 160);
        if (step_dm) *step_dm = 20;
        return 1;
    } else if (cid >= 200 && cid < 200 + kMicroChunkCap) {
        const MicroChunk& ch = s_uchunks[cid - 200];
        if (!ch.used) return 0;
        if (bx_dm) *bx_dm = static_cast<int16_t>(ch.cn * 40);
        if (by_dm) *by_dm = static_cast<int16_t>(ch.ce * 40);
        if (bz_dm) *bz_dm = static_cast<int16_t>(ch.cz * 40 + ch.zsurf_dm);
        if (step_dm) *step_dm = 5;
        return 1;
    }
    return 0;
}

void sentai_geom_chunk_counts(int* macro_chunks_out, int* micro_chunks_out) {
    int mc = 0, uc = 0;
    for (int i = 0; i < kMacroChunkCap; ++i) if (s_mchunks[i].used) mc++;
    for (int i = 0; i < kMicroChunkCap; ++i) if (s_uchunks[i].used) uc++;
    if (macro_chunks_out) *macro_chunks_out = mc;
    if (micro_chunks_out) *micro_chunks_out = uc;
}

int sentai_geom_dbg_land_next(int* cursor, int16_t* gn, int16_t* ge, uint16_t* res_n, uint16_t* res_mean_q4,
                              uint16_t* obs_votes, uint16_t* flat_votes) {
    if (!cursor || !gn || !ge || !res_n || !res_mean_q4 || !obs_votes || !flat_votes) return -1;
    for (int i = (*cursor < 0) ? 0 : *cursor; i < kLandCap; ++i) {
        const LandCell& c = s_land[i];
        if (!land_live(c)) continue;
        *gn = c.gn; *ge = c.ge; *res_n = c.res_n;
        *res_mean_q4 = static_cast<uint16_t>(c.res_n ? (c.res_sum / c.res_n) : 0u);
        *obs_votes = c.obs_votes; *flat_votes = c.flat_votes;
        *cursor = i + 1;
        return land_class(c);
    }
    return -1;
}

uint32_t sentai_geom_resid_pairs(int cam_id) { return (cam_id == 0 || cam_id == 1) ? s_res_pairs_c[cam_id] : 0u; }

// Cheap change detector for callers that only need to know whether a new
// frame pair was processed (EXP-s283: the link heartbeat ran the full table
// scan below on every loop pass while the mapper was idle, 2.5 % CPU).
// Two plain word reads, no lock: a torn pair of values can at worst trigger
// one extra or one late status evaluation.
uint32_t sentai_geom_pairs_total(void) {
    return s_pairs_c[0] + s_pairs_c[1];
}

void sentai_geom_stats(sentai_geom_stats_t* st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    for (int i = 0; i < kNavCap; ++i) {
        if (s_nav[i].used && s_nav[i].confirmed) st->nav_vox++;
    }
    for (int i = 0; i < kNavColCap; ++i) {
        if (s_nav_cols[i].used) st->nav_cols++;
    }
    for (int i = 0; i < kLandCap; ++i) {
        if (!s_land[i].used) continue;
        if (is_land_haz(s_land[i])) st->land_haz++;
        else if (is_land_flat(s_land[i])) st->land_flat++;
    }
    st->pairs_c0 = s_pairs_c[0];
    st->pairs_c1 = s_pairs_c[1];
    st->vis_agl = s_vis_agl;
    st->z_surf = s_z_surf;
}

// Unified 3D forward collision check across BOTH Level 0 (2m) and Level 1 (0.5m) voxels!
// Respects floating boxes [z0..z1]: clear if drone altitude is cleanly BELOW z0 - 1.5m or ABOVE z1 + 1.5m!
int sentai_geom_fwd_hazard(float lx, float ly, float alt, float yaw,
                           float lookahead_m, float half_w_m,
                           float* dist_out, float* z0_out, float* z1_out) {
    if (!isfinite(lx) || !isfinite(ly) || !isfinite(alt) || !isfinite(yaw) ||
        !isfinite(lookahead_m) || !isfinite(half_w_m)) {
        return 0;
    }
    float cy = cosf(yaw), sy = sinf(yaw);
    float best_d = 999.0f, bz0 = 0.0f, bz1 = 0.0f;

    // Check Level 0 2.0m 3D voxels
    for (int i = 0; i < kNavCap; ++i) {
        const NavVoxel& v = s_nav[i];
        if (!v.used || !v.confirmed) continue;
        float z0 = static_cast<float>(v.gz * 2);
        if (z0 == 2.0f) z0 = 0.0f;
        float z1 = static_cast<float>((v.gz + 1) * 2);
        if (alt < z0 - 1.5f || alt > z1 + 2.0f) continue;  // CLEAR below bridge/canopy or above roof!
        float bn = v.gn * 2.0f + 1.0f - lx;
        float be = v.ge * 2.0f + 1.0f - ly;
        float pf = bn * cy + be * sy;
        float pr = -bn * sy + be * cy;
        if (pf >= 0.8f && pf <= lookahead_m && sentai_fabsf(pr) <= half_w_m) {
            if (pf < best_d) { best_d = pf; bz0 = z0; bz1 = z1; }
        }
    }
    // Check Level 1 0.5m landing hazards (when flying low)
    if (alt <= 8.0f) {
        for (int i = 0; i < kLandCap; ++i) {
            const LandCell& c = s_land[i];
            if (!is_land_haz(c)) continue;
            float z0 = c.z0_dm * 0.1f, z1 = c.z1_dm * 0.1f;
            if (alt < z0 - 1.0f || alt > z1 + 1.5f) continue;
            float bn = (c.gn + 0.5f) * 0.5f - lx;
            float be = (c.ge + 0.5f) * 0.5f - ly;
            float pf = bn * cy + be * sy;
            float pr = -bn * sy + be * cy;
            if (pf >= 0.6f && pf <= lookahead_m && sentai_fabsf(pr) <= half_w_m) {
                if (pf < best_d) { best_d = pf; bz0 = z0; bz1 = z1; }
            }
        }
    }
    if (best_d < 900.0f) {
        if (dist_out) *dist_out = best_d;
        if (z0_out) *z0_out = bz0;
        if (z1_out) *z1_out = bz1;
        return 1;
    }
    return 0;
}

// Unified SOTA Safe Pad Picker in C++ (<0.5 ms!):
// Checks Level 0 (2.0m macro), Level 1 (0.5m micro hazards), and optional extra TPU points,
// preferring INTERIOR verified-flat 1.5x1.5m discs on Level 1!
void sentai_geom_pick_pad(float cx, float cy, float max_r,
                          const float* extra_xy, int n_extra,
                          float* px_out, float* py_out, float* clr_out, float* zsurf_out) {
    if (!isfinite(cx) || !isfinite(cy) || !isfinite(max_r) || max_r < 0.0f) {
        if (px_out) *px_out = isfinite(cx) ? cx : 0.0f;
        if (py_out) *py_out = isfinite(cy) ? cy : 0.0f;
        if (clr_out) *clr_out = 0.0f;
        if (zsurf_out) *zsurf_out = s_z_surf;
        return;
    }
    if (!extra_xy || n_extra < 0) n_extra = 0;
    auto clr_at = [&](float px, float py) -> float {
        float md = 99.0f;
        for (int i = 0; i < n_extra; ++i) {
            float dn = px - extra_xy[2 * i], de = py - extra_xy[2 * i + 1];
            float d = sentai_sqrtf(dn * dn + de * de);
            if (d < md) md = d;
        }
        // EXP-s287: only the cells within kClrBoxCells of the point (the score saturates at 4.5 m); a scan
        // of the whole window per candidate would be 16384 cells x hundreds of candidates.
        constexpr int kClrBoxCells = 20;            // 10 m
        const int pn = floor_div_int(px, 0.5f), pe = floor_div_int(py, 0.5f);
        for (int gn = pn - kClrBoxCells; gn <= pn + kClrBoxCells; ++gn) {
            for (int ge = pe - kClrBoxCells; ge <= pe + kClrBoxCells; ++ge) {
                const LandCell* c = land_find(static_cast<int16_t>(gn), static_cast<int16_t>(ge));
                if (!c || !is_land_haz(*c)) continue;
                float dn = px - (c->gn + 0.5f) * 0.5f;
                float de = py - (c->ge + 0.5f) * 0.5f;
                float d = sentai_sqrtf(dn * dn + de * de) - 0.25f;
                if (d < 0.0f) d = 0.0f;
                if (d < md) md = d;
            }
        }
        for (int i = 0; i < kNavCap; ++i) {
            const NavVoxel& v = s_nav[i];
            if (!v.used || !v.confirmed) continue;
            // Avoid ANY macro voxel touching ground/low-to-mid airspace (gz*2 <= 8m -> catches 7.9m lampposts/trees!)
            if (v.gz > 4) continue;
            float dn = px - (v.gn * 2.0f + 1.0f);
            float de = py - (v.ge * 2.0f + 1.0f);
            float d = sentai_sqrtf(dn * dn + de * de) - 1.0f;
            if (d < 0.0f) d = 0.0f;
            if (d < md) md = d;
        }
        return md;
    };

    float best_x = cx, best_y = cy, best_sc = -1e9f, best_clr = 9.9f, best_zs = s_z_surf;
    int flat_cands = 0;
    for (int i = 0; i < kLandCap; ++i) {
        const LandCell& c = s_land[i];
        if (!is_land_flat(c)) continue;
        float px = (c.gn + 0.5f) * 0.5f;
        float py = (c.ge + 0.5f) * 0.5f;
        float r = sentai_sqrtf((px - cx) * (px - cx) + (py - cy) * (py - cy));
        if (r > max_r + 1.5f) continue;
        flat_cands++;
        float md = clr_at(px, py);
        // JPL UNKNOWN != FREE: inspect full 5x5 circular ring (r <= 1.2m) around pad candidate!
        int flat_core = 0, flat_ring = 0, unk_core = 0, unk_ring = 0;
        for (int dn = -2; dn <= 2; ++dn) {
            for (int de = -2; de <= 2; ++de) {
                int d2 = dn * dn + de * de;
                if (d2 > 5) continue;  // circular radius <= 1.12m (21 cells)
                LandCell* nb = land_find(c.gn + dn, c.ge + de);
                bool is_f = (nb && nb->flat_votes >= 2 && nb->obs_votes == 0);
                bool is_h = (nb && is_land_haz(*nb));
                if (d2 <= 2) {  // inner 3x3 core (r <= 0.7m)
                    if (is_f) flat_core++;
                    else if (!is_h) unk_core++;
                } else {        // outer ring (0.7m < r <= 1.12m)
                    if (is_f) flat_ring++;
                    else if (!is_h) unk_ring++;
                }
            }
        }
        // Strictly prefer interior verified-flat discs; heavily penalize any adjacent UNKNOWN void!
        float sc = ((md < 4.5f) ? md : 4.5f)
                 + 0.34f * flat_core + 0.14f * flat_ring
                 - 0.90f * unk_core  - 0.18f * unk_ring
                 - 0.03f * r;
        if (sc > best_sc) {
            best_sc = sc; best_x = px; best_y = py; best_clr = md;
            best_zs = c.zsurf_dm * 0.1f;
        }
    }

    if (flat_cands < 6) {
        static const float radii[4] = {0.0f, 2.0f, 3.8f, 5.4f};
        static const int nangs[4] = {1, 8, 12, 12};
        best_sc = -1e9f;
        for (int ri = 0; ri < 4; ++ri) {
            float r = (radii[ri] < max_r) ? radii[ri] : max_r;
            for (int k = 0; k < nangs[ri]; ++k) {
                float ang = kTwoPi * k / nangs[ri];
                float px = cx + r * cosf(ang);
                float py = cy + r * sinf(ang);
                float md = clr_at(px, py);
                float sc = ((md < 6.0f) ? md : 6.0f) - 0.08f * r;
                if (sc > best_sc) { best_sc = sc; best_x = px; best_y = py; best_clr = md; }
            }
        }
    }

    if (px_out) *px_out = best_x;
    if (py_out) *py_out = best_y;
    if (clr_out) *clr_out = (best_clr > 9.9f) ? 9.9f : best_clr;
    if (zsurf_out) *zsurf_out = best_zs;
}

// EXP-s287: conservative landing-site choice as in the published pipelines (Johnson 2005, Forster 2015,
// Schoppmann 2021): only a cell that is verified flat AND recently observed is free; unknown, stale and
// obstacle cells are all unsafe.  The site is the free cell within max_r whose distance to the nearest
// unsafe cell is largest (ties: closest to the requested centre).  Returns 1 and the verified clearance
// (metres, to the edge of the nearest unsafe cell, capped at kPadBoxCells / 2) or 0 when no free cell exists.
#ifndef SENTAI_PAD_STALE_S
#define SENTAI_PAD_STALE_S kLandStaleS
#endif
int sentai_geom_pick_pad_safe(float cx, float cy, float max_r,
                              float* px_out, float* py_out, float* clr_out, float* zsurf_out) {
    if (!isfinite(cx) || !isfinite(cy) || !isfinite(max_r) || max_r <= 0.0f) {
        if (px_out) *px_out = isfinite(cx) ? cx : 0.0f;
        if (py_out) *py_out = isfinite(cy) ? cy : 0.0f;
        if (clr_out) *clr_out = 0.0f;
        if (zsurf_out) *zsurf_out = s_z_surf;
        return 0;
    }
    constexpr int kPadBoxCells = 8;                 // clearance is searched up to 4 m
    constexpr int kPadMaxHalf = 24;                 // candidates within 12 m of the centre at most
    auto is_free = [](const LandCell* c) -> bool {
        return c && is_land_flat(*c) && static_cast<uint16_t>(s_now_s - c->seen_s) <= SENTAI_PAD_STALE_S;
    };
    int half = static_cast<int>(max_r * 2.0f) + 1;
    if (half > kPadMaxHalf) half = kPadMaxHalf;
    const int cn = floor_div_int(cx, 0.5f), ce = floor_div_int(cy, 0.5f);
    float best_clr = -1.0f, best_r = 0.0f, bx = cx, by = cy, bzs = s_z_surf;
    for (int gn = cn - half; gn <= cn + half; ++gn) {
        for (int ge = ce - half; ge <= ce + half; ++ge) {
            const LandCell* c = land_find(static_cast<int16_t>(gn), static_cast<int16_t>(ge));
            if (!is_free(c)) continue;
            const float px = (gn + 0.5f) * 0.5f, py = (ge + 0.5f) * 0.5f;
            const float r = sentai_sqrtf((px - cx) * (px - cx) + (py - cy) * (py - cy));
            if (r > max_r) continue;
            int best_d2 = (kPadBoxCells + 1) * (kPadBoxCells + 1);
            for (int dn = -kPadBoxCells; dn <= kPadBoxCells; ++dn) {
                for (int de = -kPadBoxCells; de <= kPadBoxCells; ++de) {
                    const int d2 = dn * dn + de * de;
                    if (d2 >= best_d2) continue;
                    if (!is_free(land_find(static_cast<int16_t>(gn + dn), static_cast<int16_t>(ge + de)))) best_d2 = d2;
                }
            }
            float clr = sentai_sqrtf(static_cast<float>(best_d2)) * 0.5f - 0.25f;
            if (clr < 0.0f) clr = 0.0f;
            if (clr > best_clr + 0.01f || (clr > best_clr - 0.01f && r < best_r)) {
                best_clr = clr; best_r = r; bx = px; by = py; bzs = c->zsurf_dm * 0.1f;
            }
        }
    }
    if (px_out) *px_out = bx;
    if (py_out) *py_out = by;
    if (clr_out) *clr_out = (best_clr < 0.0f) ? 0.0f : best_clr;
    if (zsurf_out) *zsurf_out = bzs;
    return (best_clr >= 0.0f) ? 1 : 0;
}

// JPL 8-sector (45 deg) Verified Landing Zone Coverage Audit:
// A sector is verified ONLY if >= 6 cells (0.5m) inside r <= max_r have been actually observed (flat or obs).
int sentai_geom_land_cov(float cx, float cy, float max_r,
                         uint8_t* mask_out, int* verified_cells_out, float* miss_deg_out) {
    if (!isfinite(cx) || !isfinite(cy) || !isfinite(max_r) || max_r <= 0.0f) {
        if (mask_out) *mask_out = 0;
        if (verified_cells_out) *verified_cells_out = 0;
        if (miss_deg_out) *miss_deg_out = -1.0f;
        return 0;
    }
    int sec_cnt[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    int tot_ver = 0;
    float mr2 = max_r * max_r;
    for (int i = 0; i < kLandCap; ++i) {
        const LandCell& c = s_land[i];
        if (!c.used) continue;
        if (!is_land_haz(c) && !is_land_flat(c)) continue;
        float dn = (c.gn + 0.5f) * 0.5f - cx;
        float de = (c.ge + 0.5f) * 0.5f - cy;
        float r2 = dn * dn + de * de;
        if (r2 > mr2 || r2 < 0.25f) continue;
        float ang = atan2f(de, dn);
        if (ang < 0.0f) ang += kTwoPi;
        int s = static_cast<int>(ang * (8.0f / kTwoPi)) & 7;
        sec_cnt[s]++;
        tot_ver++;
    }
    uint8_t mask = 0;
    int cov = 0;
    int first_miss = -1;
    int min_cnt = 999999;
    for (int s = 0; s < 8; ++s) {
        if (sec_cnt[s] >= 6) {
            mask |= static_cast<uint8_t>(1u << s);
            cov++;
        } else if (sec_cnt[s] < min_cnt) {
            min_cnt = sec_cnt[s];
            first_miss = s;
        }
    }
    if (mask_out) *mask_out = mask;
    if (verified_cells_out) *verified_cells_out = tot_ver;
    if (miss_deg_out) *miss_deg_out = (first_miss >= 0) ? ((first_miss + 0.5f) * 45.0f) : -1.0f;
    return cov;
}

}  // extern "C"

// EXP-s287: seconds since cell (gn, ge) was last observed; -1 = no such cell in the window.
int sentai_geom_land_age_s(int16_t gn, int16_t ge) {
    const LandCell* c = land_find(gn, ge);
    return c ? static_cast<int>(static_cast<uint16_t>(s_now_s - c->seen_s)) : -1;
}
