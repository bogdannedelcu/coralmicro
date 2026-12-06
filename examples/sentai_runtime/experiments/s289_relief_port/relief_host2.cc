// EXP-s289 host harness, two cameras into one map: the nadir camera and the forward camera (resampled by
// sentai_relief_rectify_fwd) go through sentai_relief in time order, each with its own context.
// Input (relief_run2.py): int32 n; float32 n0, e0, model[8], f0, f1, cam0 ku kv u_off v_off, max_dyaw;
// then n records: uint8 cam, 6 float32 pose (n, e, alt, roll, pitch, yaw), image (cam 0: 160x120 already
// averaged; cam 1: 320x240 raw).  Output: the height histogram.  Build:
//   g++ -O2 -Wall -Wextra -Werror -std=c++17 -o relief_host2 relief_host2.cc ../../sentai_relief.cc
#include <string>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include "../../sentai_relief.h"

int main(int argc, char** argv) {
    if (argc < 3) { fprintf(stderr, "usage: relief_host2 <in.bin> <out_hist.bin> [cams: 0, 1 or 2 = both]\n"); return 2; }
    const int use = argc > 3 ? atoi(argv[3]) : 2;
    FILE* f = fopen(argv[1], "rb");
    if (f == nullptr) { perror("open input"); return 1; }
    int32_t n = 0; float hd[17];
    if (fread(&n, 4, 1, f) != 1 || fread(hd, 4, 17, f) != 17 || n <= 0 || n > 200000) { fprintf(stderr, "bad header\n"); return 1; }
    const float* model = hd + 2; const float f0 = hd[10], f1 = hd[11];
    std::vector<uint64_t> a0((sentai_relief_arena_bytes() + 7) / 8), a1((sentai_relief_arena_bytes() + 7) / 8);
    if (sentai_relief_init(a0.data(), a0.size() * 8, hd[0], hd[1]) != SENTAI_RELIEF_OK) return 1;
    std::vector<uint64_t> ad((sentai_relief_dense_bytes() + 7) / 8);
    if (getenv("DENSE") != nullptr && atoi(getenv("DENSE")) != 0 && sentai_relief_set_dense(ad.data(), ad.size() * 8) != SENTAI_RELIEF_OK) return 1;   // DENSE=1: dense obstacle evidence on
    if (sentai_relief_set_camera(hd[12], hd[13], hd[14], hd[15]) != SENTAI_RELIEF_OK) return 1;
    float ku, kv, uo;
    sentai_relief_fwd_view(f0, f1, &ku, &kv, &uo);
    if (sentai_relief_add_camera(a1.data(), a1.size() * 8) != SENTAI_RELIEF_OK || sentai_relief_select(1) != SENTAI_RELIEF_OK) return 1;
    if (sentai_relief_set_camera(ku, kv, uo, 0.0f) != SENTAI_RELIEF_OK || sentai_relief_set_max_yaw_change(hd[16]) != SENTAI_RELIEF_OK) return 1;
    std::vector<uint8_t> raw(320 * 240), img(SENTAI_RELIEF_W * SENTAI_RELIEF_H);
    double t_sum[2] = {0, 0}, t_rect = 0; int n_key[2] = {0, 0}, n_rect = 0, errors = 0;
    for (int i = 0; i < n; ++i) {
        uint8_t cam; float p[6];
        if (fread(&cam, 1, 1, f) != 1 || cam > 1 || fread(p, 4, 6, f) != 6) { fprintf(stderr, "short read at %d\n", i); return 1; }
        const size_t sz = cam == 0 ? img.size() : raw.size();
        if (fread(cam == 0 ? img.data() : raw.data(), 1, sz, f) != sz) { fprintf(stderr, "short image at %d\n", i); return 1; }
        if (use != 2 && use != cam) continue;
        sentai_relief_pose_t pose = {p[0], p[1], p[2], p[3], p[4], p[5]};
        if (cam == 1) {
            const auto t0 = std::chrono::steady_clock::now();
            sentai_relief_rectify_fwd(raw.data(), pose.roll, pose.pitch, model, f0, f1, img.data());
            t_rect += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(); ++n_rect;
            pose.roll = 0.0f; pose.pitch = 0.0f;
        }
        if (sentai_relief_select(cam) != SENTAI_RELIEF_OK) return 1;
        const auto t0 = std::chrono::steady_clock::now();
        const int rc = sentai_relief_push(img.data(), &pose);
        const double dt = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        if (rc < 0) ++errors;
        if (dt > 0.2) { t_sum[cam] += dt; ++n_key[cam]; }
    }
    fclose(f);
    for (int cam = 0; cam < 2; ++cam) {
        sentai_relief_stats_t st;
        if (sentai_relief_select(cam) != SENTAI_RELIEF_OK || sentai_relief_get_stats(&st) != SENTAI_RELIEF_OK) return 1;
        printf("cam %d: frames %u keyframes %u | pairs %u used of %u (lk %u, plane %u, scale %u) | points %u | %.2f ms per keyframe\n", cam, st.frames,
               st.keyframes, st.pairs_used, st.pairs_tried, st.pairs_lk_fail, st.pairs_h_fail, st.pairs_scale_fail, st.points, n_key[cam] ? t_sum[cam] / n_key[cam] : 0.0);
        printf("cam %d: heading error seen in the image %.2f deg over %u pairs, correction at the end %.2f deg\n", cam, st.yaw_err_n ? 57.29578 * st.yaw_err_sum / st.yaw_err_n : 0.0, st.yaw_err_n, 57.29578 * st.yaw_off);
        {
            const double n = st.lag_n, den = n * st.lag_skk - (double)st.lag_sk * st.lag_sk;
            printf("cam %d: along-track offset of the pose %.3f m (slope of heading error on curvature, %u pairs)\n", cam, den > 1e-9 ? (n * st.lag_ske - (double)st.lag_sk * st.lag_se) / den : 0.0, st.lag_n);
        }
    }
    printf("forward view resampling %.2f ms per frame | errors %d\n", n_rect ? t_rect / n_rect : 0.0, errors);
    {
        float pn = 0.0f, pe = 0.0f; int safe = 0;
        const int side = sentai_relief_pick_pad(hd[0] + 32.0f, hd[1] + 32.0f, &pn, &pe);   // reference: the grid centre
        for (int i = 0; i < SENTAI_RELIEF_GRID; ++i) for (int j = 0; j < SENTAI_RELIEF_GRID; ++j) safe += sentai_relief_cell_safe(i, j);
        printf("landing pad: side %.1f m at north %.2f east %.2f | safe cells %d\n", side * 0.5, pn, pe, safe);
    }
    FILE* o = fopen(argv[2], "wb");
    if (o == nullptr) { perror("open output"); return 1; }
    const size_t nb = (size_t)SENTAI_RELIEF_GRID * SENTAI_RELIEF_GRID * SENTAI_RELIEF_BINS;
    const bool ok = fwrite(sentai_relief_hist(), 1, nb, o) == nb;
    fclose(o);
    // dense ground-consistency evidence: per cell float mean, float count -> <out>.res
    std::string rp = std::string(argv[2]) + ".res";
    FILE* q = fopen(rp.c_str(), "wb");
    if (q == nullptr) { perror("open residual output"); return 1; }
    for (int i = 0; i < SENTAI_RELIEF_GRID; ++i)
        for (int j = 0; j < SENTAI_RELIEF_GRID; ++j) {
            float v[2] = {0.0f, 0.0f}; int n = 0;
            (void)sentai_relief_residual(i, j, &v[0], &n); v[1] = (float)n;
            if (fwrite(v, 4, 2, q) != 2) { fclose(q); return 1; }
        }
    fclose(q);
    return ok ? 0 : 1;
}
