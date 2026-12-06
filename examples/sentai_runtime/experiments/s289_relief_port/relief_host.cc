// EXP-s289 host harness for sentai_relief: feeds a recorded flight (frames at 160x120 + poses) through the
// module exactly as the board task will, writes the height histogram and prints stats and timing.
// Input file (written by relief_run.py): int32 n, float32 n0, e0, then n records of 6 float32 (n, e, alt,
// roll, pitch, yaw) + 19200 bytes.   Usage: relief_host <in.bin> <out_hist.bin> [ku kv u_off v_off]
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "../../sentai_relief.h"

int main(int argc, char** argv) {
    if (argc < 3) { fprintf(stderr, "usage: relief_host <in.bin> <out_hist.bin> [ku kv u_off v_off]\n"); return 2; }
    FILE* f = fopen(argv[1], "rb");
    if (f == nullptr) { perror("open input"); return 1; }
    int32_t n = 0; float org[2] = {0, 0};
    if (fread(&n, 4, 1, f) != 1 || fread(org, 4, 2, f) != 2 || n <= 0 || n > 100000) { fprintf(stderr, "bad header\n"); return 1; }
    std::vector<uint64_t> arena((sentai_relief_arena_bytes() + 7) / 8);
    int rc = sentai_relief_init(arena.data(), arena.size() * 8, org[0], org[1]);
    if (rc != SENTAI_RELIEF_OK) { fprintf(stderr, "init failed %d\n", rc); return 1; }
    if (argc >= 7) {
        rc = sentai_relief_set_camera(strtof(argv[3], nullptr), strtof(argv[4], nullptr), strtof(argv[5], nullptr), strtof(argv[6], nullptr));
        if (rc != SENTAI_RELIEF_OK) { fprintf(stderr, "set_camera failed %d\n", rc); return 1; }
    }
    std::vector<uint8_t> img(SENTAI_RELIEF_W * SENTAI_RELIEF_H);
    double t_sum = 0.0, t_max = 0.0; int n_key = 0, errors = 0;
    for (int i = 0; i < n - 25; ++i) {
        float p[6];
        if (fread(p, 4, 6, f) != 6 || fread(img.data(), 1, img.size(), f) != img.size()) { fprintf(stderr, "short read at %d\n", i); return 1; }
        const sentai_relief_pose_t pose = {p[0], p[1], p[2], p[3], p[4], p[5]};
        const auto t0 = std::chrono::steady_clock::now();
        rc = sentai_relief_push(img.data(), &pose);
        const double dt = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        if (rc < 0) ++errors;
        if (dt > 0.2) { t_sum += dt; ++n_key; if (dt > t_max) t_max = dt; }
    }
    fclose(f);
    sentai_relief_stats_t st;
    if (sentai_relief_get_stats(&st) != SENTAI_RELIEF_OK) return 1;
    printf("arena %zu bytes | frames %u keyframes %u (no neighbours %u, no corners %u) | pairs %u used of %u (lk %u, plane %u, scale %u) | "
           "points %u (off grid %u) | candidate overflow %u | errors %d | host: %.2f ms per solved keyframe, max %.2f ms\n",
           sentai_relief_arena_bytes(), st.frames, st.keyframes, st.key_no_nb, st.key_no_corners, st.pairs_used, st.pairs_tried,
           st.pairs_lk_fail, st.pairs_h_fail, st.pairs_scale_fail, st.points, st.points_off_grid, st.cand_overflow, errors,
           n_key ? t_sum / n_key : 0.0, t_max);
    FILE* o = fopen(argv[2], "wb");
    if (o == nullptr) { perror("open output"); return 1; }
    const size_t nb = (size_t)SENTAI_RELIEF_GRID * SENTAI_RELIEF_GRID * SENTAI_RELIEF_BINS;
    const bool ok = fwrite(sentai_relief_hist(), 1, nb, o) == nb;
    fclose(o);
    return ok ? 0 : 1;
}
