// EXP-s280: host reproduction of the ground stress sequence (static frames, simulated motion) for sanitizers.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include "sentai_geom.h"
static uint8_t g_img[2][4800];
static uint32_t g_seq = 0;
extern "C" int sentai_prep_copy_cam_gray(int cam_id, uint8_t* out, uint32_t* seq_out) {
    if (cam_id < 0 || cam_id > 1) return -1;
    memcpy(out, g_img[cam_id], 4800);
    if (seq_out) *seq_out = g_seq;
    return 0;
}
int main(int argc, char** argv) {
    const int mask = (argc > 1) ? atoi(argv[1]) : 3;
    const int n = (argc > 2) ? atoi(argv[2]) : 3000;
    srand(1);
    for (int c = 0; c < 2; ++c) for (int i = 0; i < 4800; ++i) g_img[c][i] = static_cast<uint8_t>(40 + rand() % 120);
    sentai_geom_clear();
    uint32_t t = 1000;
    for (int k = 1; k <= n; ++k) {
        g_seq++;
        if ((k % 7) == 0) for (int c = 0; c < 2; ++c) for (int i = 0; i < 4800; i += 3) g_img[c][i] = static_cast<uint8_t>(40 + rand() % 120);
        int h0 = 0, h1 = 0; float va = 0, zs = 0;
        sentai_geom_step(7.5f, 0.547f * k, 0.0f, 0.0f, -0.0729f * (k & 1), 0.0f, t, mask, &h0, &h1, &va, &zs);
        t += 60;
        if ((k % 5) == 0) {                         // what LinkTxTask and the REPL do in parallel
            uint16_t cid = 0; sentai_geom_aabb_t boxes[48];
            sentai_geom_pop_dirty_chunk(&cid, boxes, 48);
            sentai_geom_stats_t st; sentai_geom_stats(&st);
        }
    }
    sentai_geom_stats_t st; sentai_geom_stats(&st);
    printf("done mask=%d n=%d nav=%d haz=%d flat=%d\n", mask, n, st.nav_cols, st.land_haz, st.land_flat);
    return 0;
}
