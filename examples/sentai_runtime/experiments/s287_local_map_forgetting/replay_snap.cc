// EXP-s287: host replay of sentai_geom.cc that dumps the whole land-cell table after EVERY frame, so that
// the map can be scored against the truth snapshot taken at the same moment (time-resolved evaluation).
// Input: the replay_lowalt.bin format of s280/eval_occupancy.py.  Output: "FRAME i" then "CELL gn ge cls
// res_n res_mean obs_votes flat_votes" lines.   Usage: replay_snap <binfile> [dt_ms=830 [jump_at_frame jump_m]]
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "sentai_geom.h"

static uint8_t g_cam[2][4800];
static uint32_t g_seq[2] = {0, 0};
extern "C" int sentai_prep_copy_cam_gray(int cam_id, uint8_t* out, uint32_t* seq_out) {
    if (cam_id < 0 || cam_id > 1) return -1;
    memcpy(out, g_cam[cam_id], 4800);
    if (seq_out) *seq_out = g_seq[cam_id];
    return 0;
}

int main(int argc, char** argv) {
    if (argc < 2) { fprintf(stderr, "usage: %s <binfile> [dt_ms]\n", argv[0]); return 1; }
    FILE* f = fopen(argv[1], "rb");
    if (!f) { perror("fopen"); return 1; }
    const uint32_t dt_ms = (argc > 2) ? static_cast<uint32_t>(atoi(argv[2])) : 830u;
    const int jump_at = (argc > 3) ? atoi(argv[3]) : -1;       // from this frame on, shift north by jump_m
    const float jump_m = (argc > 4) ? static_cast<float>(atof(argv[4])) : 0.0f;
    float jump = 0.0f;
    int32_t n = 0;
    if (fread(&n, 4, 1, f) != 1) return 2;
    sentai_geom_clear();
    uint32_t t_ms = 1000;
    for (int i = 0; i < n; ++i) {
        float pose[6];
        if (fread(pose, 4, 6, f) != 6) break;
        if (fread(g_cam[0], 1, 4800, f) != 4800) break;
        if (fread(g_cam[1], 1, 4800, f) != 4800) break;
        g_seq[0]++; g_seq[1]++;
        if (jump_at >= 0 && i >= jump_at) { jump = jump_m; pose[1] += jump; }   // window-move test
        int hc0 = 0, hc1 = 0; float vagl = 0, zs = 0;
        sentai_geom_step(pose[0], pose[1], pose[2], pose[3], pose[4], pose[5], t_ms, 3, &hc0, &hc1, &vagl, &zs);
        t_ms += dt_ms;
        printf("FRAME %d\n", i);
        {   // landing pad and forward hazard as the mission script would ask for them at this pose
            float px = 0, py = 0, clr = 0, zs2 = 0, hd = 0, hz0 = 0, hz1 = 0;
            sentai_geom_pick_pad(pose[1], pose[2], 6.0f, nullptr, 0, &px, &py, &clr, &zs2);
            const int hz = sentai_geom_fwd_hazard(pose[1], pose[2], pose[0], pose[3], 8.0f, 1.0f, &hd, &hz0, &hz1);
#ifdef REPLAY_PAD_SAFE
            { float sx = 0, sy = 0, sc = 0, sz = 0;
              const int ok = sentai_geom_pick_pad_safe(pose[1], pose[2], 6.0f, &sx, &sy, &sc, &sz);
              printf("PAD2 %d %.2f %.2f %.2f\n", ok, sx - jump, sy, sc); }
#endif
            printf("PAD %.2f %.2f %.2f | HAZ %d %.2f\n", px - jump, py, (clr > 10.0f) ? 99.0f : clr, hz, hz ? hd : 0.0f);
        }
        int cur = 0;
        for (int guard = 0; guard < 70000; ++guard) {
            int16_t gn = 0, ge = 0; uint16_t rn = 0, rm = 0, ov = 0, fv = 0;
            const int cls = sentai_geom_dbg_land_next(&cur, &gn, &ge, &rn, &rm, &ov, &fv);
            if (cls < 0) break;
            printf("CELL %d %d %d %u %u %u %u\n", gn, ge, cls, rn, rm, ov, fv);
        }
    }
    fclose(f);
    return 0;
}
