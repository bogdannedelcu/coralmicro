// Host bit-for-bit 1:1 replay harness for sentai_geom.cc on real saved 58eb datasets!
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <cstdint>
#include <vector>

#include "sentai_geom.h"

static uint8_t g_fake_cam[2][4800];
static uint32_t g_fake_seq[2] = {0, 0};

extern "C" int sentai_prep_copy_cam_gray(int cam_id, uint8_t* out_80x60, uint32_t* seq_out) {
    if (cam_id < 0 || cam_id > 1) return -1;
    memcpy(out_80x60, g_fake_cam[cam_id], 4800);
    if (seq_out) *seq_out = g_fake_seq[cam_id];
    return 0;
}

static void feed_frame(int cam_id, const uint8_t* img) {
    memcpy(g_fake_cam[cam_id], img, 4800);
    g_fake_seq[cam_id]++;
}

// Protocol via stdin binary or file paths:
//   mode "lowalt": reads N frames of (alt, lx, ly, yaw, pitch, roll, c0[4800], c1[4800])
//   mode "helix" : reads N1 t1 frames + N2 t2 frames of (alt, lx, ly, yaw, pitch, roll, c1[4800])
int main(int argc, char** argv) {
    if (argc < 3) {
        fprintf(stderr, "Usage: %s <lowalt|helix> <binfile>\n", argv[0]);
        return 1;
    }
    FILE* f = fopen(argv[2], "rb");
    if (!f) { perror("fopen"); return 1; }
    sentai_geom_clear();

    if (strcmp(argv[1], "lowalt") == 0) {
        int32_t n = 0;
        if (fread(&n, 4, 1, f) != 1) return 2;
        uint32_t t_ms = 1000;
        const uint32_t dt_ms = (argc > 3) ? static_cast<uint32_t>(atoi(argv[3])) : 900u;
        int tot_c0 = 0, tot_c1 = 0;
        for (int i = 0; i < n; ++i) {
            float pose[6];
            uint8_t c0[4800], c1[4800];
            if (fread(pose, 4, 6, f) != 6) break;
            if (fread(c0, 1, 4800, f) != 4800) break;
            if (fread(c1, 1, 4800, f) != 4800) break;
            feed_frame(0, c0);
            feed_frame(1, c1);
            int hc0 = 0, hc1 = 0;
            float vagl = 0, zs = 0;
            sentai_geom_step(pose[0], pose[1], pose[2], pose[3], pose[4], pose[5],
                             t_ms, 3, &hc0, &hc1, &vagl, &zs);
            tot_c0 += hc0; tot_c1 += hc1;
            t_ms += dt_ms;
        }
        sentai_geom_stats_t st{};
        sentai_geom_stats(&st);
        printf("RESPAIRS %u %u\n", sentai_geom_resid_pairs(0), sentai_geom_resid_pairs(1));
        int cur = 0;
        for (int guard = 0; guard < 4096; ++guard) {
            int16_t gn = 0, ge = 0; uint16_t rn = 0, rm = 0, ov = 0, fv = 0;
            const int cls = sentai_geom_dbg_land_next(&cur, &gn, &ge, &rn, &rm, &ov, &fv);
            if (cls < 0) break;
            printf("CELL %d %d %d %u %u %u %u\n", gn, ge, cls, rn, rm, ov, fv);
        }
        printf("STATS pairs=%u/%u nav=%d lh=%d lf=%d hc0=%d hc1=%d\n", st.pairs_c0, st.pairs_c1, st.nav_cols, st.land_haz, st.land_flat, tot_c0, tot_c1);
    } else if (strcmp(argv[1], "helix") == 0) {
        int32_t n1 = 0, n2 = 0;
        if (fread(&n1, 4, 1, f) != 1 || fread(&n2, 4, 1, f) != 1) return 2;
        for (int i = 0; i < n1; ++i) {
            float pose[6]; uint8_t c1[4800];
            if (fread(pose, 4, 6, f) != 6 || fread(c1, 1, 4800, f) != 4800) break;
            feed_frame(1, c1);
            sentai_geom_hx_push(0, pose[0], pose[3], pose[1], pose[2], pose[4], pose[5], nullptr);
        }
        for (int i = 0; i < n2; ++i) {
            float pose[6]; uint8_t c1[4800];
            if (fread(pose, 4, 6, f) != 6 || fread(c1, 1, 4800, f) != 4800) break;
            feed_frame(1, c1);
            sentai_geom_hx_push(1, pose[0], pose[3], pose[1], pose[2], pose[4], pose[5], nullptr);
        }
        int tot_nv = 0, tot_raw = 0;
        for (int i = 0; i < n2; ++i) {
            int nv = 0; float dy = 0;
            tot_raw += sentai_geom_hx_solve_step(i, &nv, &dy);
            tot_nv += nv;
        }
        sentai_geom_stats_t st{};
        sentai_geom_stats(&st);
        printf("STATS raw=%d new_vox=%d nav=%d\n", tot_raw, tot_nv, st.nav_cols);
    }
    fclose(f);

    // Dump all merged chunks via exact sentai_geom_all_chunks_next()
    int cursor = 0;
    while (true) {
        uint16_t cid = 0;
        sentai_geom_aabb_t boxes[128];
        int nb = sentai_geom_all_chunks_next(&cursor, &cid, boxes, 128);
        if (nb < 0) break;
        for (int i = 0; i < nb; ++i) {
            printf("BOX %u %.1f %.1f %.1f %.1f %.1f %.1f %u\n",
                   cid, boxes[i].x0_dm * 0.1f, boxes[i].y0_dm * 0.1f, boxes[i].z0_dm * 0.1f,
                   boxes[i].dx_dm * 0.1f, boxes[i].dy_dm * 0.1f, boxes[i].dz_dm * 0.1f, boxes[i].cls);
        }
    }
    return 0;
}
