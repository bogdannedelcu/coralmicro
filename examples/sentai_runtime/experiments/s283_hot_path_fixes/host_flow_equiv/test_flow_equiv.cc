// EXP-s283 host equivalence test: drives flow_phase_corr.cc (SIM build, FFTW shim) with a fixed
// pseudo-random moving scene through compute_at on several pipes, set_anchor and
// compute_against_anchor, and prints every result.  run.sh builds it against the old and the new
// source and diffs the two outputs.
#include <cstdint>
#include <cstdio>
extern "C" {
void sentai_flow_phase_corr_compute_at(int, const uint8_t*, int*, int*, uint8_t*);
void sentai_flow_phase_corr_set_anchor(int, const uint8_t*);
void sentai_flow_phase_corr_compute_against_anchor(int, const uint8_t*, int*, int*, uint8_t*);
void sentai_flow_phase_corr_reset(void);
}
static uint8_t world[200][260];
static uint32_t rng = 12345u;
static uint32_t rnd() { rng = rng * 1664525u + 1013904223u; return rng >> 8; }
static void frame(int ox, int oy, uint8_t* g) {
  for (int y = 0; y < 60; ++y)
    for (int x = 0; x < 80; ++x) g[y * 80 + x] = (uint8_t)(world[oy + y][ox + x] + (rnd() & 3u));
}
int main() {
  for (auto& row : world) for (auto& v : row) v = (uint8_t)(rnd() & 0xFFu);
  for (int y = 1; y < 199; ++y)   // smooth a little so that sub-pixel peaks are meaningful
    for (int x = 1; x < 259; ++x) world[y][x] = (uint8_t)((world[y][x] + world[y][x - 1] + world[y - 1][x] + world[y + 1][x]) / 4);
  uint8_t g[80 * 60]; int dx, dy; uint8_t c;
  for (int round = 0; round < 2; ++round) {
    sentai_flow_phase_corr_reset();
    int ox = 60, oy = 60;
    for (int i = 0; i < 400; ++i) {
      ox += (int)(rnd() % 7u) - 3; oy += (int)(rnd() % 5u) - 2;
      if (ox < 2) ox = 2; if (ox > 170) ox = 170; if (oy < 2) oy = 2; if (oy > 130) oy = 130;
      frame(ox, oy, g);
      const int pipe = i % 3;
      dx = dy = -777; c = 0;
      if (i % 50 == 20) { sentai_flow_phase_corr_set_anchor(4, g); printf("%d anchor\n", i); }
      if (i > 20 && (i % 5) == 0) {
        sentai_flow_phase_corr_compute_against_anchor(4, g, &dx, &dy, &c);
        printf("%d anc %d %d %u\n", i, dx, dy, (unsigned)c);
      }
      if (i == 150) {  // a flat frame: exercises the degraded / low-energy path
        for (auto& v : g) v = 128;
      }
      sentai_flow_phase_corr_compute_at(pipe, g, &dx, &dy, &c);
      printf("%d p%d %d %d %u\n", i, pipe, dx, dy, (unsigned)c);
    }
  }
  return 0;
}
