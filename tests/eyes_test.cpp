// Draws every mood, and a blink, with the firmware's own eye code: eyes.ppm (tests/run.sh makes it).
#include <cstdio>
#include <vector>

#include "../firmware/tiny-snappy/eye-shape.h"

int main() {
  const int N = sizeof(MOODS) / sizeof(MOODS[0]), R = 56, IN = 14, W = 2 * EYE_PX + 20, H = EYE_PX + 10, COLS = 4;
  const int opens[] = {48, 24, 0};
  int cells = N + 3, rows = (cells + COLS - 1) / COLS, bad = 0;
  std::vector<uint8_t> px(W * COLS * H * rows * 3, 60);
  for (int k = 0; k < cells; k++)
    for (int side = 0; side < 2; side++) {
      const Mood* m = &MOODS[k < N ? k : 0];
      bool viewerRight = side == 0;
      EyePose e = placeEye(R, IN, m->dx, m->dy, m, k < N ? 64 : opens[k - N], viewerRight);
      int lit = 0, off = 0;
      for (int y = 0; y < EYE_PX; y++) {
        Row r = eyeRow(e, y);
        for (int x = 0; x < EYE_PX; x++) {
          int v = lit16(r, x), d = (x - 80) * (x - 80) + (y - 80) * (y - 80);
          lit += v > 8;
          off += v > 8 && d > 81 * 81;
          uint8_t* p = &px[(((k / COLS) * H + y) * W * COLS + (k % COLS) * W + (viewerRight ? EYE_PX + 5 : 0) + x) * 3];
          if (d > 6400) continue;
          p[0] = 0x3F * v / 16; p[1] = 0xE8 * v / 16; p[2] = 255 * v / 16;
        }
      }
      if (!lit || off > 20) { bad++; printf("FAIL %s: %d dots lit, %d of them off the round screen\n", m->name, lit, off); }
    }
  FILE* f = fopen("build/eyes.ppm", "wb");
  fprintf(f, "P6 %d %d 255\n", W * COLS, H * rows);
  fwrite(px.data(), 1, px.size(), f);
  fclose(f);
  if (!bad) printf("eyes: %d moods drawn, all on the round screens\n", N);
  return bad ? 1 : 0;
}
