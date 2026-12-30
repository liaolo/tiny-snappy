// Prints the servo angles of the firmware's own motion.h, 50 a second:  trace <move> <seconds> [hz front rear reach height duty stance crawl hipRate liftRate]
#include <cstdio>
#include <cstdlib>
#include "../tiny-snappy-simple/motion.h"
int main(int n, char** a) {
  Gait g = GAIT;
  float* f = &g.hz;
  for (int i = 3; i < n && i < 13; i++) f[i - 3] = atof(a[i]);
  Motion m(g, n > 3 ? g : TURN_GAIT);
  if (getenv("SPEED")) m.speed = atof(getenv("SPEED"));                 // the firmware's DEFAULT_SPEED, or 1 for its fastest
  const char* name = a[1];
  float seconds = atof(a[2]);
  auto row = [&](int during) { printf("%d", during); for (float x : m.out) printf(" %.3f", x); puts(""); };
  auto run = [&](float s, int d) { for (int i = 0; i < s * 50; i++) { m.tick(0.02f); row(d); } };
  bool rise = !strcmp(name, "rise"), sit = !strcmp(name, "sit"), stand = !strcmp(name, "stand");
  run(0.4f, 0);
  m.goTo(STANDING);
  run(2.0f, rise);
  if (rise) return 0;
  if (sit) { m.goTo(SITTING); run(2.0f, 1); return 0; }
  if (stand) { run(seconds, 1); return 0; }
  int k = findMove(name);
  if (k < 0) return 1;
  m.play(k);
  if (MOVES[k].loop) { run(seconds, 1); m.stop(); run(2.0f, 0); }
  else { do { m.tick(0.02f); row(1); } while (!m.still()); m.goTo(SITTING); run(3.0f, 0); }
}
