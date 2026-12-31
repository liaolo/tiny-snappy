// The firmware's own movement and way-counting code as a library, for walk.py and dock.py
#define GAIT_TABLE static
#include <math.h>
#include <stdint.h>
#include <string.h>
#define private public                                                 // only here: at() below starts a trial in the middle of things
#include "../tiny-snappy-12/place.h"
#undef private
struct All { Motion m; Place p; Heading h; Errand e; };
extern "C" {
void set_gait(int style, int walk, const float* v) { memcpy(&GAITS[style][walk], v, sizeof(Gait)); }
void get_gait(int style, int walk, float* v) { memcpy(v, &GAITS[style][walk], sizeof(Gait)); }
int gait_size() { return sizeof(Gait) / sizeof(float); }
void gentle(All* a, int on) { a->m.gentle = on; }
void sprint_on(All* a, int on) { a->m.sprintOn = on; }
float estimate(All* a) { return a->m.estimate(); }
float pace(All* a) { return a->m.pace(); }
// Already in this walk's crouch, claws up, as after getting ready for it. For quick trials; the last word on a walk is always the whole way from sitting
void at(All* a, int walk) { Motion& m = a->m; m.style_ = m.asked(); middle(gaitOf(walk, m.style_), m.out); memcpy(m.lag_, m.out, sizeof(m.out)); memcpy(m.soft_, m.out, sizeof(m.out)); m.posture_ = m.goal_ = READY; }
void set_speed(All* a, float s) { a->m.speed = s; }
void set_style(All* a, int s) { a->m.style = a->p.style = s; }
All* make() { return new All; }
void drop(All* a) { delete a; }
void play(All* a, const char* n) { a->m.play(findMove(n)); }
void go(All* a, int p) { a->m.goTo((Posture)p); }
void stop(All* a) { a->m.stop(); }
void dock(All* a) { a->m.sitOnDock(); }
void reset(All* a, int docked) { a->m.reset(docked); }
void left_dock(All* a) { a->m.leftDock(); }
void hold(All* a, int way, float at) { if (way == 0) a->h.free(); else if (way == 1) a->h.hold(at); else a->h.line(); }
void told(All* a, float x, float y, float h, int learn) { a->p.set(x, y, h, learn); }
void learned(All* a, float ahead, float back, float drift) { a->p.ahead = ahead; a->p.back = back; a->p.drift = drift; }
void where(All* a, float* o) { o[0] = a->p.x; o[1] = a->p.y; o[2] = a->p.heading; o[3] = a->p.walked; o[4] = a->p.ahead; o[5] = a->p.drift; }
int still(All* a) { return a->m.still(); }
int posture(All* a) { return a->m.posture(); }
int playing(All* a) { return a->m.playing(); }
int order(All* a, int kind, float v) {
  const char* n = a->e.begin((Errand::Kind)kind, v, a->p, a->h);
  if (n) a->m.play(findMove(n));
  return n != nullptr;
}
// rate: from the gyroscope, degrees a second. As the motion task does it, 50 times a second.
void tick(All* a, float* q, float rate, int gyro) {
  int w; float g = a->m.going(w);
  a->p.style = a->m.walking();
  a->p.tick(0.02f, w, g, gyro, rate);
  a->m.steer = w == 1 || w == 2 ? a->h.steer(a->p) : 0;
  if (w && a->e.enough(a->p, a->m.toCome(), rate)) a->m.stop();
  a->m.tick(0.02f);
  for (int j = 0; j < NJ; j++) q[j] = a->m.out[j];
}
void set_steer(All* a, float* q, float s) { a->m.steer = s; a->m.tick(0.02f); for (int j = 0; j < NJ; j++) q[j] = a->m.out[j]; }
}
