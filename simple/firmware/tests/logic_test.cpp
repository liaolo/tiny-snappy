// The firmware's own movement, servo, eye and guard code, on this computer. No robot needed.
#include <cstdio>
#include <initializer_list>
#include <set>
#include <string>
#include "../tiny-snappy-simple/brain-guard.h"
#include "../tiny-snappy-simple/eyes.h"
#include "../tiny-snappy-simple/servo-math.h"
static int bad = 0;
#define CHECK(c) do { if (!(c)) { if (bad++ < 20) printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

static float last[NJ];
static void step(Motion& m) {                    // one tick, with the promises that hold on every tick
  memcpy(last, m.out, sizeof(last));
  m.tick(0.02f);
  for (int j = 0; j < NJ; j++) {
    CHECK(m.out[j] >= LO[j] && m.out[j] <= HI[j]);
    CHECK(fabsf(m.out[j] - last[j]) <= (j < 4 ? fmaxf(GAIT.hipRate, TURN_GAIT.hipRate) : fmaxf(GAIT.liftRate, TURN_GAIT.liftRate)) * 0.02f + 0.001f);
  }
}
static bool until(Motion& m, bool (*done)(const Motion&), int ticks = 1000) { for (int i = 0; i < ticks; i++) { step(m); if (done(m)) return true; } return false; }
static bool still(const Motion& m) { return m.still(); }
static bool at(const Motion& m, bool sit) { float q[NJ]; sit ? m.sitPose(q) : m.standPose(q); for (int j = 0; j < NJ; j++) if (fabsf(q[j] - m.out[j]) > 0.2f) return false; return true; }

static void motion() {
  for (int k = 0; k < MOVE_COUNT; k++) {
    Motion m;
    CHECK(m.still() && m.posture() == SITTING && at(m, true));
    m.play(k);
    CHECK(!m.still());
    if (MOVES[k].loop) {
      for (int i = 0; i < 500; i++) step(m);
      CHECK(m.playing() == k && m.looping());
      m.stop();
      CHECK(until(m, still, 150) && m.posture() == STANDING && at(m, false));              // 3 s at most
    } else {
      CHECK(until(m, still) && m.posture() == STANDING);
      if (MOVES[k].hold) CHECK(m.playing() == k && !at(m, false));
      else CHECK(m.playing() < 0 && at(m, false));
    }
    m.goTo(SITTING);
    CHECK(until(m, still, 250) && m.posture() == SITTING && at(m, true));
    for (int when = 1; when < 400; when += 7) {                      // stopped at any moment, it ends in one of its two poses
      Motion s;
      s.play(k);
      for (int i = 0; i < when; i++) step(s);
      s.stop();
      CHECK(until(s, still, 250) && s.playing() < 0 && at(s, s.posture() == SITTING));
    }
    for (int other = 0; other < MOVE_COUNT; other++) {               // from any movement into any other
      Motion s;
      s.play(k);
      for (int i = 0; i < 150 + 13 * other; i++) step(s);
      s.play(other);
      bool began = false;
      for (int i = 0; i < 400 && !began; i++) { step(s); began = s.playing() == other; }
      CHECK(began);
      s.goTo(SITTING);
      CHECK(until(s, still) && at(s, true));
    }
  }
  Motion m;                                                          // stopped before it got up: it doesn't get up
  m.stop(); CHECK(m.still() && m.posture() == SITTING);
  Motion a, b; a.play(findMove("forward")); b.play(findMove("backward")); b.speed = 0.3f;
  for (int i = 0; i < 600; i++) { step(a); step(b); }
}

static void servos() {
  std::set<int> used;
  for (int j = 0; j < NJ; j++) {
    used.insert(SERVO_MAP[j].channel);
    for (int dir : {-1, 1}) {
      CHECK(toMicros(j, dir, SERVO_MAP[j].centre, 0, 1500, 1000) == 1500);
      for (float q : {-1e9f, -90.0f, 0.0f, 45.0f, 90.0f, 1e9f, NAN})
        for (int t : {-TRIM_MAX, 0, TRIM_MAX}) { int us = toMicros(j, dir, q, t, 1500, 1000); CHECK(us >= 500 && us <= 2500); }
      for (int v = 0; v <= 180; v++) { float q = byHand(j, dir, v); CHECK(q >= LO[j] && q <= HI[j] && 2 * SERVO_MAP[j].centre - q >= LO[j] && 2 * SERVO_MAP[j].centre - q <= HI[j]); }
    }
    // no end stop of the servo inside the joint's own range, even with the largest trim
    CHECK(fabsf(LO[j] - SERVO_MAP[j].centre) + TRIM_MAX < 90 && fabsf(HI[j] - SERVO_MAP[j].centre) + TRIM_MAX < 90);
  }
  CHECK(used.size() == NJ && *used.rbegin() == 7);
  // Sesame's own table: its servo angle for "stand" and "straight to the side", with its horns
  const int sesameStand[NJ] = {45, 135, 135, 45, 0, 180, 180, 0};
  for (int j = 0; j < 4; j++) CHECK(90 + SERVO_MAP[j].dir * (j < 2 ? 45 : -45) == sesameStand[j]);
  for (int j = 4; j < NJ; j++) CHECK(90 - SERVO_MAP[j].dir * 90 == sesameStand[j]);
}

static void eyes() {
  for (const char* mood : {"default", "happy", "sad", "angry", "surprised", "sleepy", "focus", "left", "right", "thinking", "love"})
    for (bool asleep : {false, true}) {
      Eyes e;
      CHECK(e.set(mood) && !strcmp(e.name(), mood));
      e.micOn = true; e.asleep = asleep;
      int dark = 0;
      for (uint32_t t = 0; t < 12000; t += 20) { uint16_t l, r; e.levels(t, l, r); CHECK(l <= 4095 && r <= 4095); dark = l || r ? 0 : dark + 20; CHECK(dark <= 220); }
    }
  Eyes e; uint16_t l, r;
  CHECK(!e.set("nonsense"));
  e.asleep = true; e.levels(1000, l, r); CHECK(!l && !r);
  for (const Move& m : MOVES) CHECK(e.set(m.eyes));
}

static void guards() {
  for (uint32_t t0 : {0u, 4294966000u}) {                            // again across the clock's wrap at 49 days
    BrainGuard g; uint32_t t = t0;
    CHECK(!g.start(t, 1000));                                        // off at power-on
    g.allow(true);
    CHECK(g.start(t, 60000));                                        // an hour's walk is cut to maxMoveMs
    for (int i = 0; i < 100; i++) { t += 20; g.hear(t); CHECK(g.tick(t, false) == BrainGuard::NONE); }   // standing up first
    int ms = 0; while (g.tick(t, true) != BrainGuard::END_MOVE && ms < 9000) { t += 20; ms += 20; g.hear(t); }
    CHECK(ms == 4000);
    CHECK(g.start(t, 3000)); g.tick(t, true);
    ms = 0; while (g.tick(t, true) != BrainGuard::SILENT && ms < 9000) { t += 20; ms += 20; }            // the program went silent
    CHECK(ms > 1000 && ms <= 1020);
    g.personMoved(t); CHECK(!g.start(t + 19000, 1000) && g.start(t + 20001, 1000)); t += 20001;
    g.personStopped(); CHECK(!g.allowed() && !g.driving() && !g.start(t + 90000, 1000));                 // STOP lasts
    LoopGuard w; w.longestMs = 30000; w.restMs = 60000; w.tick(t, false, false); w.hear(t);
    ms = 0; while (w.tick(t, true, false) != LoopGuard::STOP_SILENT && ms < 9000) { t += 20; ms += 20; }
    CHECK(ms > 1000 && ms <= 1020);                                  // a phone went away
    ms = 0; while (w.tick(t, true, true) != LoopGuard::STOP_REST && ms < 90000) { t += 20; ms += 20; w.hear(t); }
    CHECK(ms > 28000 && ms <= 30000 && w.resting(t + 59000) && !w.resting(t + 60001));
  }
  for (const Move& m : MOVES) CHECK(brainMayPlay(m.name));
  for (const char* n : {"off", "centre", "", "Forward", "forward ", "jump", "claws_up"}) CHECK(!brainMayPlay(n));
}

int main() {
  motion(); servos(); eyes(); guards();
  printf(bad ? "%d checks FAILED\n" : "movement, servos, eyes and guards: all checks passed\n", bad);
  return bad != 0;
}
