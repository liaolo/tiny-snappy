// The firmware's own movement, place, servo, eye and guard code, on this computer. No robot needed.
#include <cstdio>
#include <initializer_list>
#include <random>
#include <set>
#include <string>
#include "../tiny-snappy-12/brain-guard.h"
#include "../tiny-snappy-12/eyes.h"
#define GAIT_TABLE static                                             // extraWalks() below tries other numbers
#include "../tiny-snappy-12/place.h"
#include "../tiny-snappy-12/servo-math.h"
#include "../eye-screen/eye-shape.h"
static int bad = 0;
#define CHECK(c) do { if (!(c)) { if (bad++ < 20) printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

// The three rules from the collision check of the 3D model, written again here from ../../notes-locked.md, not taken from motion.h. e: degrees forgiven
static bool rules(const float* q, float e = 0.02f) {
  const float mid = fmaxf(q[LM_HIP], q[RM_HIP]), rear = fminf(q[LR_HIP], q[RR_HIP]);
  if (mid > 0 + e && rear < -4 - e) return false;                                                    // 1
  for (int s = 0; s < 2; s++) if (q[LR_HIP + s] > 27 + e ? q[LR_LIFT + s] > 55 + e : q[LR_LIFT + s] > 80 + e) return false;       // 2
  return !(q[L_CLAW] < -1.5f && q[R_CLAW] < -1.5f);                                                  // 3
}
// A robot whose servos are slow (250 degrees a second, about half an MG90S without load) follows. The rules must hold for it too.
static bool GENTLE = false;                                          // with the gentler way of standing up
static uint8_t STYLE = USUAL;                                          // the walks under test
struct Rig {
  Motion m; float real[NJ], last[NJ]; bool walks = false;
  Rig() { m.sprintOn = true; m.gentle = GENTLE; m.style = STYLE; memcpy(real, m.out, sizeof(real)); }
  void step() {                                  // one tick, with the promises that hold on every tick
    memcpy(last, m.out, sizeof(last));
    m.tick(0.02f);
    for (int j = 0; j < NJ; j++) {
      real[j] += within(m.out[j] - real[j], -5, 5);
      CHECK(m.out[j] >= LO[j] && m.out[j] <= HI[j]);
      CHECK(fabsf(m.out[j] - last[j]) <= (j < 8 ? MOVE_RATE : ARM_RATE) * 0.02f + 0.001f);
    }
    CHECK(rules(m.out)); CHECK(rules(real, 0.5f));
    for (int s = 0; s < 2; s++) CHECK(m.out[L_CLAW + s] >= -18.5f || m.out[L_ARM + s] >= -141);      // a wide open claw only with the arm low enough
  }
  template <class F> bool until(F done, int ticks = 1500) { for (int i = 0; i < ticks; i++) { step(); if (done()) return true; } return false; }
  bool rest(int ticks = 1500) { return until([&] { return m.still(); }, ticks); }
  bool at(const float* q) { for (int j = 0; j < NJ; j++) if (fabsf(q[j] - m.out[j]) > 0.3f) return false; return true; }
  bool sits() { float q[NJ]; m.sitPose(q); return m.posture() == SITTING && at(q); }
};

static void motion() {
  for (int k = 0; k < MOVE_COUNT; k++) {
    Rig r; const bool walk = MOVES[k].walk;
    CHECK(r.m.still() && r.sits());
    r.m.play(k); CHECK(!r.m.still());
    if (MOVES[k].loop) {
      CHECK(r.until([&] { return r.m.playing() == k; }, 700));
      for (int i = 0; i < 500; i++) r.step();
      CHECK(r.m.playing() == k && r.m.looping());
      r.m.stop(); CHECK(r.rest(200) && r.m.posture() == (walk ? READY : STANDING));
    } else {
      CHECK(r.rest() && r.m.posture() == STANDING);
      CHECK(MOVES[k].hold ? r.m.playing() == k : r.m.playing() < 0 && r.at(STAND));
    }
    r.m.goTo(STANDING); CHECK(r.rest() && r.m.posture() == STANDING && r.at(STAND));
    r.m.goTo(SITTING); CHECK(r.rest() && r.sits());
    for (int when = 1; when < 900; when += 23) {                      // stopped at any moment it comes to rest
      Rig s; s.m.play(k);
      for (int i = 0; i < when; i++) s.step();
      s.m.stop(); CHECK(s.rest() && s.m.playing() < 0);
      s.m.goTo(SITTING); CHECK(s.rest() && s.sits());
    }
    for (int other = 0; other < MOVE_COUNT; other++) for (int when : {150, 310, 430, 600}) {        // from any movement into any other
      Rig s; s.m.play(k);
      for (int i = 0; i < when + 13 * other; i++) s.step();
      s.m.play(other); CHECK(s.until([&] { return s.m.playing() == other; }));
      s.m.goTo(SITTING); CHECK(s.rest() && s.sits());
    }
  }
  Rig z; z.m.stop(); CHECK(z.m.still() && z.m.posture() == SITTING);   // stopped before it got up: it doesn't get up
  std::mt19937 rng(5);                                               // a wild caller: any order at any moment, any speed and steering, even nonsense numbers
  Rig w;
  for (int i = 0; i < 400000; i++) {
    if (rng() % 60 == 0) switch (rng() % 7) {
      case 0: w.m.stop(); break;
      case 1: w.m.goTo((Posture)(rng() % 3)); break;
      case 2: w.m.sitOnDock(); break;
      case 3: w.m.leftDock(); break;
      case 4: w.m.steer = rng() % 9 ? (int)(rng() % 400) / 100.0f - 2 : NAN; w.m.speed = 0.5f + (rng() % 51) / 100.0f; w.m.style = rng() % STYLES; break;
      default: w.m.play((int)(rng() % (MOVE_COUNT + 4)) - 2);
    }
    if (w.m.steer != w.m.steer) w.m.steer = 0;
    w.step();
  }
  w.m.stop(); w.m.leftDock(); w.m.goTo(SITTING); CHECK(w.rest() && w.sits());
}

// Straight at each forbidden zone, and from one allowed pose to another with the zone in between
static void zones() {
  auto run = [](std::initializer_list<std::pair<int, float>> first, std::initializer_list<std::pair<int, float>> then, bool there) {
    Rig r; float q[NJ];
    for (int j = 0; j < NJ; j++) q[j] = SERVO_MAP[j].centre;
    r.m.holdPose(q); memcpy(r.real, q, sizeof(q));
    for (auto& a : first) { r.m.byHand(a.first, a.second); q[a.first] = a.second; }
    for (int i = 0; i < 250; i++) r.step();
    CHECK(r.at(q));                                                  // the first pose is an allowed one
    for (auto& a : then) { r.m.byHand(a.first, a.second); q[a.first] = a.second; }
    for (int i = 0; i < 250; i++) r.step();
    CHECK(r.at(q) == there);                                         // it gets there exactly if the pose is allowed
  };
  run({{LR_HIP, -15}}, {{LM_HIP, 6}}, false); run({{RR_HIP, -15}}, {{LM_HIP, 6}}, false); run({{RM_HIP, 8}}, {{LR_HIP, -10}}, false);      // rule 1
  run({{LR_HIP, -15}, {LM_HIP, -20}}, {{LR_HIP, 10}, {LM_HIP, 8}}, true);                                         // both change at once, zone on the way
  run({{LR_HIP, 10}, {LM_HIP, 8}, {RM_HIP, 8}}, {{LR_HIP, -15}, {RR_HIP, -15}, {LM_HIP, -26}, {RM_HIP, -26}}, true);
  run({{LR_HIP, 40}}, {{LR_LIFT, 75}}, false); run({{LR_LIFT, 80}}, {{LR_HIP, 45}}, false); run({}, {{LR_LIFT, 85}}, false);                 // rule 2
  run({{LR_HIP, 45}, {LR_LIFT, 50}}, {{LR_HIP, 0}, {LR_LIFT, 80}}, true); run({{RR_HIP, 0}, {RR_LIFT, 80}}, {{RR_HIP, 45}, {RR_LIFT, 50}}, true);
  run({{L_CLAW, -48}}, {{R_CLAW, -48}}, false); run({{L_CLAW, -48}}, {{L_CLAW, 0}, {R_CLAW, -48}}, true); run({}, {{L_CLAW, -48}, {R_CLAW, -48}}, false);        // rule 3
  run({}, {{L_ARM, -180}, {L_CLAW, -48}}, false);
  Rig r; float q[NJ]; std::mt19937 rng(9);                             // anywhere to anywhere, before the last one is finished
  for (int j = 0; j < NJ; j++) q[j] = SERVO_MAP[j].centre;
  r.m.holdPose(q); memcpy(r.real, q, sizeof(q));
  for (int i = 0; i < 400000; i++) {
    if (rng() % 9 == 0) { const int j = rng() % NJ; r.m.byHand(j, rng() % 50 ? LO[j] - 20 + (rng() % 1000) / 1000.0f * (HI[j] - LO[j] + 40) : NAN); }
    r.step();
  }
  CHECK(r.m.byHands()); r.m.play(0); r.m.goTo(STANDING); CHECK(r.m.playing() < 0);       // by hand no movement can start
}

static void dock() {
  { Rig h; h.m.style = HIGH_STEP; h.m.play(0); h.until([&] { return h.m.playing() == 0; }); h.m.stop(); h.rest();        // not out of the high steps' crouch
    h.m.sitOnDock(); CHECK(h.m.posture() == READY && h.rest() && h.m.posture() == READY); }
  { Motion d; d.style = HIGH_STEP; d.reset(true); d.play(1); for (int i = 0; i < 400; i++) d.tick(.02f); CHECK(d.playing() == 1 && d.walking() == USUAL); }
  Rig r;
  r.m.sitOnDock(); CHECK(r.m.still());                                // not from sitting
  r.m.play(findMove("forward")); r.until([&] { return r.m.playing() == 0; });
  for (int i = 0; i < 200; i++) r.step();
  r.m.stop(); CHECK(r.rest() && r.m.posture() == READY);
  r.m.sitOnDock();
  while (!r.m.still()) {                                              // claws up and shut all the way down
    r.step(); for (int s = 0; s < 2; s++) CHECK(r.m.out[L_ARM + s] <= -115 && r.m.out[L_CLAW + s] > -0.5f);
  }
  CHECK(r.m.onDock() && r.sits() && fabsf(r.m.out[LR_LIFT] - DOCK_LIFT) < .1f);
  for (int k = 0; k < MOVE_COUNT; k++) if (MOVES[k].walk != 2) { r.m.play(k); CHECK(r.m.still()); }
  r.m.goTo(STANDING); r.m.goTo(READY); CHECK(r.rest() && r.m.posture() == SITTING);
  Motion again; again.reset(true);                                   // the same after a restart: nothing moves until it is asked, and then only backward
  float q[NJ]; memcpy(q, again.out, sizeof(q));
  CHECK(again.onDock() && again.still() && !memcmp(q, r.m.out, sizeof(q)));
  for (int i = 0; i < 500; i++) again.tick(0.02f);
  CHECK(!memcmp(q, again.out, sizeof(q)));
  again.play(findMove("dance")); again.play(findMove("forward")); CHECK(again.still());
  again.play(findMove("backward")); CHECK(!again.still());
  for (int i = 0; i < 400; i++) again.tick(0.02f);
  CHECK(again.playing() == findMove("backward") && again.onDock()); again.leftDock(); CHECK(again.mayPlay(0));
}

// Another set of walks counts from the next walk that starts, never in the middle of a step, and the way is counted at the speed of the set in use
static void styles() {
  Rig r; r.m.style = USUAL; r.m.play(0); r.until([&] { return r.m.playing() == 0; });
  for (int i = 0; i < 90; i++) r.step();
  Rig s = r; s.m.style = HIGH_STEP;
  for (int i = 0; i < 300; i++) { r.step(); s.step(); CHECK(s.m.walking() == USUAL && !memcmp(r.m.out, s.m.out, sizeof(r.m.out))); }
  s.m.stop(); CHECK(s.rest() && s.m.walking() == USUAL);
  s.m.play(0); CHECK(s.until([&] { return s.m.playing() == 0; }) && s.m.walking() == HIGH_STEP);
  float top[4] = {-99, -99, -99, -99}, low[4] = {99, 99, 99, 99};      // every foot is really asked to go higher than in the usual walk
  for (int i = 0; i < 400; i++) { s.step(); for (int l = 0; l < 4; l++) { top[l] = fmaxf(top[l], s.m.out[4 + l]); low[l] = fminf(low[l], s.m.out[4 + l]); } }
  for (int l = 0; l < 4; l++) CHECK(top[l] - low[l] > 10);
  Place p; p.style = HIGH_STEP; p.set(0, 0, 0); for (int i = 0; i < 50; i++) p.tick(.02f, 1, 1, true, 0);
  CHECK(fabsf(p.x - GAITS[HIGH_STEP][0].speed) < .1f);
  Motion m; CHECK(m.style == USUAL);                                   // unless asked, the usual walks
}

// What the copy adds: the gentle walk and the sprint, the current guard, the shared speed limit, gentle standing up
static void extraWalks() {
  CHECK(HI[LM_HIP] == 8 && HI[RM_HIP] == 8 && MIDDLE_FREE == -2 && REAR_FREE == -4);
  for (uint8_t s = 0; s < STYLES; s++) for (int w : {0, 1, 2, 3}) for (float sp : {.5f, .8f, 1.0f}) for (float steer : {-1.0f, 0.0f, 1.0f}) {   // every walk with steering: at every servo lag up to 200 ms
    Rig r; r.m.style = s; r.m.speed = sp; r.m.play(w); r.until([&] { return r.m.playing() == w; }); r.m.steer = w < 2 ? steer : 0;
    float past[11][NJ]; int n = 0;
    for (int i = 0; i < 700; i++) { memcpy(past[i % 11], r.m.out, sizeof(r.m.out)); n = i < 10 ? i + 1 : 11; r.step();
      for (int side = 0; side < 2; side++) for (int a = 0; a < n; a++) for (int b = 0; b < n; b++)                      // the middle servo may be this late and the rear one that late
        CHECK(!(past[a][side] > 8 || (past[a][side] > -2 && past[b][2 + side] < -4 - 1e-3f))); }
  }
  const Gait plain = {1, 0, 0, 1, 1, 1, .5f, 1, 1, 1, 0, 1, 1, .5f, 0, 1, .5f};
  CHECK(plain.rearReach == 1 && plain.rearLate == 0 && plain.even == 0 && plain.soft == 0 && plain.spread == 0 && plain.guard == 0);
  for (int s : {USUAL, HIGH_STEP}) for (const Gait& g : GAITS[s]) CHECK(g.rearReach == 1 && g.rearLate == 0 && g.even == 0 && g.soft == 0 && g.spread == 0 && g.guard == 0);
  { Motion a, b; b.style = SPRINT; a.play(0); b.play(0);             // not allowed: exactly the usual walk
    for (int i = 0; i < 1500; i++) { a.tick(.02f); b.tick(.02f); CHECK(!memcmp(a.out, b.out, sizeof(a.out)) && b.walking() == USUAL); } }
  for (uint8_t s : {GENTLE_WALK, SPRINT, STYLES, (Style)250}) for (bool gentle : {false, true}) {       // on the dock every step is the usual one, whatever was chosen
    Motion a, b; b.sprintOn = true; b.gentle = gentle; b.style = s; a.reset(true); b.reset(true); a.play(1); b.play(1);
    for (int i = 0; i < 900; i++) { a.tick(.02f); b.tick(.02f); CHECK(!memcmp(a.out, b.out, sizeof(a.out)) && (s >= STYLES || b.walking() == USUAL)); }
    int w; CHECK(b.playing() == 1 && b.onDock() && fabsf(a.going(w) - b.going(w)) < 1e-6f);
  }
  for (uint8_t s : {GENTLE_WALK, SPRINT}) {                                 // and it doesn't sit down on the dock out of a low crouch
    Rig r; r.m.style = s; r.m.play(0); r.until([&] { return r.m.playing() == 0; }); CHECK(r.m.walking() == s); r.m.stop(); CHECK(r.rest() && r.m.posture() == READY);
    r.m.sitOnDock(); CHECK(r.rest() && r.m.posture() == READY && !r.m.onDock());
    r.m.style = USUAL; r.m.play(0); CHECK(r.until([&] { return r.m.playing() == 0; }) && r.m.walking() == USUAL); r.m.stop(); r.rest(); r.m.sitOnDock(); CHECK(r.rest() && r.m.onDock());
  }
  Place p, u; p.ahead = u.ahead = 1.2f; p.drift = u.drift = .1f; p.style = GENTLE_WALK; p.set(0, 0, 0, true); for (int i = 0; i < 200; i++) p.tick(.02f, 1, 1, true, 0);
  CHECK(fabsf(p.x - 4 * GAITS[GENTLE_WALK][0].speed) < .5f && p.y == 0); p.set(p.x * .7f, 40, 0, true); CHECK(p.ahead == 1.2f && p.drift == .1f);         // what the dock's way learned stays
  Gait g = GAITS[SPRINT][0]; const Gait keep = GAITS[GENTLE_WALK][0];
  auto trial = [&](Gait t, float& most, float& pace, float& top) {
    const_cast<Gait&>(GAITS[GENTLE_WALK][0]) = t; Rig r; r.m.style = GENTLE_WALK; r.m.play(0); r.until([&] { return r.m.playing() == 0; }); most = 0; pace = 1; top = 0;
    for (int i = 0; i < 500; i++) { r.step(); float all = 0; for (int j = 0; j < 8; j++) all += fabsf(r.m.out[j] - r.last[j]) / .02f; most = fmaxf(most, all); pace = fminf(pace, r.m.pace()); top = fmaxf(top, r.m.estimate()); }
    r.m.stop(); CHECK(r.rest(200) && r.m.posture() == READY && r.m.pace() == 1); r.m.goTo(SITTING); CHECK(r.rest() && r.sits());
  };
  float most, pace, top, most2, pace2, top2;
  g.guard = 9; trial(g, most, pace, top); CHECK(pace == 1 && top > 1.5f);
  g.guard = 2; trial(g, most2, pace2, top2); CHECK(pace2 < .95f && pace2 >= .5f && top2 < top);          // too much: it slows down, and never below half
  g.guard = 0; g.spread = 500; trial(g, most2, pace2, top2); CHECK(most2 <= 500.5f && most > 600);
  g.spread = 0; g.soft = .6f; trial(g, most2, pace2, top2); CHECK(most2 < most);
  const_cast<Gait&>(GAITS[GENTLE_WALK][0]) = keep;
}

static void place() {
  Gyro g; float a[3] = {0.1f, 0.98f, -0.1f}, w[3] = {3, -4, 2};      // mounted on its side, with a zero error
  for (int i = 0; i < 60; i++) g.feed(a, w, true);
  CHECK(g.ready && fabsf(g.rate) < .01f);
  const float len = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  float t[3]; for (int i = 0; i < 3; i++) t[i] = w[i] + 10 * a[i] / len;
  g.feed(a, t, false); CHECK(fabsf(g.rate - 10) < .01f);
  Gyro c; for (int i = 0; i < 200; i++) { float s[3] = {i % 2 ? 9.f : -9.f, 0, 0}; c.feed(a, s, true); } CHECK(!c.ready);        // carried about: not "still"
  for (float deg : {10.f, 45.f, -90.f}) {                             // an errand ends by itself, near enough (a perfect robot)
    Motion m; Place p; Heading h; Errand e; p.set(0, 0, 0); m.style = p.style = STYLE;
    const char* n = e.begin(Errand::TURN, deg, p, h); CHECK(n && !strcmp(n, deg > 0 ? "left" : "right")); m.play(findMove(n));
    int i = 0;
    for (; i < 3000 && !(m.still() && i > 10); i++) { int k; float go = m.going(k), rate = k == 3 ? p.usual(3) * go : k == 4 ? -p.usual(3) * go : 0;
      p.tick(.02f, k, go, true, rate); if (k && e.enough(p, m.toCome(), rate)) m.stop(); m.tick(.02f); }
    CHECK(i < 3000 && fabsf(p.heading - deg) < 4 && !e.on());
  }
  for (int kind : {Errand::WALK, Errand::BACK, Errand::LINE}) {
    Motion m; Place p; Heading h; Errand e; p.set(-300, 0, 0); m.style = p.style = STYLE;
    m.play(findMove(e.begin((Errand::Kind)kind, kind == Errand::LINE ? 0 : 300, p, h)));
    int i = 0;
    for (; i < 5000 && !(m.still() && i > 10); i++) { int k; float go = m.going(k); p.tick(.02f, k, go, true, 0); if (k && e.enough(p, m.toCome(), 0)) m.stop(); m.tick(.02f); }
    CHECK(i < 5000 && fabsf(p.x - (kind == Errand::BACK ? -600 : 0)) < 6 && fabsf(p.y) < 1);
  }
  Place p; Heading h; Errand e; for (float v : {NAN, INFINITY, 1e9f, 0.f}) CHECK(!e.begin(Errand::WALK, v, p, h) && !e.on());
}

static void servos() {
  std::set<int> used; float q[NJ];
  for (int j = 0; j < NJ; j++) {
    used.insert(SERVO_MAP[j].channel); q[j] = SERVO_MAP[j].centre;
    for (int dir : {-1, 1}) {
      CHECK(toMicros(j, dir, SERVO_MAP[j].centre, 0, 1500, 1000) == 1500);
      for (float v : {-1e9f, -90.0f, 0.0f, 45.0f, 90.0f, 1e9f, NAN})
        for (int t : {-TRIM_MAX, 0, TRIM_MAX}) { int us = toMicros(j, dir, v, t, 1500, 1000); CHECK(us >= 500 && us <= 2500); }
    }
    CHECK(SERVO_MAP[j].centre >= LO[j] && SERVO_MAP[j].centre <= HI[j]);
    // no end stop of the servo inside the joint's own range, even with the largest trim
    CHECK(fabsf(LO[j] - SERVO_MAP[j].centre) + TRIM_MAX <= 92 && fabsf(HI[j] - SERVO_MAP[j].centre) + TRIM_MAX <= 92);
  }
  CHECK(rules(q) && used.size() == NJ && *used.rbegin() == 11);       // 12 to 15 stay free: 14 and 15 feed the two boards
}

static void eyes() {
  for (int i = 0; i < Eyes::COUNT; i++) {
    CHECK(!strcmp(Eyes::NAMES[i], MOODS[i]));                          // both boards know the same moods
    for (int flags = 0; flags < 8; flags++) {
      Eyes e; State s; char line[80];
      CHECK(e.set(MOODS[i])); e.micOn = flags & 1; e.listening = flags & 2; e.asleep = flags & 4;
      CHECK(e.line(line, sizeof(line)) < (int)sizeof(line));
      CHECK(readMessage(line, s) && s.mood == i && s.mic == bool(flags & 1) && s.listen == bool(flags & 2) && s.asleep == bool(flags & 4));
      Face f; f.state = s;
      for (uint32_t t = 0; t < 10000; t += 33) {
        f.tick(t, 33);
        if (t < 500) continue;
        for (int o : {-1, 1}) {
          float most = 0, edge = 0;
          for (int x = -BOX_W / 2; x < BOX_W / 2; x += 5) for (int y = -BOX_H / 2; y < BOX_H / 2; y += 5) {
            const float d = f.dot(x + .5f, y + .5f, o); most = fmaxf(most, d);
            if (x < -BOX_W / 2 + 5 || y < -BOX_H / 2 + 5 || x >= BOX_W / 2 - 5 || y >= BOX_H / 2 - 5) edge = fmaxf(edge, d);
          }
          CHECK(edge == 0); CHECK(most > (s.mic ? .4f : .05f));       // never dark, and lit whenever the microphone is on
        }
      }
    }
  }
  State s; Eyes e; CHECK(!e.set("nonsense"));
  for (const char* t : {"", "snappy-eyes", "snappy-eyes nonsense mic=0 listen=0 asleep=0", "snappy-eyes happy mic=0 listen=0 asleep=0 more", "snappy-eyes happyhappyhappyhappy mic=0 listen=0 asleep=0", "other happy mic=0 listen=0 asleep=0"}) CHECK(!readMessage(t, s));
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
    CHECK(g.start(t, 99000, 30000)); g.tick(t, true);                // an order with an amount: longer, but not endless
    ms = 0; while (g.tick(t, true) != BrainGuard::END_MOVE && ms < 90000) { t += 20; ms += 20; g.hear(t); }
    CHECK(ms == 30000);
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
  for (const char* n : {"off", "centre", "", "Forward", "forward ", "jump", "on_dock"}) CHECK(!brainMayPlay(n));
}

int main() {
  for (bool g : {false, true}) for (uint8_t s : {USUAL, HIGH_STEP, GENTLE_WALK, SPRINT}) { GENTLE = g; STYLE = s; motion(); place(); }
  for (bool g : {true, false}) { GENTLE = g; STYLE = USUAL; dock(); styles(); }
  extraWalks(); zones(); servos(); eyes(); guards();
  printf(bad ? "%d checks FAILED\n" : "movement, the three joint rules, dock, place, servos, eyes and guards: all checks passed\n", bad);
  return bad != 0;
}
