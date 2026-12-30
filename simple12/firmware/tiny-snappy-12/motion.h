#pragma once
// How the 12 servos move: plain C++ without Arduino, so that tests/ and sim/ run exactly this code on a computer.
//
// The way it is built follows ../../../simple/firmware (the 8-servo robot), which came from the Sesame robot's firmware by Dorian Todd
// (github.com/dorianborian/sesame-robot, Apache-2.0, LICENSE-Apache-2.0-sesame.txt). The movements are new: those of ../../check-locked.py.
//
// Angles are degrees, counted as on the left side, so that left and right are the same numbers:
//   hip   + = the foot further back        lift  + = the thigh up, the body down
//   arm   -72 = claw low in front, -180 = straight up        claw  0 = shut, -48 = fully open
//
// Three ways to be still. SITTING: belly down, servos may be switched off. STANDING: tall, claws low. READY: crouched in the middle of a walk with the
// claws up; every walk starts and ends there, and only from there does it sit down on the dock without first standing tall.
#include <math.h>
#include <stdint.h>
#include <string.h>

enum Joint : uint8_t { LM_HIP, RM_HIP, LR_HIP, RR_HIP, LM_LIFT, RM_LIFT, LR_LIFT, RR_LIFT, L_ARM, R_ARM, L_CLAW, R_CLAW, NJ };
enum Posture : uint8_t { SITTING = 0, STANDING = 1, READY = 2 };

struct Gait { float hz, mid, rear, reach, lift, height, duty, hipRate, liftRate, arm, rearLift, rearHeight, speed, behind, lean, round, across; };
#include "gait.h"

// Where the 3D model's parts still clear each other (../../notes-locked.md). Beyond these fixed end stops, three rules tie two joints together. They are
// enforced at the very end of tick(), on what goes to the servos, whatever asked for it, also on the way from one pose to another:
//   1. a middle hip goes past 0 (backward) only while both rear hips are at -4 or more, and a rear hip below -4 only while both middle hips are at 0 or less
//   2. a rear hip beyond 27 needs that leg's lift at 55 or less; at 27 or below its lift may be 80 at most
//   3. one claw at a time: a claw opens only while the other is shut
static const float LO[NJ] = {-26, -26, -15, -15, -10, -10, -10, -10, -180, -180, -48, -48}, HI[NJ] = {14, 14, 45, 45, 85, 85, 80, 80, -20, -20, 0, 0};
static const float MIDDLE_FREE = 0, REAR_FREE = -4, REAR_FAR = 27, LIFT_FAR = 55;
static const float LAG_RATE = 200;                                    // degrees a second: a real servo is behind its command. The rules wait for it
static const float SIT_LIFT = 60, DOCK_LIFT = 70;                     // thighs when it sits. On the dock lower, which presses the contacts. Not 85: a claw then touches the floor
static const float CLAW_WIDE = -48, CLAW_HIGH = -18, ARM_WIDE = -140; // a claw opens fully only while its arm is no higher than 140
static const float ARM_RATE = 200, MOVE_RATE = 400;                   // degrees a second, the most ever asked for outside the walks
static const float STAND[NJ] = {-26, -26, 25, 25, 28, 28, 28, 28, -72, -72, 0, 0};

struct Key { uint16_t ms; int8_t lift[4]; int16_t arm[2]; int8_t claw[2]; };           // lift: added to the standing pose. Arms and claws: as they are
struct Move { const char* name; uint8_t walk; bool loop, hold; const Key* keys; uint8_t count; const char* eyes; };      // walk 1-4: forward, backward, left, right

static const Key WAVE[] = {
  {1300, {0, 0, 0, 0}, {-72, -150}, {0, 0}}, {450, {0, 0, 0, 0}, {-72, -125}, {0, 0}}, {450, {0, 0, 0, 0}, {-72, -160}, {0, 0}},
  {450, {0, 0, 0, 0}, {-72, -125}, {0, 0}}, {450, {0, 0, 0, 0}, {-72, -160}, {0, 0}}, {1300, {0, 0, 0, 0}, {-72, -72}, {0, 0}}};
static const Key PINCH[] = {     // one claw, then the other: never both open
  {700, {0, 0, 0, 0}, {-115, -72}, {0, 0}}, {500, {0, 0, 0, 0}, {-115, -72}, {-48, 0}}, {500, {0, 0, 0, 0}, {-115, -72}, {0, 0}},
  {500, {0, 0, 0, 0}, {-115, -72}, {-48, 0}}, {500, {0, 0, 0, 0}, {-115, -72}, {0, 0}}, {700, {0, 0, 0, 0}, {-72, -72}, {0, 0}},
  {700, {0, 0, 0, 0}, {-72, -115}, {0, 0}}, {500, {0, 0, 0, 0}, {-72, -115}, {0, -48}}, {500, {0, 0, 0, 0}, {-72, -115}, {0, 0}},
  {500, {0, 0, 0, 0}, {-72, -115}, {0, -48}}, {500, {0, 0, 0, 0}, {-72, -115}, {0, 0}}, {700, {0, 0, 0, 0}, {-72, -72}, {0, 0}}};
static const Key CLAWS_UP[] = {
  {1400, {0, 0, 0, 0}, {-140, -140}, {0, 0}}, {500, {0, 0, 0, 0}, {-140, -140}, {-48, 0}}, {500, {0, 0, 0, 0}, {-140, -140}, {0, 0}},
  {500, {0, 0, 0, 0}, {-140, -140}, {0, -48}}, {500, {0, 0, 0, 0}, {-140, -140}, {0, 0}}};
static const Key CLAWS_DOWN[] = {{1400, {0, 0, 0, 0}, {-72, -72}, {0, 0}}};
static const Key DANCE[] = {     // sways from side to side, claws up in turn
  {700, {14, 0, 14, 0}, {-130, -90}, {0, 0}}, {700, {0, 14, 0, 14}, {-90, -130}, {0, 0}}};
static const Key LOOK_UP[] = {{1000, {-6, -6, 14, 14}, {-72, -72}, {0, 0}}};
static const Key LOOK_DOWN[] = {{1000, {14, 14, -6, -6}, {-85, -85}, {0, 0}}};
#define KEYS(k) k, sizeof(k) / sizeof(k[0])
static const Move MOVES[] = {
  {"forward", 1, true, false, nullptr, 0, "default"}, {"backward", 2, true, false, nullptr, 0, "default"},
  {"left", 3, true, false, nullptr, 0, "left"}, {"right", 4, true, false, nullptr, 0, "right"},
  {"dance", 0, true, false, KEYS(DANCE), "happy"}, {"wave", 0, false, false, KEYS(WAVE), "happy"}, {"pinch", 0, false, false, KEYS(PINCH), "focus"},
  {"claws_up", 0, false, true, KEYS(CLAWS_UP), "surprised"}, {"claws_down", 0, false, false, KEYS(CLAWS_DOWN), "default"},
  {"look_up", 0, false, true, KEYS(LOOK_UP), "surprised"}, {"look_down", 0, false, true, KEYS(LOOK_DOWN), "focus"}};
static const int MOVE_COUNT = sizeof(MOVES) / sizeof(MOVES[0]);
inline int findMove(const char* name) {
  for (int i = 0; i < MOVE_COUNT; i++) if (!strcmp(MOVES[i].name, name)) return i;
  return -1;
}
inline const Gait& gaitOf(int walk, int style) { return GAITS[style][walk < 3 ? walk - 1 : 2]; }
inline void middle(const Gait& g, float* q) {                         // the pose around which a walk swings
  for (int l = 0; l < 4; l++) { q[l] = l < 2 ? g.mid : g.rear; q[4 + l] = g.lift + (l < 2 ? 0 : g.rearLift); }
  q[L_ARM] = q[R_ARM] = g.arm; q[L_CLAW] = q[R_CLAW] = 0;
}
inline float smooth01(float u) { u = u < 0 ? 0 : (u > 1 ? 1 : u); return u * u * (3 - 2 * u); }
inline float within(float v, float lo, float hi) { return v > lo ? (v < hi ? v : hi) : lo; }       // (not a number: lo)

class Motion {
 public:
  Motion() { reset(false); }
  float out[NJ];                 // what to hold now
  float speed = 1.0f;            // 0.5-1: slower walks
  uint8_t style = USUAL;         // which set of walks. A change counts from the next walk that starts, never in the middle of one
  float steer = 0;               // -1 to 1, + = to the left, while walking forward or backward

  // As at power-on. Only while the servos are off: the pose jumps. docked: it sits on the dock, as sitOnDock() left it.
  void reset(bool docked) {
    style_ = docked ? (uint8_t)USUAL : style;
    if (docked) middle(gaitOf(1, style_), base_); else memcpy(base_, STAND, sizeof(base_));
    ready_ = onDock_ = docked; lift_ = docked ? DOCK_LIFT : SIT_LIFT;
    sitPose(out); memcpy(lag_, out, sizeof(lag_));
    posture_ = goal_ = SITTING; playing_ = wanted_ = -1; go_ = T_ = 0; key_ = count_ = at_ = 0; held_ = ending_ = dockNext_ = hands_ = false;
  }
  // On the dock only backward is possible: any other way its legs would meet the pad.
  bool mayPlay(int m) const { return m >= 0 && m < MOVE_COUNT && !hands_ && (!onDock_ || MOVES[m].walk == 2); }
  void play(int m) { if (mayPlay(m)) { wanted_ = m; goal_ = MOVES[m].walk ? READY : STANDING; dockNext_ = false; } }
  void goTo(Posture p) { if (hands_) return; if (onDock_ && p != SITTING) return; wanted_ = -1; goal_ = p; ending_ = true; dockNext_ = false; }
  bool maySitOnDock() const { return posture_ == READY && !onDock_ && style_ == USUAL; }                       // (also while it walks)
  void sitOnDock() { if (maySitOnDock()) { goTo(SITTING); dockNext_ = true; } }
  void leftDock() { onDock_ = false; }                                // whoever counts the way says so: far enough back
  // It ends in the nearest way to be still: a walk within one stride, READY.
  void stop() {
    if (playing_ < 0 && wanted_ < 0) return;
    wanted_ = -1; ending_ = true; dockNext_ = false;
    goal_ = playing_ >= 0 ? (MOVES[playing_].walk ? READY : STANDING) : T_ > 0 ? coming_ : posture_;
  }

  // For putting it together, from a person's web page only: one joint by hand. What goes to the servos still passes every rule below.
  void byHand(int j, float deg) {
    if (!hands_) { memcpy(hand_, out, sizeof(hand_)); hands_ = true; }
    if (j >= 0 && j < NJ) hand_[j] = deg;
  }
  // Only while the servos are off: hold this pose from the start
  void holdPose(const float* q) {
    reset(false);
    for (int j = 0; j < NJ; j++) out[j] = lag_[j] = hand_[j] = within(q[j], LO[j], HI[j]);
    hands_ = true;
  }
  bool byHands() const { return hands_; }

  int playing() const { return playing_; }
  uint8_t walking() const { return style_; }                          // the set in use now
  Posture posture() const { return posture_; }
  bool onDock() const { return onDock_; }
  bool looping() const { return (playing_ >= 0 && MOVES[playing_].loop) || (wanted_ >= 0 && MOVES[wanted_].loop); }
  bool still() const { return wanted_ < 0 && T_ <= 0 && goal_ == posture_ && (playing_ < 0 || held_); }
  // How fast the walk should be going now, 0 to 1 of its full speed, and which walk: for counting the way
  float going(int& walk) const { walk = playing_ >= 0 ? MOVES[playing_].walk : 0; return walk ? smooth01(go_) * speed : 0; }

  // If it were told to stop now: how much still comes while the steps fade out, in seconds of the walk's full speed
  float toCome() const { return playing_ >= 0 && MOVES[playing_].walk ? go_ * go_ * go_ * (1 - go_ / 2) / gaitOf(MOVES[playing_].walk, style_).hz : 0; }

  void tick(float dt) {
    float q[NJ];
    if (hands_) { limit(hand_, nullptr, dt); return; }
    const Gait* g = playing_ >= 0 && MOVES[playing_].walk ? &gaitOf(MOVES[playing_].walk, style_) : nullptr;
    if (T_ > 0) {                                                     // on the way from one pose to the next
      t_ += dt;
      float k = smooth01(t_ / T_);
      for (int j = 0; j < NJ; j++) q[j] = from_[j] + (to_[j] - from_[j]) * k;
      if (t_ >= T_) { T_ = 0; arrived(); }
    } else if (g) walk(q, dt);
    else { memcpy(q, out, sizeof(q)); next(); }
    limit(q, g, dt);
  }
  void sitPose(float* q) const {
    memcpy(q, base_, sizeof(base_));
    for (int l = 4; l < 8; l++) q[l] = lift_;
    q[L_ARM] = q[R_ARM] = ready_ ? -140 : -160; q[L_CLAW] = q[R_CLAW] = 0;
  }

 private:
  // The last word: how fast, how far, and the three rules. "at" is the worse of what a servo was told and where a slow one may still be.
  float high(int j) const { return fmaxf(out[j], lag_[j]); }
  float low(int j) const { return fminf(out[j], lag_[j]); }
  void limit(const float* q, const Gait* g, float dt) {
    static const uint8_t ORDER[NJ] = {LR_HIP, RR_HIP, LM_HIP, RM_HIP, LM_LIFT, RM_LIFT, LR_LIFT, RR_LIFT, L_ARM, R_ARM, L_CLAW, R_CLAW};
    for (uint8_t j : ORDER) {
      const bool arm = j == L_ARM || j == R_ARM, claw = j >= L_CLAW;
      const float most = (arm || claw ? ARM_RATE : g ? fminf(j < 4 ? g->hipRate : g->liftRate, MOVE_RATE) : MOVE_RATE) * dt;
      float lo = LO[j], hi = HI[j];
      if (j == LR_HIP || j == RR_HIP) {
        if (fmaxf(high(LM_HIP), high(RM_HIP)) > MIDDLE_FREE) lo = REAR_FREE;
        if (high(j + 4) > LIFT_FAR) hi = REAR_FAR;
      } else if (j < 2) { if (fminf(low(LR_HIP), low(RR_HIP)) < REAR_FREE) hi = MIDDLE_FREE; }
      else if (j == LR_LIFT || j == RR_LIFT) { if (high(j - 4) > REAR_FAR) hi = LIFT_FAR; }
      else if (arm) { if (fminf(low(L_CLAW), low(R_CLAW)) < -1) { lag(j, dt); continue; } }                   // arms wait until both claws are shut
      else if (claw) lo = low(j == L_CLAW ? R_CLAW : L_CLAW) < -1 ? 0 : low(j - 2) >= ARM_WIDE - 0.5f ? CLAW_WIDE : CLAW_HIGH;
      out[j] = within(out[j] + within(within(q[j], lo, hi) - out[j], -most, most), LO[j], HI[j]);
      lag(j, dt);
    }
  }
  void lag(int j, float dt) { lag_[j] += within(out[j] - lag_[j], -LAG_RATE * dt, LAG_RATE * dt); }
  float lag_[NJ], hand_[NJ];
  bool hands_ = false;           // only reset() ends it: the servos must be off for that

  struct Seg { float q[NJ]; float ms; };
  Seg way_[10];                  // poses on the way to the next posture
  int count_ = 0, at_ = 0;
  float base_[NJ];               // the standing or crouching pose its legs belong to, also while it sits
  bool ready_ = false;           // base_ is a crouch, not the standing pose
  float lift_ = SIT_LIFT;
  uint8_t style_ = USUAL;
  Posture posture_ = SITTING, goal_ = SITTING, coming_ = STANDING;
  int playing_ = -1, wanted_ = -1, key_ = 0;
  bool ending_ = false, held_ = false, dockNext_ = false, onDock_ = false;
  float from_[NJ], to_[NJ], t_ = 0, T_ = 0, phase_ = 0, go_ = 0;

  void add(const float* q, float ms) { memcpy(way_[count_].q, q, sizeof(from_)); way_[count_++].ms = ms; }
  // Four legs from one pose to another, one foot at a time, so that no foot is dragged. The arms stay for the last pose, which the caller adds.
  void stepTo(const float* from, const float* q, float up, float ms) {
    static const uint8_t ORDER[4] = {0, 3, 1, 2};
    float now[NJ], over[NJ];
    memcpy(now, from, sizeof(now));
    for (uint8_t l : ORDER) {
      memcpy(over, now, sizeof(now));
      over[l] = (now[l] + q[l]) / 2; over[4 + l] = fmaxf(now[4 + l], q[4 + l]) + up; add(over, ms);
      now[l] = q[l]; now[4 + l] = q[4 + l]; add(now, ms);
    }
  }
  void to(const float* q, float ms) {
    memcpy(from_, out, sizeof(from_)); memcpy(to_, q, sizeof(to_));
    float need = 0;                                                   // smoothstep is 1.5 times as fast in its middle
    for (int j = 0; j < NJ; j++) need = fmaxf(need, 1.5f * fabsf(to_[j] - from_[j]) / (j < 8 ? MOVE_RATE : ARM_RATE));
    t_ = 0; T_ = fmaxf(fmaxf(ms / 1000, need), 0.001f);
  }
  void keyPose(const Key& k) {
    float q[NJ];
    memcpy(q, STAND, sizeof(q));
    for (int l = 0; l < 4; l++) q[4 + l] += k.lift[l];
    for (int s = 0; s < 2; s++) { q[L_ARM + s] = k.arm[s]; q[L_CLAW + s] = k.claw[s]; }
    to(q, k.ms);
  }
  void arrived() {
    if (count_) {                                                     // between two postures
      if (++at_ < count_) { to(way_[at_].q, way_[at_].ms); return; }
      count_ = at_ = 0; posture_ = coming_;
      if (posture_ == SITTING) onDock_ = lift_ == DOCK_LIFT;
      return;
    }
    if (playing_ < 0) return;
    const Move& m = MOVES[playing_];
    if (ending_ || wanted_ >= 0) { finish(); return; }
    if (++key_ < m.count) { keyPose(m.keys[key_]); return; }
    if (m.loop) { key_ = 0; keyPose(m.keys[0]); }
    else if (m.hold) held_ = true;
    else playing_ = -1;
  }
  void finish() {                                                     // from a gesture back to standing, claws shut first
    float q[NJ];
    memcpy(q, out, sizeof(q)); q[L_CLAW] = q[R_CLAW] = 0;
    playing_ = -1; held_ = false; coming_ = STANDING; count_ = at_ = 0;
    if (out[L_CLAW] < -1 || out[R_CLAW] < -1) add(q, 400);
    add(STAND, 1000);
    to(way_[0].q, way_[0].ms);
  }
  void next() {
    if (playing_ >= 0) { if (wanted_ >= 0 || ending_) finish(); return; }                   // it was holding a pose
    ending_ = false;
    if (goal_ != posture_) { plan(); to(way_[0].q, way_[0].ms); return; }
    if (wanted_ < 0) return;
    const Move& m = MOVES[wanted_];
    if (m.walk) style_ = onDock_ ? (uint8_t)USUAL : style;                   // over the dock's pad only the usual walks were tested
    if (m.walk) {                                                     // into this walk's own crouch first, all feet on the floor: it saves 1 A
      float q[NJ], far = 0;
      middle(gaitOf(m.walk, style_), q);
      for (int j = 0; j < NJ; j++) far = fmaxf(far, fabsf(q[j] - out[j]));
      if (far > 0.5f) { count_ = at_ = 0; coming_ = READY; stepTo(out, q, 8, 220); add(q, 300); to(way_[0].q, way_[0].ms); return; }
    }
    playing_ = wanted_; wanted_ = -1; held_ = false; go_ = phase_ = 0; key_ = 0;
    if (!m.walk) keyPose(m.keys[0]);
  }
  // The poses from here towards goal_, one posture at a time
  void plan() {
    float q[NJ];
    memcpy(q, out, sizeof(q)); q[L_CLAW] = q[R_CLAW] = 0;
    count_ = at_ = 0;
    if (posture_ == SITTING) {                                        // up: the rear pair first, then the middle pair
      memcpy(q, base_, 4 * sizeof(float));
      q[LR_LIFT] = base_[LR_LIFT]; q[RR_LIFT] = base_[RR_LIFT]; q[L_ARM] = q[R_ARM] = ready_ ? -140 : -160;
      add(q, 1500);
      q[LM_LIFT] = base_[LM_LIFT]; q[RM_LIFT] = base_[RM_LIFT]; add(q, 1500);
      add(q, 400);
      coming_ = ready_ ? READY : STANDING;
      if (!ready_ && !(wanted_ >= 0 && MOVES[wanted_].walk)) add(STAND, 1400);
    } else if (goal_ == SITTING) {                                    // down: the middle pair first
      ready_ = posture_ == READY; lift_ = ready_ && (dockNext_ || onDock_) ? DOCK_LIFT : SIT_LIFT; dockNext_ = false;
      if (!ready_) { memcpy(q, STAND, sizeof(q)); q[L_ARM] = q[R_ARM] = -160; add(q, 1200); }
      memcpy(base_, q, sizeof(base_));
      if (ready_) q[L_ARM] = q[R_ARM] = -140;
      q[LM_LIFT] = q[RM_LIFT] = lift_; add(q, 1500);
      q[LR_LIFT] = q[RR_LIFT] = lift_; add(q, 1500);
      coming_ = SITTING;
    } else if (goal_ == READY) {                                      // claws up, then into the crouch
      style_ = style;
      const Gait& g = gaitOf(wanted_ >= 0 ? MOVES[wanted_].walk : 1, style_);
      q[L_ARM] = q[R_ARM] = g.arm; add(q, 1400);
      middle(g, q); add(q, 1000);
      coming_ = READY;
    } else {                                                          // out of the crouch, one foot at a time, then the claws down
      float feet[NJ];
      memcpy(feet, STAND, sizeof(feet)); feet[L_ARM] = q[L_ARM]; feet[R_ARM] = q[R_ARM];
      stepTo(q, feet, 12, 300);
      memcpy(q, feet, sizeof(feet));
      add(q, 400);
      add(STAND, 1400);
      coming_ = STANDING;
    }
  }

  void walk(float* q, float dt) {
    const int w = MOVES[playing_].walk;
    const Gait& g = gaitOf(w, style_);
    const bool end = ending_ || wanted_ >= 0;
    float mid[NJ];
    middle(g, mid);
    // behind .5: diagonal pairs; about .3: one foot at a time. While turning, the feet step one after the other around the robot, and to the right mirrored
    const float OFF[4] = {0, g.across, g.behind, w < 3 ? g.across + g.behind : 1 + g.across - g.behind};
    const int mirror = w == 4 && g.across != 0.5f;
    go_ += (end ? -1 : 1) * dt * g.hz * speed;                        // steps grow and fade over one stride
    if (go_ > 1) go_ = 1;
    memcpy(q, mid, sizeof(mid));
    if (go_ <= 0 && end) { go_ = 0; playing_ = -1; posture_ = READY; ending_ = false; return; }
    const float grow = smooth01(go_), s = within(steer, -1, 1) * (w == 2 ? -1 : 1);
    phase_ += dt * g.hz * speed;
    phase_ -= floorf(phase_);
    for (int l = 0; l < 4; l++) {
      const bool left = l % 2 == 0;
      float way = w == 1 ? 1 : w == 2 ? -1 : (w == 3) == left ? -1 : 1, along, up;
      if (w < 3) way *= left ? 1 - fmaxf(s, 0) : 1 + fminf(s, 0);     // steering: shorter steps on the inside
      float ph = phase_ + OFF[l ^ mirror];
      ph -= floorf(ph);
      if (ph < g.duty) { along = 1 - 2 * ph / g.duty; up = 0; }
      else { const float u = (float)M_PI * (ph - g.duty) / (1 - g.duty); along = -cosf(u); up = powf(fmaxf(sinf(u), 0), g.round); }
      q[l] -= grow * g.reach * along * way;
      q[4 + l] += grow * g.height * up * (l < 2 ? 1 : g.rearHeight);
      if (g.lean != 0) {                                              // the corner across from the raised foot gives way: the weight goes there first
        const float wide = (1 - g.duty) / 2 + 0.08f, off = fabsf(ph - (1 + g.duty) / 2), far = off > 0.5f ? 1 - off : off;
        if (far < wide) q[7 - l] += grow * g.lean * 0.5f * (1 + cosf((float)M_PI * far / wide));
      }
    }
  }
};
