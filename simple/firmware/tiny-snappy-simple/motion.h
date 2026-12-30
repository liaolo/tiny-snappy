#pragma once
// How the 8 servos move: plain C++ without Arduino, so that tests/ and sim/ run exactly this code on a computer.
//
// The leg layout, the diagonal walk, the wave (it sits back on the opposite corner) and the dance follow the Sesame robot's
// movement-sequences.h by Dorian Todd, its walks "remastered by @SAIREOUS" (github.com/dorianborian/sesame-robot, Apache-2.0,
// LICENSE-Apache-2.0-sesame.txt). Changed: smooth paths instead of jumps between poses, slower and smaller steps chosen by a search
// in a simulation (sim/), speed limits for every servo, and nothing blocks.
//
// Angles are degrees, the same way round for all four legs:
//   hip   0 = the leg points straight to the side, + = its foot further forward
//   lift  0 = the lower leg points straight down, + = its foot out and up, 90 = level
#include <math.h>
#include <stdint.h>
#include <string.h>

enum Joint : uint8_t { FL_HIP, FR_HIP, RL_HIP, RR_HIP, FL_LIFT, FR_LIFT, RL_LIFT, RR_LIFT, NJ };
enum Posture : uint8_t { SITTING = 0, STANDING = 1 };

struct Gait {
  float hz;                      // steps of each leg a second
  float front, rear, reach;      // hips while walking: the middle of their swing, and how far to either side
  float height;                  // how far a foot lifts
  float duty;                    // part of the time each foot is on the floor
  float stance;                  // lift angle of a foot on the floor
  float crawl;                   // 0: diagonal pairs, as Sesame. 1: one leg after the other
  float hipRate, liftRate;       // degrees a second, the most a servo is ever asked for (an MG90S can do about 600 without load)
};
#include "gait.h"                // GAIT, TURN_GAIT: the numbers sim/search.py found

static const float LIFT_SIT = 88, FRONT_STAND = 30, REAR_STAND = -35;
// Where the 3D model's parts still clear each other. In Sesame's servo degrees: R1 70-145, R2 15-110, L1 35-110, L2 70-165.
static const float LO[NJ] = {-20, -20, -75, -75, 0, 0, 0, 0}, HI[NJ] = {55, 55, 20, 20, 95, 95, 95, 95};
#ifndef RISE_MS
#define RISE_MS 1500             // from its belly to its feet, and down again
#endif

struct Key { uint16_t ms; int8_t hip[4], lift[4]; };                  // hips: added to the standing pose. Front left, front right, rear left, rear right
struct Move {
  const char* name;
  uint8_t walk;                  // 1-4: forward, backward, left, right
  bool loop, hold;               // hold: stays in its last pose until something else is asked for
  const Key* keys; uint8_t count;
  const char* eyes;
};

static const Key WAVE[] = {      // lean back on the rear right corner, front left leg up, wave its hip
  {700, {0, 10, -10, 0}, {0, 0, 0, 55}}, {600, {-30, 10, -10, 0}, {95, 0, 0, 55}},
  {350, {10, 10, -10, 0}, {95, 0, 0, 55}}, {350, {-30, 10, -10, 0}, {95, 0, 0, 55}}, {350, {10, 10, -10, 0}, {95, 0, 0, 55}},
  {350, {-30, 10, -10, 0}, {95, 0, 0, 55}}, {350, {10, 10, -10, 0}, {95, 0, 0, 55}},
  {600, {0, 10, -10, 0}, {0, 0, 0, 55}}, {700, {0, 0, 0, 0}, {0, 0, 0, 0}}};
static const Key DANCE[] = {     // rocks from side to side
  {450, {0, 0, 0, 0}, {42, 0, 42, 0}}, {450, {0, 0, 0, 0}, {0, 42, 0, 42}}};
static const Key LOOK_LEFT[] = {{900, {24, -24, 24, -24}, {0, 0, 0, 0}}};            // the body turns over its standing feet
static const Key LOOK_RIGHT[] = {{900, {-24, 24, -24, 24}, {0, 0, 0, 0}}};
static const Key LOOK_UP[] = {{900, {0, 0, 0, 0}, {0, 0, 52, 52}}};
static const Key LOOK_DOWN[] = {{900, {0, 0, 0, 0}, {45, 45, 0, 0}}};
static const Key LOOK_AROUND[] = {
  {900, {24, -24, 24, -24}, {0, 0, 0, 0}}, {900, {24, -24, 24, -24}, {0, 0, 0, 0}}, {1600, {-24, 24, -24, 24}, {0, 0, 0, 0}},
  {900, {-24, 24, -24, 24}, {0, 0, 0, 0}}, {900, {0, 0, 0, 0}, {0, 0, 0, 0}}};
#define KEYS(k) k, sizeof(k) / sizeof(k[0])
static const Move MOVES[] = {
  {"forward", 1, true, false, nullptr, 0, "default"}, {"backward", 2, true, false, nullptr, 0, "default"},
  {"left", 3, true, false, nullptr, 0, "left"}, {"right", 4, true, false, nullptr, 0, "right"},
  {"dance", 0, true, false, KEYS(DANCE), "happy"}, {"wave", 0, false, false, KEYS(WAVE), "happy"},
  {"look_left", 0, false, true, KEYS(LOOK_LEFT), "left"}, {"look_right", 0, false, true, KEYS(LOOK_RIGHT), "right"},
  {"look_up", 0, false, true, KEYS(LOOK_UP), "surprised"}, {"look_down", 0, false, true, KEYS(LOOK_DOWN), "focus"},
  {"look_around", 0, false, false, KEYS(LOOK_AROUND), "focus"}};
static const int MOVE_COUNT = sizeof(MOVES) / sizeof(MOVES[0]);
inline int findMove(const char* name) {
  for (int i = 0; i < MOVE_COUNT; i++) if (!strcmp(MOVES[i].name, name)) return i;
  return -1;
}

inline float smooth01(float u) { u = u < 0 ? 0 : (u > 1 ? 1 : u); return u * u * (3 - 2 * u); }

class Motion {
 public:
  explicit Motion(const Gait& straight = GAIT, const Gait& turning = TURN_GAIT) : straight_(straight), turning_(turning), g_(straight) { reset(); }
  float out[NJ];                 // what to hold now
  float speed = 1.0f;            // 0.3-1: slower walks

  // As at power-on. Only while the servos are off: the pose jumps.
  void reset() { sitPose(out); posture_ = goal_ = SITTING; playing_ = wanted_ = -1; go_ = 0; key_ = -1; T_ = 0; held_ = false; }
  void play(int m) { if (m >= 0 && m < MOVE_COUNT) { wanted_ = m; goal_ = STANDING; } }
  void goTo(Posture p) { wanted_ = -1; goal_ = p; stopping_ = true; }
  void stop() { if (playing_ >= 0 || wanted_ >= 0) { wanted_ = -1; goal_ = rising() || posture_ == STANDING ? STANDING : SITTING; stopping_ = true; } }

  int playing() const { return playing_; }
  Posture posture() const { return posture_; }
  bool looping() const { return (playing_ >= 0 && MOVES[playing_].loop) || (wanted_ >= 0 && MOVES[wanted_].loop); }
  bool still() const { return wanted_ < 0 && T_ <= 0 && goal_ == posture_ && (playing_ < 0 || held_); }

  void tick(float dt) {
    float q[NJ];
    if (T_ > 0) {                                                     // on the way from one pose to the next
      t_ += dt;
      float k = smooth01(t_ / T_);
      for (int j = 0; j < NJ; j++) q[j] = from_[j] + (to_[j] - from_[j]) * k;
      if (t_ >= T_) { T_ = 0; arrived(); }
    } else if (playing_ >= 0 && MOVES[playing_].walk) walk(q, dt);
    else { memcpy(q, out, sizeof(q)); next(); }
    for (int j = 0; j < NJ; j++) {                                    // the last word: speed and end stops
      float most = (j < 4 ? g_.hipRate : g_.liftRate) * dt, d = q[j] - out[j];
      out[j] += d > most ? most : (d < -most ? -most : d);
      out[j] = out[j] < LO[j] ? LO[j] : (out[j] > HI[j] ? HI[j] : out[j]);
    }
  }

  void standPose(float* q) const { for (int l = 0; l < 4; l++) { q[l] = l < 2 ? FRONT_STAND : REAR_STAND; q[4 + l] = 0; } }
  void sitPose(float* q) const { standPose(q); for (int l = 4; l < NJ; l++) q[l] = LIFT_SIT; }

 private:
  Gait straight_, turning_, g_;                                      // g_: the one in use
  Posture posture_ = SITTING, goal_ = SITTING, coming_ = STANDING;
  int playing_ = -1, wanted_ = -1, key_ = -1;
  bool stopping_ = false, held_ = false;
  float from_[NJ], to_[NJ], t_ = 0, T_ = 0, phase_ = 0, go_ = 0;

  bool rising() const { return T_ > 0 && goal_ == STANDING && posture_ == SITTING; }
  void to(const float* q, float ms) {
    memcpy(from_, out, sizeof(from_)); memcpy(to_, q, sizeof(to_));
    float need = 0;                                                   // smoothstep is 1.5 times as fast in its middle
    for (int j = 0; j < NJ; j++) need = fmaxf(need, 1.5f * fabsf(to_[j] - from_[j]) / (j < 4 ? g_.hipRate : g_.liftRate));
    t_ = 0; T_ = fmaxf(ms / 1000, need);
    if (T_ <= 0) T_ = 0.001f;
  }
  void keyPose(const Key& k) {
    float q[NJ];
    standPose(q);
    for (int l = 0; l < 4; l++) { q[l] += k.hip[l]; q[4 + l] += k.lift[l]; }
    to(q, k.ms);
  }
  void home(Posture p, float ms) { float q[NJ]; p == SITTING ? sitPose(q) : standPose(q); to(q, ms); }

  void arrived() {
    if (playing_ < 0) { posture_ = coming_; return; }
    const Move& m = MOVES[playing_];
    if (stopping_ || wanted_ >= 0) { finish(); return; }
    if (++key_ < m.count) { keyPose(m.keys[key_]); return; }
    if (m.loop) { key_ = 0; keyPose(m.keys[0]); }
    else if (m.hold) held_ = true;
    else playing_ = -1;
  }
  void finish() { playing_ = -1; held_ = false; coming_ = STANDING; home(STANDING, 500); }     // back to standing, then whatever comes next
  void next() {
    if (playing_ >= 0) { if (wanted_ >= 0 || stopping_) finish(); return; }                    // it was holding a look
    stopping_ = false;
    if (goal_ != posture_) { coming_ = goal_; home(goal_, RISE_MS); return; }
    if (wanted_ < 0) return;
    playing_ = wanted_; wanted_ = -1; held_ = false;
    phase_ = 0; go_ = 0; key_ = 0;
    g_ = MOVES[playing_].walk > 2 ? turning_ : straight_;
    if (MOVES[playing_].walk == 2) { g_.front = -straight_.rear; g_.rear = -straight_.front; }          // the same walk, seen in a mirror
    if (!MOVES[playing_].walk) keyPose(MOVES[playing_].keys[0]);
  }

  // One foot: on the floor it goes back (from +1 to -1), then through the air to the front again.
  void leg(float ph, float& along, float& up) const {
    ph -= floorf(ph);
    if (ph < g_.duty) { along = 1 - 2 * ph / g_.duty; up = 0; return; }
    float u = (ph - g_.duty) / (1 - g_.duty);
    along = -cosf(u * (float)M_PI); up = sinf(u * (float)M_PI);
  }
  void walk(float* q, float dt) {
    static const float PAIRS[4] = {0, 0.5f, 0.5f, 0}, ONES[4] = {0.75f, 0.25f, 0.5f, 0};
    const int w = MOVES[playing_].walk;
    bool end = stopping_ || wanted_ >= 0;
    go_ += (end ? -1 : 1) * dt * g_.hz * speed;                       // steps grow and fade over one stride
    if (go_ > 1) go_ = 1;
    if (go_ <= 0 && end) { finish(); standPose(q); return; }
    float grow = smooth01(go_ < 0 ? 0 : go_);
    phase_ += dt * g_.hz * speed;
    phase_ -= floorf(phase_);
    standPose(q);
    for (int l = 0; l < 4; l++) {
      bool left = l == 0 || l == 2;
      float way = w == 1 ? 1 : w == 2 ? -1 : (w == 3) == left ? -1 : 1, along, up;
      leg(phase_ + (g_.crawl > 0.5f ? ONES : PAIRS)[l], along, up);
      q[l] += grow * ((l < 2 ? g_.front - FRONT_STAND : g_.rear - REAR_STAND) + g_.reach * way * along);
      q[4 + l] += grow * (g_.stance + g_.height * up);
    }
  }
};
