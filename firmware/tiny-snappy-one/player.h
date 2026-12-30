#pragma once
// Plays Snappy's recorded movements: no Arduino in here, so tests/host can run exactly this code on a computer.
#include <math.h>
#include <stdint.h>
#include <string.h>

static const int NJ = 18;          // 9 a side: middle leg 3, rear leg 3, arm 3 (turn, lift, claw)

enum Posture : uint8_t { SITTING = 0, STANDING = 1, CLAWS_UP = 2, ANY = 3 };   // ANY: a clip for when it has fallen over

struct Clip {
  const char* name;
  const int16_t (*frames)[NJ];   // milliradians, Snappy's joint order
  uint16_t count;
  uint8_t hz;
  bool loop;                     // a loop's last frame leads back into its first
  bool fullSpeed;                // a jump played slowly is not a jump
  Posture from, to;
  const char* face;              // what the eyes do meanwhile
};

struct ServoDef {
  const char* joint;
  uint8_t board, channel;
  int8_t dir;                    // +1: a longer pulse turns the joint the way Snappy counts positive
  int16_t centre, lo, hi;        // milliradians: the joint's angle at 1500 us, and its limits
};

inline float smooth01(float u) {
  u = u < 0 ? 0 : (u > 1 ? 1 : u);
  return u * u * (3 - 2 * u);
}

// Joint angle -> pulse. Never leaves the servo's 180 degrees, whatever is asked.
inline int jointToMicros(const ServoDef& s, int8_t dir, float rad, float trimDeg, int midUs, int usPer90) {
  float lo = s.lo / 1000.0f, hi = s.hi / 1000.0f;
  rad = rad < lo ? lo : (rad > hi ? hi : rad);
  float us = dir * (rad - s.centre / 1000.0f) * (usPer90 / 1.5707963f) + trimDeg * usPer90 / 90.0f;
  us = us < -usPer90 ? -usPer90 : (us > usPer90 ? usPer90 : us);
  return midUs + (int)lroundf(us);
}

// On each side the rear hip may not turn further forward than the middle one: on the 3D model the two legs then meet.
// The gap is rear minus middle hip turn, radians, counted the same way on both sides. The recorded walks go down to -3
// degrees, and every one of their frames was checked on the exact shapes; anything else must stay at 0 or more.
static const int MIDDLE_HIP[2] = {0, NJ / 2}, REAR_HIP[2] = {3, NJ / 2 + 3};   // left, right
static const float CLOSEST_RECORDED = -0.0535f;
inline float hipGap(const float* q, int side) { return (q[REAR_HIP[side]] - q[MIDDLE_HIP[side]]) * (side ? -1 : 1); }
inline void keepHipsApart(float* q, int side, float least) {
  float d = (least - hipGap(q, side)) / 2 * (side ? -1 : 1);
  if (least > hipGap(q, side)) { q[REAR_HIP[side]] += d; q[MIDDLE_HIP[side]] -= d; }
}

static const int TRIM_MAX = 12;   // degrees. A horn's teeth are 17 apart, so more than this means: move the horn a tooth

// The last stop before the servos, for every source of movement: want (18 angles) -> safe, inside each joint's limits and
// with the hips apart. least: what the player allows now (Player::least). test[j]: a servo moved by hand, 0-180 degrees with 90
// its middle, or -1. Which way that servo turns may still be unknown, so it may only go as far as is safe both ways.
inline void safeAngles(const ServoDef* map, const int8_t* dir, const float* want, const float* least, const int16_t* test, float* safe) {
  for (int j = 0; j < NJ; j++) {
    float lo = map[j].lo / 1000.0f, hi = map[j].hi / 1000.0f, q = want[j];
    safe[j] = q > lo ? (q < hi ? q : hi) : lo;      // (not a number: the lower limit)
  }
  for (int s = 0; s < 2; s++) keepHipsApart(safe, s, least[s]);
  for (int j = 0; j < NJ; j++) {
    if (test[j] < 0) continue;
    float centre = map[j].centre / 1000.0f, reach = fminf(centre - map[j].lo / 1000.0f, map[j].hi / 1000.0f - centre);
    for (int s = 0; s < 2; s++)
      if (j == MIDDLE_HIP[s] || j == REAR_HIP[s]) {
        safe[j] = centre;
        keepHipsApart(safe, s, 0);
        centre = safe[j];
        reach = fminf(reach, fmaxf(0, hipGap(safe, s)));
      }
    float d = dir[j] * (test[j] - 90) * 0.01745329f;
    safe[j] = centre + (d > reach ? reach : (d < -reach ? -reach : d));
  }
}

class Player {
 public:
  Player(const Clip* clips, int n, const int16_t (*poses)[NJ], int rise, int sit, int up, int down, float maxRate, int restDown, int restUp)
      : clips_(clips), n_(n), poses_(poses), rise_(rise), sit_(sit), up_(up), down_(down), maxRate_(maxRate), restDown_(restDown), restUp_(restUp) {
    for (int j = 0; j < NJ; j++) out[j] = poses_[SITTING][j] / 1000.0f;
  }

  // Back to sitting, as at power-on. Only for when the servos are off: the pose jumps.
  void reset() {
    playing_ = wanted_ = -1; quick_ = rested_ = false; posture_ = goal_ = SITTING; t_ = 0; blend_ = 1; blendT_ = 0;
    for (int j = 0; j < NJ; j++) out[j] = poses_[SITTING][j] / 1000.0f;
  }

  float out[NJ];                 // the angles to hold now, rad
  float speed = 1.0f;
  float least[2] = {0, 0};       // the hip gap allowed now, left and right: below 0 only inside a recorded movement

  int find(const char* name) const {
    for (int i = 0; i < n_; i++)
      if (!strcmp(clips_[i].name, name)) return i;
    return -1;
  }
  void play(int clip) {
    if (clip < 0 || clip >= n_) return;
    if (clips_[clip].from == ANY) { wanted_ = -1; goal_ = clips_[clip].to; begin(clip); return; }   // at once: it is lying down
    quick_ = false;
    wanted_ = clip; goal_ = clips_[clip].from;
  }
  // Down onto its belly in 1.5 s, to switch the servos off for a while. It gets up again as quickly. (Snappy's own way of
  // sitting moves one leg at a time and takes 12 s: more current than a minute of standing.)
  void rest() { goTo(SITTING); quick_ = true; }
  bool rested() const { return rested_ && posture_ == SITTING; }
  void goTo(Posture p) { wanted_ = -1; goal_ = p; quick_ = false; if (loopingOrFree()) hold(); }
  // Stop: finish a change of posture (halfway through one it could fall), drop anything else.
  void stop() { goTo(playing_ >= 0 && isMove(playing_) ? clips_[playing_].to : posture_); if (playing_ >= 0 && !isMove(playing_)) hold(); }

  int playing() const { return playing_; }
  Posture posture() const { return posture_; }
  bool looping() const { return (playing_ >= 0 && clips_[playing_].loop) || (wanted_ >= 0 && clips_[wanted_].loop); }   // or about to
  bool still() const { return playing_ < 0 && wanted_ < 0 && goal_ == posture_ && blend_ >= blendT_; }

  void tick(float dt) {
    // From one movement to another always through the resting pose: straight across, arms and legs can meet on the 3D model.
    if (playing_ >= 0 && wanted_ != playing_ && (clips_[playing_].loop ? wanted_ >= 0 || goal_ != posture_ : wanted_ >= 0 && !isMove(playing_))) hold();
    else if (playing_ < 0 && blend_ >= blendT_ && (wanted_ >= 0 || goal_ != posture_)) next();

    float target[NJ];
    if (playing_ >= 0) {
      const Clip& c = clips_[playing_];
      t_ += dt * (c.fullSpeed ? 1.0f : speed);
      float length = (c.loop ? c.count : c.count - 1) / (float)c.hz;
      if (c.loop) { while (t_ >= length) t_ -= length; }
      else if (t_ >= length) {
        t_ = length;
        posture_ = c.to;
        sample(c, t_, target);
        blendTo(target, dt);
        playing_ = -1;
        startBlend(poses_[posture_]);
        return;
      }
      sample(c, t_, target);
    } else {
      for (int j = 0; j < NJ; j++) target[j] = poses_[posture_][j] / 1000.0f;
    }
    blendTo(target, dt);
  }

 private:
  const Clip* clips_;
  int n_;
  const int16_t (*poses_)[NJ];
  int rise_, sit_, up_, down_;
  float maxRate_;
  int restDown_, restUp_;
  bool quick_ = false, rested_ = false;          // asked for the quick way down; sat down that way
  int playing_ = -1, wanted_ = -1;
  Posture posture_ = SITTING, goal_ = SITTING;
  float t_ = 0, blend_ = 1, blendT_ = 0;
  float off_[NJ] = {0};          // what separated us from the new movement when it began, faded out over blendT_

  bool isMove(int c) const { return clips_[c].from != clips_[c].to; }
  bool loopingOrFree() const { return playing_ >= 0 && clips_[playing_].loop; }

  void sample(const Clip& c, float t, float* q) const {
    float f = t * c.hz;
    int a = (int)f;
    if (a > c.count - 1) a = c.count - 1;
    int b = c.loop ? (a + 1) % c.count : (a + 1 < c.count ? a + 1 : a);
    float u = f - a;
    for (int j = 0; j < NJ; j++) q[j] = (c.frames[a][j] + (c.frames[b][j] - c.frames[a][j]) * u) / 1000.0f;
  }
  void startBlend(const int16_t* first) {
    float worst = 0;
    for (int j = 0; j < NJ; j++) {
      off_[j] = out[j] - first[j] / 1000.0f;
      worst = fmaxf(worst, fabsf(off_[j]));
    }
    blend_ = 0;
    blendT_ = worst < 0.01f ? 0 : fmaxf(0.2f, 1.5f * worst / 2.5f);   // smoothstep peaks at 1.5 x its mean: 2.5 rad/s
  }
  void blendTo(const float* target, float dt) {
    blend_ += dt;
    float k = blendT_ > 0 ? 1 - smooth01(blend_ / blendT_) : 0, want[NJ], step = maxRate_ * dt;
    for (int j = 0; j < NJ; j++) want[j] = target[j] + off_[j] * k;
    for (int s = 0; s < 2; s++) {
      float recorded = playing_ >= 0 && blend_ >= blendT_ ? hipGap(target, s) : 0;
      least[s] = recorded < 0 ? fmaxf(recorded, CLOSEST_RECORDED) : 0;
    }
    for (int j = 0; j < NJ; j++) {
      float d = want[j] - out[j];
      out[j] += d > step ? step : (d < -step ? -step : d);
    }
  }
  void hold() { playing_ = -1; startBlend(poses_[posture_]); }
  void begin(int c) { if (c == restDown_) rested_ = true; else if (c == sit_) rested_ = false; playing_ = c; t_ = 0; startBlend(clips_[c].frames[0]); }
  void next() {
    if (posture_ == goal_) {
      if (wanted_ < 0) { hold(); return; }
      int c = wanted_;
      begin(c);
      if (!clips_[c].loop) { wanted_ = -1; goal_ = clips_[c].to; }
      return;
    }
    if (posture_ == SITTING) begin(rested_ ? restUp_ : rise_);
    else if (posture_ == CLAWS_UP) begin(down_);
    else begin(goal_ == SITTING ? (quick_ ? restDown_ : sit_) : up_);
  }
};
