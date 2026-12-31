#pragma once
// Where it is: the gyroscope's heading and counted steps, from the moment it was last told where it stood (on the dock, or by the computer that
// saw the marker). Plain C++, no Arduino: tests/ and sim/ run exactly this code. mm and degrees; x forward and y left of where it was told; heading + = left.
// It drifts: see ../../finding-the-dock.md for how much.
#include <math.h>
#include "motion.h"

class Gyro {                     // turns the motion chip's three rates into one: around the vertical, however the board is mounted
 public:
  bool ready = false;            // it has lain still long enough to know its own zero
  float rate = 0;                // degrees a second, + = to the left
  float scale = 1;               // from "calibrate": the chip may be 3 % off
  void lost() { ready = false; rate = 0; n_ = 0; }
  // still: the servos are off, or have held one pose for a while. g: accelerometer, any unit. w: gyroscope, degrees a second. One sample every tick.
  void feed(const float* g, const float* w, bool still) {
    if (still) {
      if (n_ == 0) for (int i = 0; i < 3; i++) { sumW_[i] = sumG_[i] = 0; lo_[i] = 1e9f; hi_[i] = -1e9f; }
      for (int i = 0; i < 3; i++) { sumW_[i] += w[i]; sumG_[i] += g[i]; lo_[i] = fminf(lo_[i], w[i]); hi_[i] = fmaxf(hi_[i], w[i]); }
      if (++n_ >= WINDOW) {
        bool calm = true;
        for (int i = 0; i < 3; i++) calm &= hi_[i] - lo_[i] < 2.5f && fabsf(sumW_[i] / n_) < 15;                    // nobody is carrying it
        const float len = sqrtf(sumG_[0] * sumG_[0] + sumG_[1] * sumG_[1] + sumG_[2] * sumG_[2]);
        if (calm && len > 0) {
          for (int i = 0; i < 3; i++) { zero_[i] = sumW_[i] / n_; up_[i] = sumG_[i] / len; }
          ready = true;
        }
        n_ = 0;
      }
    } else n_ = 0;
    rate = 0;
    if (ready) for (int i = 0; i < 3; i++) rate += (w[i] - zero_[i]) * up_[i] * scale;
  }
 private:
  static const int WINDOW = 50;  // one second
  int n_ = 0;
  float sumW_[3], sumG_[3], lo_[3], hi_[3], zero_[3] = {0, 0, 0}, up_[3] = {0, 0, 1};
};

class Place {
 public:
  float x = 0, y = 0, heading = 0, walked = 0;                        // walked: mm since it was told
  uint8_t style = USUAL;                                             // the set of walks in use: Motion::walking(). Its speeds are counted
  bool known = false;                                                // nobody has told it since it was switched on, or it was carried
  float ahead = 1, back = 1, drift = 0;                              // learned: share of the usual speed, and mm to the left for every mm forward
  // learn: both this place and the last one it was told are good to a few mm. What it believed against what is true then says how it really walks.
  void set(float X, float Y, float H, bool learn = false) {
    if (known && learn && good_ && ahead_ > 120 && !other_) {
      const float h = (heading + H) / 2 * (float)M_PI / 180, dx = X - x, dy = Y - y;
      ahead = within(ahead * (1 + 0.6f * within((dx * cosf(h) + dy * sinf(h)) / ahead_, -0.3f, 0.3f)), 0.6f, 1.4f);
      drift = within(drift + 0.7f * within((dy * cosf(h) - dx * sinf(h)) / ahead_, -0.2f, 0.2f), -0.3f, 0.3f);
    }
    // (the gentle walk and the sprint slide differently: they neither teach these numbers nor use them, so the way into the dock stays as good as it was)
    x = X; y = Y; heading = H; walked = ahead_ = 0; known = true; good_ = learn; other_ = false;
  }
  // Every tick. walk, going: from Motion::going(). With a gyroscope its rate counts, without one the usual speed of turning (poor).
  void tick(float dt, int walk, float going, bool hasGyro, float rate) {
    const float w = hasGyro ? rate : walk == 3 ? usual(3) * going : walk == 4 ? -usual(3) * going : 0;
    const float h = (heading + w * dt / 2) * (float)M_PI / 180;
    heading += w * dt;
    if (walk != 1 && walk != 2) return;
    const bool extra = style >= GENTLE_WALK;
    const float f = (walk == 1 ? usual(1) * (extra ? 1 : ahead) : -usual(2) * (extra ? 1 : back)) * going * dt, l = extra ? 0 : f * drift;
    x += f * cosf(h) - l * sinf(h); y += f * sinf(h) + l * cosf(h);
    walked += fabsf(f);
    if (walk == 1 && !extra) ahead_ += f; else other_ = true;
  }
  float usual(int walk) const { return gaitOf(walk, style).speed; }
 private:
  float ahead_ = 0;              // mm forward since it was told
  bool good_ = false, other_ = false;
};

// Keeps a walk straight or on a line, and says when a turn or a walk must begin to end.
class Heading {
 public:
  void hold(float at) { at_ = at; way_ = HOLD; }
  // Along the line y = 0 of the place it was told, ahead: towards +x (into the dock). It leans towards the line, 25 degrees at most, and against its own sideways drift.
  void line() { way_ = LINE; }
  void free() { way_ = FREE; }
  float target(const Place& p) const { return way_ == LINE ? within(-atanf(p.y / 110) * 180 / (float)M_PI, -25, 25) - atanf(p.drift) * 180 / (float)M_PI : at_; }
  float steer(const Place& p) const { return way_ == FREE ? 0 : within((target(p) - p.heading) * 0.12f, -0.9f, 0.9f); }
 private:
  enum { FREE, HOLD, LINE } way_ = FREE;
  float at_ = 0;
};

// One order with an amount: "turn 30 degrees", "walk 200 mm", "follow the line until x = 0". It says when the walk must begin to end.
class Errand {
 public:
  enum Kind { NONE, TURN, WALK, BACK, LINE };
  // -> the movement to play, or nullptr: nothing to do
  const char* begin(Kind k, float v, const Place& p, Heading& h) {
    kind_ = NONE;
    if (!(fabsf(v) < 5000)) return nullptr;
    const float left = k == TURN ? fabsf(v) : k == LINE ? v - p.x : v;
    if (left < 1) return nullptr;
    kind_ = k; want_ = k == LINE ? v : left; walked_ = p.walked; from_ = p.heading; sign_ = v < 0 ? -1 : 1; past_ = 0;
    if (k == LINE) h.line(); else if (k == TURN) h.free(); else h.hold(p.heading);
    return k == TURN ? (v > 0 ? "left" : "right") : k == BACK ? "backward" : "forward";
  }
  void cancel() { kind_ = NONE; }
  bool on() const { return kind_ != NONE; }
  bool toDock() const { return kind_ == LINE; }
  // Every tick while the walk is playing. True once: stop now. toCome: from the movement code. rate: degrees a second, now
  bool enough(const Place& p, float toCome, float rate) {
    if (kind_ == NONE) return false;
    past_ += (rate - past_) * 0.02f;                                  // about one stride's mean
    const float v = kind_ == TURN ? fmaxf(fabsf(past_), 0.6f * p.usual(3)) : kind_ == BACK ? p.usual(2) * (p.style >= GENTLE_WALK ? 1 : p.back) : p.usual(1) * (p.style >= GENTLE_WALK ? 1 : p.ahead);
    const float done = kind_ == TURN ? (p.heading - from_) * sign_ : kind_ == LINE ? p.x : p.walked - walked_;
    if (want_ - done > v * toCome) return false;
    kind_ = NONE;
    return true;
  }
 private:
  Kind kind_ = NONE;
  float want_ = 0, walked_ = 0, from_ = 0, sign_ = 1, past_ = 0;
};
