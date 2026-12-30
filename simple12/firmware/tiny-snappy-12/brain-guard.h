#pragma once
// Who may move the robot: the person always, the AI only while the person lets it and only while it keeps talking.
// No Arduino in here, so tests/logic_test.cpp runs exactly this code on a computer. The rules are those of the other two robots. One task (motion) owns it.
#include <stdint.h>

class BrainGuard {
 public:
  uint32_t silentMs = 1000, holdMs = 20000, maxMoveMs = 4000;
  enum Act { NONE, END_MOVE, SILENT };

  bool allowed() const { return allowed_; }                          // off at power-on, off again after a person's STOP
  bool held(uint32_t now) const { return held_ && (int32_t)(heldUntil_ - now) > 0; }
  bool mayDrive(uint32_t now) const { return allowed_ && !held(now); }
  bool driving() const { return driving_; }

  void allow(bool on) { allowed_ = on; held_ = false; if (!on) { driving_ = timed_ = false; } }
  void personMoved(uint32_t now) { held_ = true; heldUntil_ = now + holdMs; driving_ = timed_ = false; }
  void personStopped() { allow(false); }

  void hear(uint32_t now) { heard_ = now; }
  // The AI asks for a movement. ms: how long a walk may last, counted from when it really begins; 0 = a movement that ends by itself.
  // most: for an order with an amount ("walk 300 mm"), which ends by itself and may take longer.
  bool start(uint32_t now, uint32_t ms, uint32_t most = 0) {
    if (!mayDrive(now)) return false;
    heard_ = now; driving_ = true; timed_ = ms > 0; begun_ = false;
    if (most < maxMoveMs) most = maxMoveMs;
    ms_ = ms > most ? most : ms;
    return true;
  }
  // Every tick. playing: the walk asked for is under way (not still standing up for it).
  Act tick(uint32_t now, bool playing) {
    held_ = held(now);
    if (!driving_) return NONE;
    if (now - heard_ > silentMs) { driving_ = timed_ = false; return SILENT; }
    if (!timed_) return NONE;
    if (!begun_) { if (playing) { begun_ = true; end_ = now + ms_; } return NONE; }
    if ((int32_t)(now - end_) >= 0) { timed_ = false; return END_MOVE; }
    return NONE;
  }

 private:
  bool allowed_ = false, held_ = false, driving_ = false, timed_ = false, begun_ = false;
  uint32_t heldUntil_ = 0, heard_ = 0, end_ = 0, ms_ = 0;
};

// Walks, dances and marches (loops) from a person: whoever asked must keep asking, or it stops. So a lost phone, a closed page
// or a crashed script can't leave it walking. And from anybody, the AI too: after a long walk the servos get a rest.
class LoopGuard {
 public:
  uint32_t silentMs = 1000, longestMs = 60000, restMs = 30000;
  enum Act { NONE, STOP_SILENT, STOP_REST };

  bool resting(uint32_t now) const { return resting_ && (int32_t)(restUntil_ - now) > 0; }
  void hear(uint32_t now) { heard_ = now; }
  uint32_t left() const { return worked_ < longestMs ? longestMs - worked_ : 0; }          // ms it may still walk before its rest
  // Every tick. looping: a loop is under way or about to be. brains: it is the AI's, which BrainGuard watches.
  Act tick(uint32_t now, bool looping, bool brains) {
    uint32_t dt = now - last_ > 100 ? 20 : now - last_;              // (the first tick)
    last_ = now;
    resting_ = resting(now);
    if (!looping) { worked_ = worked_ > dt * longestMs / restMs ? worked_ - dt * longestMs / restMs : 0; return NONE; }
    worked_ += dt;
    if (worked_ >= longestMs || resting_) {
      if (!resting_) { resting_ = true; restUntil_ = now + restMs; }
      return STOP_REST;
    }
    return !brains && now - heard_ > silentMs ? STOP_SILENT : NONE;
  }

 private:
  bool resting_ = false;
  uint32_t heard_ = 0, last_ = 0, worked_ = 0, restUntil_ = 0;
};

// What the AI may ask for. Never a joint angle, never "off" or "centre".
inline bool brainMayPlay(const char* n) {
  static const char* const OK[] = {"forward", "backward", "left", "right", "dance", "wave", "pinch", "claws_up", "claws_down", "look_up", "look_down"};
  auto same = [](const char* a, const char* b) { while (*a && *a == *b) { a++; b++; } return *a == *b; };
  for (const char* k : OK) if (same(n, k)) return true;
  return false;
}
