#pragma once
// Two LEDs as eyes. They can only be on, off or dim, so a mood is a rhythm. While somebody is sent the microphone's sound they never go
// dark for longer than a blink: dark eyes mean nobody is listening. No Arduino in here: tests/logic_test.cpp runs it.
#include <stdint.h>
#include <string.h>

class Eyes {
 public:
  // The names are those the program on the computer and Sesame's page use.
  bool set(const char* name) {
    for (int i = 0; i < COUNT; i++) if (!strcmp(name, NAMES[i])) { mood_ = i; return true; }
    return false;
  }
  const char* name() const { return NAMES[mood_]; }
  bool micOn = false;            // sound is being sent
  bool listening = false;        // somebody was called by name and is being listened to: steady light
  bool asleep = false;           // nothing has happened for a long time

  // Brightness 0-4095 of the left and the right eye.
  void levels(uint32_t now, uint16_t& left, uint16_t& right) const {
    const uint16_t ON = 4095, DIM = 500;
    uint32_t t = now % 4000;
    bool blink = t < 130;
    left = right = blink ? 0 : ON;
    if (listening) { left = right = ON; return; }
    if (asleep) { left = right = micOn ? DIM : 0; return; }
    const char* m = NAMES[mood_];
    if (!strcmp(m, "happy")) { bool b = t < 120 || (t > 240 && t < 360) || (t > 480 && t < 600); left = right = b ? 0 : ON; }
    else if (!strcmp(m, "love")) { uint32_t h = now % 1000; left = right = h < 120 || (h > 240 && h < 360) ? ON : DIM; }
    else if (!strcmp(m, "sad")) left = right = blink ? 0 : DIM;
    else if (!strcmp(m, "angry")) left = right = now % 300 < 100 ? DIM : ON;
    else if (!strcmp(m, "surprised")) left = right = ON;
    else if (!strcmp(m, "sleepy")) left = right = t < 2000 ? DIM : (micOn && t > 2200 ? DIM / 2 : 0);
    else if (!strcmp(m, "thinking")) { bool a = now % 800 < 400; left = a ? ON : DIM; right = a ? DIM : ON; }
    else if (!strcmp(m, "left")) right = DIM;
    else if (!strcmp(m, "right")) left = DIM;
  }

 private:
  static constexpr const char* NAMES[] = {"default", "happy", "sad", "angry", "surprised", "sleepy", "focus", "left", "right", "thinking", "love"};
  static const int COUNT = 11;
  int mood_ = 0;
};
