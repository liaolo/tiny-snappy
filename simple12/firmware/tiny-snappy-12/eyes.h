#pragma once
// What the eyes should show. The drawing is done by the screen board (../eye-screen); this only keeps the mood and puts it in a line of text.
// No Arduino in here: tests/logic_test.cpp runs it.
#include <stdio.h>
#include <string.h>

class Eyes {
 public:
  bool set(const char* name) {   // the names are those the program on the computer and Sesame's page use
    for (int i = 0; i < COUNT; i++) if (!strcmp(name, NAMES[i])) { mood_ = i; return true; }
    return false;
  }
  const char* name() const { return NAMES[mood_]; }
  bool micOn = false;            // the microphone's sound is being sent to the computer
  bool listening = false;        // somebody was called by name and is being listened to
  bool asleep = false;           // nothing has happened for a long time
  // The message to the screen board, sent on every change and twice a second
  int line(char* to, size_t size) const { return snprintf(to, size, "snappy-eyes %s mic=%d listen=%d asleep=%d", name(), micOn, listening, asleep); }

  static constexpr const char* NAMES[] = {"default", "happy", "sad", "angry", "surprised", "sleepy", "focus", "left", "right", "thinking", "love"};
  static const int COUNT = 11;

 private:
  int mood_ = 0;
};
