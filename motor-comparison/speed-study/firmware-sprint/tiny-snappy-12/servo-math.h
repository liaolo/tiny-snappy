#pragma once
// Which servo is where, and joint angle -> pulse. No Arduino in here: tests/logic_test.cpp runs it.
#include "motion.h"

struct ServoDef {
  const char* joint;
  uint8_t channel;               // of the servo board
  int8_t dir;                    // +1: a longer pulse turns the joint towards +. A guess until it is built; the web page's "Flip" changes it
  int8_t centre;                 // the joint's angle at 1500 us, where its horn goes on
};
static const ServoDef SERVO_MAP[NJ] = {                               // in motion.h's order. The centres together are a pose that clears everything, claws shut
  {"Middle left hip", 0, +1, -6},  {"Middle right hip", 1, -1, -6},  {"Rear left hip", 2, +1, 15},  {"Rear right hip", 3, -1, 15},
  {"Middle left leg", 4, +1, 37},  {"Middle right leg", 5, -1, 37},  {"Rear left leg", 6, +1, 37},  {"Rear right leg", 7, -1, 37},
  {"Left arm", 8, +1, -100},       {"Right arm", 9, -1, -100},       {"Left claw", 10, +1, 0},      {"Right claw", 11, -1, 0}};

static const int TRIM_MAX = 12;  // degrees. A horn's teeth are about 17 apart, so more than this means: move the horn a tooth

inline int toMicros(int j, int8_t dir, float deg, int trim, int midUs, int usPer90) {
  float us = (dir * (within(deg, LO[j], HI[j]) - SERVO_MAP[j].centre) + trim) * usPer90 / 90.0f;
  us = us < -usPer90 ? -usPer90 : (us > usPer90 ? usPer90 : us);
  return midUs + (int)lroundf(us);
}
// A servo moved by hand, 0-180 with 90 its middle. Which way it turns may still be unknown, so only as far as is safe both ways (a claw: 12 degrees).
inline float byHand(int j, int8_t dir, int value) {
  float reach = fminf(SERVO_MAP[j].centre - LO[j], HI[j] - SERVO_MAP[j].centre), d = dir * (value - 90);
  if (reach < 12) reach = 12;
  return SERVO_MAP[j].centre + within(d, -reach, reach);
}
