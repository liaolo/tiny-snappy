#pragma once
#include <math.h>
#include <stdint.h>
// When is the battery low? Plain C++, so that tests/battery_test.cpp can run it. Told the pack's voltage every BATTERY_EVERY_MS.
// While the servos pull, the pack reads lower than it is, so there are two limits: one with the servos on, one after they have been
// off for a while. Either one, for BATTERY_LOW_COUNT readings in a row, means: sit down, and move no more until it was charged.
// Both lie well above the converter's own switch-off (CONVERTER_OFF_V), which would drop the robot where it stands.
#define BATTERY_EVERY_MS 500
#define BATTERY_LOW_COUNT 8         // 4 s: a real low, not one hard step
#define BATTERY_SETTLE_MS 20000UL   // servos off this long: the pack has recovered, and what it reads is what is left

static_assert(BATTERY_LOW_V >= CONVERTER_OFF_V + 0.5f && BATTERY_LOW_REST_V > BATTERY_LOW_V, "The robot must sit down well before the converter switches off.");
static_assert(BATTERY_CHARGED_V > BATTERY_LOW_REST_V + 0.3f && BATTERY_CHARGED_V < 8.4f, "Only a charge may clear a low battery.");

struct LowBattery {
  float volts = 0;                  // smoothed; 0 = no pack seen (USB, or the resistors are not fitted)
  bool low = false;
  // true once, when it has just become low
  bool read(float v, bool servosOn, uint32_t offForMs, bool charging) {
    if (!(v >= 4.0f)) v = 0;        // also not a number
    volts = v && volts ? volts + (v - volts) * 0.3f : v;
    if (servosOn != wasOn_) { wasOn_ = servosOn; count_ = 0; }
    float limit = servosOn ? BATTERY_LOW_V : offForMs >= BATTERY_SETTLE_MS ? BATTERY_LOW_REST_V : 0;
    count_ = volts > 0 && volts < limit && !charging ? count_ + 1 : 0;
    if (low && volts > BATTERY_CHARGED_V) low = false;
    if (low || count_ < BATTERY_LOW_COUNT) return false;
    return low = true;
  }
 private:
  bool wasOn_ = false;
  int count_ = 0;
};
