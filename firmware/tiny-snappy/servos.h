#pragma once
// 22 hobby servos: 16 on a PCA9685, 6 on the ESP32's own PWM. Everything stays off until wake() has staggered them on.
#include <Adafruit_PWMServoDriver.h>
#include <Preferences.h>
#include <Wire.h>

#include "config.h"
#include "player.h"
#include "servo-map.h"

class Servos {
 public:
  int8_t trim[NJ] = {0};         // degrees, saved in flash
  int8_t dir[NJ];
  bool boardFound = false;

  void begin() {
    pinMode(SERVO_OE, OUTPUT);
    digitalWrite(SERVO_OE, HIGH);
    for (uint8_t p : DIRECT_PINS) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
    for (int j = 0; j < NJ; j++) dir[j] = SERVO_MAP[j].dir;
    load();
    clearTests();
    Wire.begin(SERVO_SDA, SERVO_SCL, 400000);
    Wire.beginTransmission(PCA_ADDR);
    boardFound = Wire.endTransmission() == 0;
    if (boardFound) {
      pca_.begin();
      pca_.setOscillatorFrequency(PCA_OSC_HZ);
      pca_.setPWMFreq(50);
      for (int c = 0; c < 16; c++) pca_.setPWM(c, 0, 4096);   // bit 12 of OFF: fully off
    }
    for (uint8_t p : DIRECT_PINS) { ledcAttach(p, 50, 14); ledcWrite(p, 0); }
  }

  bool on() const { return on_; }
  bool awake() const { return awake_ == NJ; }                       // every servo is powered up and following
  bool testing() const { for (int16_t t : test) if (t >= 0) return true; return false; }

  // Call every tick with the angles to hold and the player's `least`. Nothing reaches a servo without safeAngles(). While waking, one more servo joins every SOFT_START_STAGGER_MS.
  void write(const float* q, const float* least, uint32_t now) {
    if (!on_) return;
    if (awake_ < NJ && now - lastWake_ >= SOFT_START_STAGGER_MS) { awake_++; lastWake_ = now; }
    float want[NJ], safe[NJ], apart[2] = {0, 0};
    for (int j = 0; j < NJ; j++) want[j] = centring ? SERVO_MAP[j].centre / 1000.0f : q[j];
    safeAngles(SERVO_MAP, dir, want, centring ? apart : least, test, safe);
    for (int j = 0; j < awake_; j++) pulse(j, jointToMicros(SERVO_MAP[j], dir[j], safe[j], trim[j], SERVO_MID_US, SERVO_US_PER_90));
  }
  bool centring = false;         // assembly: every servo at 1500 us
  int16_t test[NJ];              // by hand from the web page or the CLI: 0-180 degrees, held to what is safe; -1 = follow the movement
  void clearTests() { for (int16_t& t : test) t = -1; }

  void wake() {
    if (on_) return;
    on_ = true; awake_ = 0; lastWake_ = millis() - SOFT_START_STAGGER_MS;
    memset(sent_, 0, sizeof(sent_));
    digitalWrite(SERVO_OE, LOW);
  }
  void sleep() {
    digitalWrite(SERVO_OE, HIGH);
    on_ = false; awake_ = 0; centring = false; clearTests();
    if (boardFound) for (int c = 0; c < 16; c++) pca_.setPWM(c, 0, 4096);
    for (uint8_t p : DIRECT_PINS) ledcWrite(p, 0);
  }

  void save() {
    Preferences p;
    p.begin("servos", false);
    p.putBytes("trim", trim, NJ);
    p.putBytes("dir", dir, NJ);
    p.end();
  }

 private:
  Adafruit_PWMServoDriver pca_ = Adafruit_PWMServoDriver(PCA_ADDR, Wire);
  bool on_ = false;
  int awake_ = 0;
  uint32_t lastWake_ = 0;
  uint16_t sent_[NJ] = {0};

  void load() {
    Preferences p;
    p.begin("servos", false);
    if (p.getBytesLength("trim") == NJ) p.getBytes("trim", trim, NJ);
    for (int8_t& t : trim) t = constrain(t, -TRIM_MAX, TRIM_MAX);
    if (p.getBytesLength("dir") == NJ) p.getBytes("dir", dir, NJ);
    p.end();
  }
  void pulse(int j, int us) {
    const ServoDef& s = SERVO_MAP[j];
    if (s.board == 0) {
      uint16_t ticks = (uint32_t)us * 4096 / 20000;
      if (boardFound && ticks != sent_[j]) { pca_.setPWM(s.channel, 0, ticks); sent_[j] = ticks; }
    } else {
      uint16_t duty = (uint32_t)us * 16384 / 20000;
      if (duty != sent_[j]) { ledcWrite(DIRECT_PINS[s.channel], duty); sent_[j] = duty; }
    }
  }
};
