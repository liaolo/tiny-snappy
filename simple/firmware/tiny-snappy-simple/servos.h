#pragma once
// 8 hobby servos and the two eye LEDs on one PCA9685. After power-on that board sends nothing until it is told to, so the servos
// stay off until wake() staggers them on. There is no spare pin for its OE input: if this chip stops, the board keeps repeating its
// last pulses until the watchdog restarts the chip (1 to 2 s), and the restart switches everything off.
#include <Preferences.h>
#include <Wire.h>
#include <esp_task_wdt.h>
#include <hal/wdt_hal.h>
#include <soc/rtc.h>

#include "config.h"
#include "eyes.h"
#include "servo-math.h"

class Servos {
 public:
  int8_t trim[NJ] = {0};         // degrees, saved in flash
  int8_t dir[NJ];
  bool boardFound = false;
  bool centring = false;         // assembly: every servo at 1500 us
  bool fault = false;            // the servo board stopped answering while the servos were on
  int16_t test[NJ];              // by hand from the web page: 0-180, -1 = follow the movement

  void begin() {
    for (int j = 0; j < NJ; j++) dir[j] = SERVO_MAP[j].dir;
    load();
    clearTests();
    Wire.begin(SERVO_SDA, SERVO_SCL, 200000);
    Wire.setTimeOut(10);                         // ms. A stuck wire must not hold up the 20 ms rhythm for long
    setUp();
  }
  bool on() const { return on_; }
  bool awake() const { return awake_ == NJ; }    // every servo is powered up and following
  bool testing() const { for (int16_t t : test) if (t >= 0) return true; return false; }
  void clearTests() { for (int16_t& t : test) t = -1; }

  void wake() {
    if (on_) return;
    setUp();                                     // fresh, every channel off
    if (!boardFound) { fault = true; return; }
    fault = false;
    on_ = true; awake_ = 0; bad_ = 0; lastWake_ = millis() - WAKE_STAGGER_MS;
  }
  void sleep() {
    on_ = false; awake_ = 0; centring = false; clearTests();
    if (boardFound) allOff();
  }

  // Every tick: the angles to hold, and the eyes. While waking, one more servo joins every WAKE_STAGGER_MS.
  void write(const float* q, const Eyes& eyes, uint32_t now) {
    if (!boardFound || (!on_ && now - checked_ > 2000)) {             // look for it now and then: a loose plug, or it lost its power
      if (now - checked_ < 500) return;
      checked_ = now;
      if (!running()) setUp();
      if (!boardFound) return;
    }
    if (on_ && awake_ < NJ && now - lastWake_ >= WAKE_STAGGER_MS) { awake_++; lastWake_ = now; }
    uint16_t us[NJ] = {0};
    for (int j = 0; on_ && j < awake_; j++) {
      float want = centring ? SERVO_MAP[j].centre : test[j] >= 0 ? byHand(j, dir[j], test[j]) : q[j];
      us[j] = toMicros(j, dir[j], want, trim[j], SERVO_MID_US, SERVO_US_PER_90);
    }
    keepBankAwake(us, now);
    uint16_t light[2];
    eyes.levels(now, light[0], light[1]);
    bool ok = send(us, light);
    if (!on_) { if (!ok) boardFound = false; return; }
    if (ok && now - checked_ > 500) { checked_ = now; ok = running(); }        // one that lost its power forgets everything
    bad_ = ok ? 0 : bad_ + 1;
    if (bad_ >= 5) { sleep(); fault = true; boardFound = false; }     // a tenth of a second without an answer: off
  }

  void save() {
    Preferences p;
    p.begin("servos8", false);
    p.putBytes("trim", trim, NJ);
    p.putBytes("dir", dir, NJ);
    p.end();
  }

 private:
  bool on_ = false;
  int awake_ = 0, bad_ = 0;
  uint32_t lastWake_ = 0, checked_ = 0, twitch_ = 0;

  void load() {
    Preferences p;
    p.begin("servos8", false);
    if (p.getBytesLength("trim") == NJ) p.getBytes("trim", trim, NJ);
    for (int8_t& t : trim) t = constrain(t, -TRIM_MAX, TRIM_MAX);
    if (p.getBytesLength("dir") == NJ) p.getBytes("dir", dir, NJ);
    for (int8_t& d : dir) d = d < 0 ? -1 : 1;
    p.end();
  }
  // Only while it rests, and only after it has moved once: until then nobody knows where that leg is.
  void keepBankAwake(uint16_t* us, uint32_t now) {
    if (on_) { twitch_ = now; moved_ |= awake(); return; }
    if (!KEEP_BANK_AWAKE_S || !moved_) return;
    uint32_t t = now - twitch_;
    if (t > KEEP_BANK_AWAKE_S * 1000UL + 600) { twitch_ = now; return; }
    if (t > KEEP_BANK_AWAKE_S * 1000UL) us[FL_LIFT] = toMicros(FL_LIFT, dir[FL_LIFT], LIFT_SIT + ((t / 150) % 2 ? 5 : 0), trim[FL_LIFT], SERVO_MID_US, SERVO_US_PER_90);
  }
  bool moved_ = false;

  // ----- the PCA9685, by its data sheet: MODE1 0x00, MODE2 0x01, four bytes a channel from 0x06, PRESCALE 0xFE
  static const uint8_t AWAKE = 0x20, ASLEEP = 0x30;                   // both with "next register by itself"; no all-call address
  static bool put(uint8_t reg, uint8_t v) {
    Wire.beginTransmission(PCA_ADDR);
    Wire.write(reg); Wire.write(v);
    return Wire.endTransmission() == 0;
  }
  static bool running() {                                             // still set up as we left it?
    Wire.beginTransmission(PCA_ADDR);
    Wire.write((uint8_t)0x00);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(PCA_ADDR, 1) != 1) return false;
    return (Wire.read() & 0x7F) == AWAKE;
  }
  void setUp() {
    const uint8_t scale = (PCA_OSC_HZ + 4096UL * 50 / 2) / (4096UL * 50) - 1;           // 50 pulses a second
    boardFound = allOff() && put(0x00, ASLEEP) && put(0xFE, scale) && put(0x01, 0x04) && allOff() && put(0x00, AWAKE);
    delayMicroseconds(600);                                           // its clock needs 500 us
  }
  static bool allOff() {
    Wire.beginTransmission(PCA_ADDR);
    const uint8_t off[5] = {0xFA, 0, 0, 0, 0x10};                     // "all channels": fully off
    Wire.write(off, 5);
    return Wire.endTransmission() == 0;
  }
  // Every channel, every tick, so one lost message is put right 20 ms later. 0 = no pulse. The pulses start one after another
  // within the 20 ms, so that the servos' motors don't all switch on at the same instant.
  static bool send(const uint16_t* us, const uint16_t* light) {
    uint8_t reg[1 + 4 * 16] = {0x06};
    for (int c = 0; c < 16; c++) reg[4 + 4 * c] = 0x10;               // fully off
    for (int j = 0; j < NJ; j++) {
      if (!us[j]) continue;
      uint16_t from = SERVO_MAP[j].channel * 440, to = from + (uint32_t)us[j] * 4096 / 20000;          // 7 x 440 + 512 < 4096
      uint8_t* r = &reg[1 + 4 * SERVO_MAP[j].channel];
      r[0] = from & 255; r[1] = from >> 8; r[2] = to & 255; r[3] = to >> 8;
    }
    for (int e = 0; e < 2; e++) {
      uint8_t* r = &reg[1 + 4 * (e ? EYE_RIGHT : EYE_LEFT)];
      uint16_t high = EYES_ON_LOW ? 4095 - light[e] : light[e];       // how long the pin is high
      if (high >= 4095) { r[1] = 0x10; r[3] = 0; }                    // always
      else if (high) { r[2] = high & 255; r[3] = high >> 8; }
    }
    Wire.beginTransmission(PCA_ADDR);
    Wire.write(reg, sizeof(reg));
    return Wire.endTransmission() == 0;
  }
};

// Two watchdogs over the motion task. If it misses its turn for WATCHDOG_MS the first restarts the chip; the second is a timer of
// its own that works even if the rest of the chip hangs. A restart switches the servos off.
class Watchdogs {
 public:
  void begin() {                                                    // from the motion task
    esp_task_wdt_config_t c = {.timeout_ms = WATCHDOG_MS, .idle_core_mask = 0, .trigger_panic = true};
    if (esp_task_wdt_reconfigure(&c) != ESP_OK) esp_task_wdt_init(&c);
    esp_task_wdt_add(nullptr);
    wdt_hal_init(&rtc_, WDT_RWDT, 0, false);
    wdt_hal_write_protect_disable(&rtc_);
    wdt_hal_config_stage(&rtc_, WDT_STAGE0, (uint32_t)((uint64_t)rtc_clk_slow_freq_get_hz() * WATCHDOG_MS * 2 / 1000), WDT_STAGE_ACTION_RESET_SYSTEM);
    wdt_hal_enable(&rtc_);
    wdt_hal_write_protect_enable(&rtc_);
  }
  void feed() {
    esp_task_wdt_reset();
    wdt_hal_write_protect_disable(&rtc_);
    wdt_hal_feed(&rtc_);
    wdt_hal_write_protect_enable(&rtc_);
  }
 private:
  wdt_hal_context_t rtc_ = RWDT_HAL_CONTEXT_DEFAULT();
};
