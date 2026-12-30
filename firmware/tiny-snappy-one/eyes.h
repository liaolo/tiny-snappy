#pragma once
// Snappy's eyes on its own screens: Waveshare's 0.71 inch DualEye LCD Module, two round 160 x 160 GC9D01 screens on one
// SPI bus. Seven wires: the module's schematic pulls both resets and both backlights to where they need to be, so RST1,
// RST2, BL1 and BL2 stay unplugged. The start-up commands are from Waveshare's demo for the module. Only the parts of a
// row that changed are sent, one eye a call; the servos' task interrupts this one whenever it is due.
#include <Arduino.h>
#include <SPI.h>

#include "config.h"
#include "eye-shape.h"

// Sesame's face names, for its companion app and old habits: the nearest mood
static const char* const FACE_ALIASES[][2] = {
  {"idle", "default"}, {"stand", "default"}, {"walk", "default"}, {"rest", "sleepy"}, {"wave", "happy"}, {"dance", "happy"},
  {"cute", "happy"}, {"excited", "love"}, {"confused", "thinking"}, {"point", "focus"}, {"dead", "sleepy"}, {"freaky", "surprised"},
};

class Eyes {
 public:
  void begin() {
    for (int8_t p : {EYES_CS1, EYES_CS2}) { pinMode(p, OUTPUT); digitalWrite(p, HIGH); }
    pinMode(EYES_DC, OUTPUT);
    spi_.begin(EYES_CLK, -1, EYES_DIN, -1);
    delay(20);                                    // the module's own power-on reset takes about 1 ms
    startScreens();
    shades(EYES_COLOUR, shade_[0]);
    shades(EYES_LISTEN_COLOUR, shade_[1]);
  }

  // Dark, to save the battery. The green dot still shows while the microphone is on; without it the screens sleep too (their
  // backlights stay on: the module has no spare wire for them here).
  void dark(bool d) { dark_ = d; }
  bool listening() const { return green_; }

  // Battery and dock share a pin each with the eyes. Between two pictures nothing listens to these pins: read, and give them back.
  float volts(uint8_t pin) {
    uint32_t mv = analogReadMilliVolts(pin);
    pinMode(pin, OUTPUT);
    digitalWrite(pin, HIGH);
    return mv / 1000.0f * SENSE_DIVIDER;
  }

  // The signs of being heard: a green dot under each eye while the microphone is on, green eyes while it listens to you.
  void hearing(bool micOn, bool listening) {
    if (micOn != dot_) { dot_ = micOn; dotDue_[0] = dotDue_[1] = true; }
    if (listening != green_) { green_ = listening; repaint_[0] = repaint_[1] = true; }
  }

  bool set(String name) {
    name.toLowerCase();
    if (name.startsWith("talk_")) name = name.substring(5);
    for (auto& a : FACE_ALIASES) if (name == a[0]) name = a[1];
    for (const Mood& m : MOODS) if (name == m.name) { mood_ = &m; return true; }
    return false;
  }
  const char* name() const { return mood_->name; }

  void update() {
    uint32_t now = millis();
    if (now - lastMs_ < 12) return;               // one eye each time: both about 40 times a second
    lastMs_ = now;
    bool sleep = dark_ && !dot_ && !green_ && blank_ >= 4;
    if (sleep != asleep_) {
      if (sleep) { both(0x28); both(0x10); wokeMs_ = 0; }
      else { both(0x11); wokeMs_ = now; }         // it needs 120 ms before it can show
      asleep_ = sleep;
    }
    if (asleep_) return;
    if (wokeMs_ && now - wokeMs_ < 130) return;
    if (wokeMs_) { both(0x29); wokeMs_ = 0; }
    blank_ = dark_ && !green_ ? min(blank_ + 1, 4) : 0;
    if (side_ == 0) {
      // A blink is 190 ms: down quickly, up a little slower. Now and then two in a row.
      if (!blinkMs_ && now >= nextBlink_) blinkMs_ = now;
      open_ = 64;
      if (blinkMs_) {
        uint32_t t = now - blinkMs_;
        open_ = t < 70 ? 64 - t * 64 / 70 : (t < 190 ? (t - 70) * 64 / 120 : 64);
        if (t >= 190) { blinkMs_ = 0; nextBlink_ = now + (random(100) < 25 ? 140 : random(2200, 5200)); }
      }
      if (now >= nextGlance_) {                   // between blinks they drift to a new spot
        gx_ = random(100) < 55 ? 0 : random(-9, 10); gy_ = random(100) < 70 ? 0 : random(-5, 6);
        nextGlance_ = now + random(900, 3200);
      }
      x_ += step(gx_ + mood_->dx - x_); y_ += step(gy_ + mood_->dy - y_);
    }
    draw(side_);
    side_ ^= 1;
  }

 private:
  SPIClass spi_ = SPIClass(HSPI);
  const Mood* mood_ = &MOODS[0];
  Row shown_[2][EYE_PX];
  uint16_t shade_[2][17], line_[EYE_PX];          // cyan and green, black to full, in the order the screen wants its bytes
  bool dot_ = false, green_ = false, dotDue_[2] = {false, false}, repaint_[2] = {false, false};
  int side_ = 0, open_ = 64, gx_ = 0, gy_ = 0, x_ = 0, y_ = 0;
  bool dark_ = false, asleep_ = false;
  int blank_ = 0;
  uint32_t wokeMs_ = 0;
  uint32_t lastMs_ = 0, blinkMs_ = 0, nextBlink_ = 2500, nextGlance_ = 1500;

  static void shades(uint32_t colour, uint16_t* out) {
    for (int k = 0; k < 17; k++) {
      uint32_t r = ((colour >> 16) & 255) * k / 16, g = ((colour >> 8) & 255) * k / 16, b = (colour & 255) * k / 16;
      if (EYES_SWAP_RED_BLUE) { uint32_t t = r; r = b; b = t; }
      uint16_t c = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);
      out[k] = (c >> 8) | (c << 8);
    }
  }
  static int step(int d) { return d > 2 ? (d + 2) / 3 : (d < -2 ? (d - 2) / 3 : (d > 0) - (d < 0)); }
  static int csOf(int side) { return (side ^ EYES_SWAP_SIDES) ? EYES_CS2 : EYES_CS1; }

  void draw(int side) {                           // side 0 = the robot's left eye, on the viewer's right
    // Both screens are turned so that x runs to the viewer's right. The eyes move together; each is drawn towards the
    // other by EYES_INWARD_MM, to sit closer than the two screens do.
    EyePose pose = placeEye((int)lroundf(EYES_DIAMETER_MM / 2 / 0.1125f), (int)lroundf(EYES_INWARD_MM / 0.1125f), x_, y_, mood_,
                            open_, side == 0);
    spi_.beginTransaction(SPISettings(EYES_SPI_HZ, MSBFIRST, SPI_MODE0));
    digitalWrite(csOf(side), LOW);
    for (int y = 0; y < EYE_PX; y++) {
      Row now = blank_ ? Row() : eyeRow(pose, y), &was = shown_[side][y];
      if (!(now != was) && !(repaint_[side] && now.b > now.a)) continue;
      if (y >= DOT_TOP) dotDue_[side] = true;     // the eye was drawn over the dot
      int a = EYE_PX * 16, b = 0;                 // the dots that either row lights
      for (const Row& s : {now, was}) if (s.b > s.a) { a = min(a, (int)s.a); b = max(b, (int)s.b); }
      a = constrain(a / 16, 0, EYE_PX - 1); b = constrain((b + 15) / 16, a + 1, EYE_PX);
      for (int x = a; x < b; x++) line_[x] = shade_[green_][lit16(now, x)];
      window(a, y, b - 1, y);
      spi_.writeBytes((const uint8_t*)&line_[a], (b - a) * 2);
      was = now;
    }
    repaint_[side] = false;
    if (dotDue_[side]) drawDot(side);
    digitalWrite(csOf(side), HIGH);
    spi_.endTransaction();
  }

  static const int DOT_TOP = 149, DOT = 7;
  void drawDot(int side) {                        // 0.8 mm, at the bottom of the round screen
    dotDue_[side] = false;
    for (int y = 0; y < DOT; y++) {
      if (shown_[side][DOT_TOP + y].b > shown_[side][DOT_TOP + y].a) continue;   // the eye is there now
      for (int x = 0; x < DOT; x++) {
        int dx = x - DOT / 2, dy = y - DOT / 2;
        line_[x] = shade_[1][dot_ && dx * dx + dy * dy <= 10 ? 16 : 0];
      }
      window(EYE_PX / 2 - DOT / 2, DOT_TOP + y, EYE_PX / 2 + DOT / 2, DOT_TOP + y);
      spi_.writeBytes((const uint8_t*)line_, DOT * 2);
    }
  }

  void command(uint8_t c, const uint8_t* data = nullptr, int n = 0) {
    digitalWrite(EYES_DC, LOW);
    spi_.write(c);
    digitalWrite(EYES_DC, HIGH);
    if (n) spi_.writeBytes(data, n);
  }
  void both(uint8_t c) {
    spi_.beginTransaction(SPISettings(EYES_SPI_HZ, MSBFIRST, SPI_MODE0));
    for (int side = 0; side < 2; side++) { digitalWrite(csOf(side), LOW); command(c); digitalWrite(csOf(side), HIGH); }
    spi_.endTransaction();
  }
  void window(int x0, int y0, int x1, int y1) {
    const uint8_t x[4] = {0, (uint8_t)x0, 0, (uint8_t)x1}, y[4] = {0, (uint8_t)y0, 0, (uint8_t)y1};
    command(0x2A, x, 4); command(0x2B, y, 4); command(0x2C);
  }

  void startScreens() {
    // command, how many bytes follow, the bytes
    static const uint8_t START[] = {
      0xFE, 0, 0xEF, 0,
      0x80, 1, 0xFF, 0x81, 1, 0xFF, 0x82, 1, 0xFF, 0x83, 1, 0xFF, 0x84, 1, 0xFF, 0x85, 1, 0xFF, 0x86, 1, 0xFF, 0x87, 1, 0xFF,
      0x88, 1, 0xFF, 0x89, 1, 0xFF, 0x8A, 1, 0xFF, 0x8B, 1, 0xFF, 0x8C, 1, 0xFF, 0x8D, 1, 0xFF, 0x8E, 1, 0xFF, 0x8F, 1, 0xFF,
      0x3A, 1, 0x05, 0xEC, 1, 0x01, 0x74, 7, 0x02, 0x0E, 0, 0, 0, 0, 0, 0x98, 1, 0x3E, 0x99, 1, 0x3E, 0xB5, 2, 0x0D, 0x0D,
      0x60, 4, 0x38, 0x0F, 0x79, 0x67, 0x61, 4, 0x38, 0x11, 0x79, 0x67,
      0x64, 6, 0x38, 0x17, 0x71, 0x5F, 0x79, 0x67, 0x65, 6, 0x38, 0x13, 0x71, 0x5B, 0x79, 0x67,
      0x6A, 2, 0, 0, 0x6C, 7, 0x22, 0x02, 0x22, 0x02, 0x22, 0x22, 0x50,
      0x6E, 32, 3, 3, 1, 1, 0, 0, 0x0F, 0x0F, 0x0D, 0x0D, 0x0B, 0x0B, 9, 9, 0, 0, 0, 0, 0x0A, 0x0A, 0x0C, 0x0C, 0x0E, 0x0E,
      0x10, 0x10, 0, 0, 2, 2, 4, 4,
      0xBF, 1, 0x01, 0xF9, 1, 0x40, 0x9B, 1, 0x3B, 0x93, 3, 0x33, 0x7F, 0, 0x7E, 1, 0x30,
      0x70, 6, 0x0D, 2, 8, 0x0D, 2, 8, 0x71, 3, 0x0D, 2, 8, 0x91, 2, 0x0E, 0x09, 0xC3, 1, 0x19, 0xC4, 1, 0x19, 0xC9, 1, 0x3C,
      0xF0, 6, 0x53, 0x15, 0x0A, 4, 0, 0x3E, 0xF2, 6, 0x53, 0x15, 0x0A, 4, 0, 0x3A,
      0xF1, 6, 0x56, 0xA8, 0x7F, 0x33, 0x34, 0x5F, 0xF3, 6, 0x52, 0xA4, 0x7F, 0x33, 0x34, 0xDF,
    };
    spi_.beginTransaction(SPISettings(EYES_SPI_HZ, MSBFIRST, SPI_MODE0));
    for (int side = 0; side < 2; side++) {
      digitalWrite(csOf(side), LOW);
      for (size_t i = 0; i < sizeof(START); i += 2 + START[i + 1]) command(START[i], &START[i + 2], START[i + 1]);
      // The two panels are mounted a half turn apart (Waveshare's demo turns one by 90 and the other by 270 degrees)
      const uint8_t turn = ((csOf(side) == EYES_CS1) != EYES_UPSIDE_DOWN) ? 0xF0 : 0x30;
      command(0x36, &turn, 1);
      command(0x11);                              // wake
      digitalWrite(csOf(side), HIGH);
    }
    delay(200);
    memset(line_, 0, sizeof(line_));
    for (int side = 0; side < 2; side++) {
      digitalWrite(csOf(side), LOW);
      window(0, 0, EYE_PX - 1, EYE_PX - 1);
      for (int y = 0; y < EYE_PX; y++) spi_.writeBytes((const uint8_t*)line_, sizeof(line_));
      command(0x29);                              // show
      digitalWrite(csOf(side), HIGH);
    }
    spi_.endTransaction();
  }
};
