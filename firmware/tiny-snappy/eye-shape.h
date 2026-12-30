#pragma once
// What an eye looks like, one row of pixels at a time. Whole numbers only (the ESP32-S2 has no floating-point unit) and
// no Arduino, so tests/eyes_test.cpp draws the same eyes on a computer.
#include <math.h>
#include <stdint.h>
#include <string.h>

static const int EYE_PX = 160;          // the round screen: 160 x 160 dots, 18 mm

// A mood. lid: how much of the eye the upper lid covers, in 1/64 of its height. slant: the lid's slope, 1/64 of a dot
// a dot, positive = lower at the outer corner (sad), negative = lower at the inner one (angry). cheek: how far a cheek pushes up from below, dots
// (happy). size: 1/64 of normal. dx, dy: where it looks, dots.
struct Mood { const char* name; uint8_t lid; int8_t slant; uint8_t cheek; uint8_t size; int8_t dx, dy; };
static const Mood MOODS[] = {
  {"default", 0, 0, 0, 64, 0, 0},      {"happy", 0, 0, 62, 64, 0, 4},      {"sad", 14, 26, 0, 60, 0, 6},
  {"angry", 14, -30, 0, 64, 0, 0},     {"surprised", 0, 0, 0, 74, 0, 0},   {"sleepy", 38, 0, 0, 64, 0, 4},
  {"focus", 20, 0, 0, 64, 0, 0},       {"left", 0, 0, 0, 64, -14, 0},      {"right", 0, 0, 0, 64, 14, 0},
  {"thinking", 10, 0, 0, 60, 10, -12}, {"love", 0, 0, 40, 72, 0, 0},
};

struct Row {                             // what is lit in one row: from a to b, less a hole from c to d. 1/16 dots
  int16_t a = 0, b = 0, c = 0, d = 0;
  bool operator!=(const Row& o) const { return a != o.a || b != o.b || c != o.c || d != o.d; }
};

inline int32_t isqrt32(int32_t v) {
  int32_t r = 0, bit = 1 << 30;
  while (bit > v) bit >>= 2;
  for (; bit; bit >>= 2) {
    if (v >= r + bit) { v -= r + bit; r = (r >> 1) + bit; }
    else r >>= 1;
  }
  return r;
}
inline int halfWidth16(int r16, int dy16) {                    // of a circle, dy off its middle
  int32_t v = (int32_t)r16 * r16 - (int32_t)dy16 * dy16;
  return v > 0 ? isqrt32(v) : 0;
}

struct EyePose { int cx, cy, r; const Mood* mood; int open; bool outerRight; };   // dots; open: 64 = open, 0 = shut

// Where an eye goes. inward: dots towards the other eye. (x, y): where the robot looks, + = its own right, and down. Both
// eyes shift by the same amount, no further than keeps the inner one on its round screen.
inline EyePose placeEye(int r, int inward, int x, int y, const Mood* mood, int open, bool viewerRight) {
  int room = EYE_PX / 2 - r * mood->size / 64;
  if (room < 0) room = 0;
  if (inward > room) inward = room;
  int most = room - inward;
  x = x > most ? most : (x < -most ? -most : x);
  int off = (viewerRight ? -inward : inward) - x, far = (inward + (x < 0 ? -x : x));
  int tall = isqrt32(room * room - far * far);                 // up and down: what the round edge leaves
  y = y > tall ? tall : (y < -tall ? -tall : y);
  return {EYE_PX / 2 + off, EYE_PX / 2 + y, r, mood, open, viewerRight};
}

inline Row eyeRow(const EyePose& e, int y) {
  Row row;
  int r16 = e.r * 16 * e.mood->size / 64;
  int dy16 = (y - e.cy) * 16 + 8;
  int tall16 = r16 * e.open / 64;                              // a blink squashes it to a line
  if (tall16 < 40) tall16 = 40;
  if (dy16 > tall16 || dy16 < -tall16) return row;
  int hw = halfWidth16(r16, (int)((int32_t)dy16 * r16 / tall16));
  int a = -hw, b = hw;
  if (e.mood->lid || e.mood->slant) {                          // the upper lid: lit only below its edge
    int edge16 = -tall16 + 2 * tall16 * e.mood->lid / 64;      // its height in the middle of the eye
    int s = e.outerRight ? e.mood->slant : -e.mood->slant;     // edge at x: edge16 + s * x / 64
    if (!s) { if (dy16 < edge16) return row; }
    else {
      int x = (dy16 - edge16) * 64 / s;
      if (s > 0) { if (x < b) b = x; } else { if (x > a) a = x; }
    }
  }
  if (b <= a) return row;
  int mid = e.cx * 16;
  row.a = mid + a; row.b = mid + b;
  if (e.mood->cheek && e.open > 40) {
    int c16 = r16 + 10 * 16;                                   // the cheek: a wider circle rising from below
    int w = halfWidth16(c16, dy16 - (r16 + c16 - e.mood->cheek * 16));
    if (w > 0) { row.c = mid - w; row.d = mid + w; }
  }
  return row;
}

inline int lit16(const Row& r, int x) {                        // how much of dot x is lit, 0-16: smooth edges
  int p = x * 16, q = p + 16;
  auto overlap = [&](int a, int b) { int lo = a > p ? a : p, hi = b < q ? b : q; return hi > lo ? hi - lo : 0; };
  int v = overlap(r.a, r.b) - (r.d > r.c ? overlap(r.a > r.c ? r.a : r.c, r.b < r.d ? r.b : r.d) : 0);
  return v < 0 ? 0 : v;
}
