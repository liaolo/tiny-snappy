#pragma once
// How the eyes look: plain C++ without Arduino, so that ../tests runs it on a computer. The picture lies on its side: 820 dots wide, 320 high, 12.1 dots
// a millimetre. At rest each eye is an upright bar of 5.8 x 11.7 mm, 43 mm apart, as in the 3D model.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static const int WIDE = 820, TALL = 320;
static const float DOTS = WIDE / 67.65f, EYE_X = 21.5f * DOTS;        // one eye's middle is this far from the middle of the screen
static const char* const MOODS[] = {"default", "happy", "sad", "angry", "surprised", "sleepy", "focus", "left", "right", "thinking", "love"};
static const int MOOD_COUNT = 11;

struct State { int mood = 0; bool mic = false, listen = false, asleep = false; };

// "snappy-eyes happy mic=0 listen=1 asleep=0", and nothing else
inline bool readMessage(const char* s, State& to) {
  char mood[12];
  int mic, listen, asleep, end = 0;
  if (sscanf(s, "snappy-eyes %11s mic=%1d listen=%1d asleep=%1d%n", mood, &mic, &listen, &asleep, &end) != 4 || s[end]) return false;
  for (int i = 0; i < MOOD_COUNT; i++) if (!strcmp(mood, MOODS[i])) { to.mood = i; to.mic = mic == 1; to.listen = listen == 1; to.asleep = asleep == 1; return true; }
  return false;
}

// One eye. mm; dx + = to the right, dy + = down. lid: how much is cut off above, tilt: more so towards the nose (+) or the outside (-), cheek: a curve from below
struct Look { float w, h, dx, dy, lid, tilt, cheek, light; bool heart; };
inline Look lookOf(int mood) {
  switch (mood) {
    case 1: return {7.5f, 10.5f, 0, 0, 0, 0, 6.0f, 1, false};         // happy
    case 2: return {5.8f, 10.5f, 0, 1.2f, 1.5f, -2.2f, 0, .8f, false};
    case 3: return {6.4f, 11, 0, .5f, 2.5f, 2.6f, 0, 1, false};       // angry
    case 4: return {7.6f, 15, 0, 0, 0, 0, 0, 1, false};
    case 5: return {6.4f, 2.6f, 0, 2.5f, 0, 0, 0, .55f, false};       // sleepy
    case 6: return {5.8f, 7.5f, 0, 0, 0, 0, 0, 1, false};
    case 7: return {5.8f, 11.7f, -4.5f, 0, 0, 0, 0, 1, false};        // left
    case 8: return {5.8f, 11.7f, 4.5f, 0, 0, 0, 0, 1, false};
    case 9: return {5.8f, 10, 2.5f, -3, 0, 0, 0, 1, false};           // thinking: up and aside
    case 10: return {11, 11, 0, 0, 0, 0, 0, 1, true};                 // love
    default: return {5.8f, 11.7f, 0, 0, 0, 0, 0, 1, false};
  }
}

class Face {
 public:
  State state;
  Look now = lookOf(0);
  // Every picture. t: ms. Everything glides to the new look in about a fifth of a second.
  void tick(uint32_t t, uint32_t dt) {
    Look to = lookOf(state.asleep && !state.mic ? 5 : state.mood);
    if (state.asleep && !state.mic) to.light = .12f;                  // nearly dark, but never quite
    if (state.listen) { to.w += 1.2f; to.light = 1; }
    const uint32_t b = t % 4700;                                      // a blink now and then, not while it listens
    if (!state.listen && !state.asleep && b < 140 && !to.heart) { to.h = 1.6f; to.lid = to.tilt = to.cheek = 0; }
    if (state.mic) to.light = fmaxf(to.light, .5f);                   // the microphone is on: the eyes are lit
    const float k = 1 - expf(-(float)dt / (b < 260 ? 35 : 70));
    now.w += (to.w - now.w) * k; now.h += (to.h - now.h) * k; now.dx += (to.dx - now.dx) * k; now.dy += (to.dy - now.dy) * k;
    now.lid += (to.lid - now.lid) * k; now.tilt += (to.tilt - now.tilt) * k; now.cheek += (to.cheek - now.cheek) * k; now.light += (to.light - now.light) * k;
    now.heart = to.heart;
  }
  // How bright this dot is, 0 to 1. x, y: dots from the middle of the eye at rest. outer: +1 for the eye on the right of the screen, -1 for the left
  float dot(float x, float y, int outer) const {
    x = x / DOTS - now.dx; y = y / DOTS - now.dy;
    float d;
    if (now.heart) {
      const float u = fabsf(x) / (now.w / 2), v = -y / (now.h / 2) + .1f, r = v - .62f * sqrtf(u < 1 ? u : 1);
      d = (sqrtf(u * u + r * r * 1.5f) - .95f) * now.w / 2;
    } else {
      const float r = fminf(.8f, fminf(now.w, now.h) / 2), qx = fabsf(x) - now.w / 2 + r, qy = fabsf(y) - now.h / 2 + r;
      d = hypotf(fmaxf(qx, 0), fmaxf(qy, 0)) + fminf(fmaxf(qx, qy), 0) - r;
      const float nose = -x * outer / (now.w / 2);                    // +1 at the side of the nose
      if (now.lid > .05f || fabsf(now.tilt) > .05f) d = fmaxf(d, -now.h / 2 + now.lid + now.tilt * nose - y);
      if (now.cheek > .1f) d = fmaxf(d, now.w * .75f - hypotf(x, y - now.h / 2 - now.w * .75f + now.cheek));     // a round cheek pushes up from below
    }
    const float a = .5f - d * DOTS;
    return (a < 0 ? 0 : a > 1 ? 1 : a) * now.light;
  }
};
static const int BOX_W = 260, BOX_H = 230;                            // everything an eye ever does fits in this many dots around its middle
