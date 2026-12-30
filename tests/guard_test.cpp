// The rules between person and AI, with the firmware's own guard.
#include <cstdio>
#include <initializer_list>
#include "../firmware/tiny-snappy/brain-guard.h"
static int bad = 0;
#define CHECK(c) do { if (!(c)) { bad++; printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)
int main() {
  for (uint32_t t0 : {0u, 4294966000u}) {                            // again across the clock's wrap at 49 days
    BrainGuard g; uint32_t t = t0;
    CHECK(!g.start(t, 1000));                                        // off at power-on
    g.allow(true);
    CHECK(g.start(t, 60000));                                        // an hour's walk is cut to maxMoveMs
    for (int i = 0; i < 100; i++) { t += 20; g.hear(t); CHECK(g.tick(t, false) == BrainGuard::NONE); }   // standing up first
    CHECK(g.tick(t, true) == BrainGuard::NONE);
    int ms = 0; while (g.tick(t, true) != BrainGuard::END_MOVE && ms < 9000) { t += 20; ms += 20; g.hear(t); }
    CHECK(ms == 4000);
    CHECK(g.start(t, 3000)); g.tick(t, true);
    ms = 0; while (g.tick(t, true) != BrainGuard::SILENT && ms < 9000) { t += 20; ms += 20; }            // the brain went silent
    CHECK(ms > 1000 && ms <= 1020);
    CHECK(g.tick(t, true) == BrainGuard::NONE);                      // said once
    CHECK(g.start(t, 0)); t += 1100; CHECK(g.tick(t, true) == BrainGuard::SILENT);                       // dance, too
    CHECK(g.start(t, 3000)); g.personMoved(t);                       // the person takes over
    CHECK(!g.driving() && !g.start(t + 19000, 1000) && g.start(t + 20001, 1000)); t += 20001;
    g.personStopped(); CHECK(!g.allowed() && !g.driving() && !g.start(t + 90000, 1000));                 // STOP lasts
    g.personMoved(t); CHECK(!g.start(t + 30000, 1000));
    g.allow(true); CHECK(g.start(t, 1000));
  }
  CHECK(brainMayPlay("forward", false) && brainMayPlay("wave", false));
  for (const char* n : {"jump", "get_up"}) CHECK(!brainMayPlay(n, false) && brainMayPlay(n, true));
  for (const char* n : {"off", "centre", "up_forward", "", "forwards", "for", "rise"}) CHECK(!brainMayPlay(n, true));
  for (uint32_t t0 : {0u, 4294966000u}) {                            // a person's walk
    LoopGuard l; uint32_t t = t0; int ms = 0;
    l.hear(t);
    for (int i = 0; i < 500; i++) { t += 20; if (i % 15 == 0) l.hear(t); CHECK(l.tick(t, true, false) == LoopGuard::NONE); }    // held: every 300 ms
    while (l.tick(t, true, false) == LoopGuard::NONE && ms < 9000) { t += 20; ms += 20; }
    CHECK(ms > 700 && ms <= 1020);                                   // let go, page gone, WiFi lost: it stops
    for (int i = 0; i < 100; i++) { t += 20; CHECK(l.tick(t, true, true) == LoopGuard::NONE); }                                  // the AI's own walk: BrainGuard's job
    for (int i = 0; i < 2000; i++) { t += 20; l.tick(t, false, false); }
    ms = 0; l.hear(t);
    while (l.tick(t, true, false) == LoopGuard::NONE && ms < 99000) { t += 20; ms += 20; l.hear(t); }
    CHECK(ms >= 59900 && ms <= 60100 && l.resting(t));               // a minute, then a rest, whoever asks
    ms = 0; while (l.resting(t) && ms < 99000) { t += 20; ms += 20; l.tick(t, false, false); }
    CHECK(ms >= 29900 && ms <= 30100);
    l.hear(t); CHECK(l.tick(t, true, false) == LoopGuard::NONE);
  }
  if (!bad) puts("guard: person before AI, dead-man, time limits all hold");
  return bad ? 1 : 0;
}
