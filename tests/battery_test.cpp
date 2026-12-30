// The low-battery steps of firmware/tiny-snappy-one, with its own limits (run.sh copies them from config.h).
#include <cstdio>
#include "build/battery-config.h"
#include "../firmware/tiny-snappy-one/battery.h"
static int bad = 0;
#define CHECK(c) do { if (!(c)) { bad++; printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)
static int run(LowBattery& b, float v, bool on, uint32_t offFor, int n, bool charging = false) {   // after how many readings it became low; 0 = not
  for (int i = 1; i <= n; i++) if (b.read(v, on, on ? 0 : offFor + i * BATTERY_EVERY_MS, charging)) return i;
  return 0;
}
int main() {
  // the converter's own switch-off: 1.2 V and 1.35 V on EN, 100k on its board, the resistor in Build it
  CHECK(fabsf(1.2f * (100 + EN_RESISTOR_K) / EN_RESISTOR_K - CONVERTER_OFF_V) < 0.03f);
  CHECK(fabsf(1.35f * (100 + EN_RESISTOR_K) / EN_RESISTOR_K - CONVERTER_ON_V) < 0.03f);
  // the voltage reading may be 3 % off (two 1 % resistors and the chip) and must still come before the switch-off, in a usual
  // peak of the walk as well: 1.7 A above its mean, through 0.2 ohm of cells, board, fuse, plugs and wire
  CHECK(BATTERY_LOW_V * 0.97f - 1.7f * 0.2f > CONVERTER_OFF_V);
  { LowBattery b; CHECK(!run(b, 8.2f, true, 0, 1000) && !run(b, BATTERY_LOW_V + 0.05f, true, 0, 1000)); }             // under load
  { LowBattery b; run(b, 7.4f, true, 0, 20); int n = run(b, BATTERY_LOW_V - 0.1f, true, 0, 100); CHECK(n >= 8 && n <= 20); }
  { LowBattery b; run(b, 7.4f, true, 0, 20);                                                                        // one hard step is no low
    for (int i = 0; i < 200; i++) CHECK(!b.read(i % 8 == 0 ? 6.2f : 7.3f, true, 0, false)); }
  { LowBattery b; CHECK(!run(b, BATTERY_LOW_REST_V + 0.05f, false, 0, 1000)); }                                      // at rest
  { LowBattery b; int n = run(b, BATTERY_LOW_REST_V - 0.05f, false, 0, 1000); CHECK(n >= 40 && n <= 50); }           // only once settled
  { LowBattery b; run(b, 7.0f, true, 0, 100); CHECK(!b.low && !run(b, 7.0f, false, 0, 30) && !run(b, 7.3f, false, 15000, 200)); }   // recovering is not low
  { LowBattery b; run(b, 6.5f, true, 0, 100); CHECK(b.low);                                                         // low stays low
    run(b, 7.4f, false, 0, 2000); CHECK(b.low); run(b, 7.4f, true, 0, 50); CHECK(b.low);                            // it only recovered
    run(b, 0, false, 0, 5); CHECK(b.low); run(b, 8.3f, false, 0, 50); CHECK(!b.low); }                              // charged
  { LowBattery b; CHECK(!run(b, 0, false, 99999, 500) && !run(b, NAN, true, 0, 500) && !run(b, 3, true, 0, 500)); } // USB, no resistors
  { LowBattery b; CHECK(!run(b, 6.5f, false, 30000, 500, true)); }                                                  // on a live dock
  printf(bad ? "%d battery checks failed\n" : "battery: sits down first, under load and at rest\n", bad);
  return bad != 0;
}
