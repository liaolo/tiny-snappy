#!/bin/sh
# Checks the movement tables, the player and the eyes on this computer (no robot needed), for both firmwares.
cd "$(dirname "$0")" && mkdir -p build
OLD=../firmware/tiny-snappy ONE=../firmware/tiny-snappy-one
c++ -std=c++17 -O1 -Wall -I$OLD -o build/host_test host_test.cpp && ./build/host_test \
  && c++ -std=c++17 -O1 -Wall -DONE_BOARD -I$ONE -o build/host_test_one host_test.cpp && ./build/host_test_one \
  && c++ -std=c++17 -O1 -Wall -o build/eyes_test eyes_test.cpp && ./build/eyes_test \
  && c++ -std=c++17 -O1 -Wall -o build/guard_test guard_test.cpp && ./build/guard_test \
  && grep -E '^#define (EN_RESISTOR|CONVERTER|BATTERY_)' $ONE/config.h > build/battery-config.h \
  && c++ -std=c++17 -O1 -Wall -o build/battery_test battery_test.cpp && ./build/battery_test \
  && cmp $OLD/brain-guard.h $ONE/brain-guard.h && cmp $OLD/eye-shape.h $ONE/eye-shape.h && cmp $OLD/captive-portal.h $ONE/captive-portal.h && echo "both firmwares: the same guard, eyes and page"
