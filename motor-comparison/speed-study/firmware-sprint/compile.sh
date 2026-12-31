#!/bin/sh
# Compiles both sketches for their ESP32-S3 boards, in a copy with a made-up WiFi password. Nothing is uploaded.
cd "$(dirname "$0")/../../.." || exit 1
mkdir -p .work/speed-sprint/tiny-snappy-12 .work/speed-sprint/eye-screen
for s in tiny-snappy-12 eye-screen; do
  cp motor-comparison/speed-study/firmware-sprint/$s/*.h motor-comparison/speed-study/firmware-sprint/$s/*.ino .work/speed-sprint/$s/
  printf '#pragma once\n#define AP_PASS "compile-test-only"\n#define NETWORK_SSID "x"\n#define NETWORK_PASS "xxxxxxxx"\n' > .work/speed-sprint/$s/wifi-secrets.h
  .tools/bin/arduino-cli --config-file .tools/arduino.yaml compile -b esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,CDCOnBoot=cdc,PartitionScheme=app3M_fat9M_16MB \
    --warnings all --build-path .work/speed-sprint/build-$s .work/speed-sprint/$s > .work/speed-sprint/$s.txt 2>&1 || { grep -A4 "error" .work/speed-sprint/$s.txt; exit 1; }
  echo "$s"; grep "speed-sprint/$s.*warning" .work/speed-sprint/$s.txt; grep -E "^(Sketch uses|Global variables)" .work/speed-sprint/$s.txt
done
