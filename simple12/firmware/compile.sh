#!/bin/sh
# Compiles both sketches for their ESP32-S3 boards, in a copy with a made-up WiFi password. Nothing is uploaded.
cd "$(dirname "$0")/../.." || exit 1
mkdir -p .work/simple12/tiny-snappy-12 .work/simple12/eye-screen
for s in tiny-snappy-12 eye-screen; do
  cp simple12/firmware/$s/*.h simple12/firmware/$s/*.ino .work/simple12/$s/
  printf '#pragma once\n#define AP_PASS "compile-test-only"\n#define NETWORK_SSID "x"\n#define NETWORK_PASS "xxxxxxxx"\n' > .work/simple12/$s/wifi-secrets.h
  .tools/bin/arduino-cli --config-file .tools/arduino.yaml compile -b esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,CDCOnBoot=cdc,PartitionScheme=app3M_fat9M_16MB \
    --warnings all --build-path .work/simple12/build-$s .work/simple12/$s > .work/simple12/$s.txt 2>&1 || { grep -A4 "error" .work/simple12/$s.txt; exit 1; }
  echo "$s"; grep "simple12/$s.*warning" .work/simple12/$s.txt; grep -E "^(Sketch uses|Global variables)" .work/simple12/$s.txt
done
