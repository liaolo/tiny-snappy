#!/bin/sh
# Compiles both sketches for the DFR1154's chip, in a copy with a made-up WiFi password. Nothing is uploaded.
cd "$(dirname "$0")/../.." || exit 1
W=.work/simple; rm -rf $W/tiny-snappy-simple $W/servo-bank-test; mkdir -p $W
cp -R simple/firmware/tiny-snappy-simple simple/firmware/servo-bank-test $W/
printf '#pragma once\n#define AP_PASS "compile-test-only"\n#define NETWORK_SSID "x"\n#define NETWORK_PASS "xxxxxxxx"\n' > $W/tiny-snappy-simple/wifi-secrets.h
for s in tiny-snappy-simple servo-bank-test; do
  .tools/bin/arduino-cli --config-file .tools/arduino.yaml compile -b esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,CDCOnBoot=cdc,PartitionScheme=app3M_fat9M_16MB \
    --warnings all --build-path $W/build-$s $W/$s > $W/$s.txt 2>&1 || { grep -A4 "error" $W/$s.txt; exit 1; }
  echo "$s"; grep "simple/$s.*warning" $W/$s.txt; grep -E "^(Sketch uses|Global variables)" $W/$s.txt
done
rm -f $W/tiny-snappy-simple/wifi-secrets.h
