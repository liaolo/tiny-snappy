// The eyes of Tiny Snappy with 12 servos, on a Waveshare ESP32-S3-LCD-3.16. It only listens: the camera board tells it over WiFi what to show.
// Without WiFi or without the camera board it shows calm eyes by itself. It never touches the motion chip's wires (GPIO 15 and 7).
// Not tried on the real screen yet. Board settings as for tiny-snappy-12: see ../README.md.
#include <WiFi.h>
#include <WiFiUdp.h>

#include "board.h"
#include "eye-shape.h"
#if __has_include("wifi-secrets.h")
#include "wifi-secrets.h"
#else
#error "Copy the robot's own wifi-secrets.h into this folder: the eyes use the same WiFi."
#define AP_PASS ""
#endif
#ifndef NETWORK_SSID
#define NETWORK_SSID ""
#define NETWORK_PASS ""
#endif
#define AP_SSID "Tiny-Snappy"        // the robot's own hotspot, when there is no home WiFi
#define EYES_PORT 8312               // the same number as in tiny-snappy-12/config.h
#define UPSIDE_DOWN 0                // 1: the eyes stand on their head
#define BRIGHTNESS 200               // of 255. Lower saves a little battery

Panel panel;
Face face;
WiFiUDP udp;
bool panelOk = false;
uint32_t heardMs = 0;

// Home WiFi first, then the robot's hotspot, in turn until one answers.
void keepWifi() {
  static uint32_t triedMs = 0;
  static bool home = false, listening = false;
  if (WiFi.status() == WL_CONNECTED) {
    if (!listening) listening = udp.begin(EYES_PORT);
    if (heardMs && millis() - heardMs < 20000) { triedMs = millis(); return; }
    if (millis() - triedMs < 30000) return;                          // joined, but the robot is not here: try the other one
  } else if (triedMs && millis() - triedMs < 12000) return;
  if (listening) { udp.stop(); listening = false; }
  triedMs = millis();
  home = !home && strlen(NETWORK_SSID);
  WiFi.disconnect();
  if (home) WiFi.begin(NETWORK_SSID, NETWORK_PASS); else WiFi.begin(AP_SSID, AP_PASS);
}

void hear() {
  while (int n = udp.parsePacket()) {
    char s[80];
    const IPAddress from = udp.remoteIP(), me = WiFi.localIP(), mask = WiFi.subnetMask();
    int got = udp.read(s, sizeof(s) - 1);
    if (n >= (int)sizeof(s) || got <= 0) continue;
    s[got] = 0;
    if (((uint32_t)from & (uint32_t)mask) != ((uint32_t)me & (uint32_t)mask)) continue;      // only from this network
    if (readMessage(s, face.state)) heardMs = millis() | 1;
  }
}

// Straight into the picture memory, turned a quarter: a dot (x, y) of the lying picture is row x, column 319 - y of the panel.
void draw(uint16_t* to) {
  static const uint8_t R = 0x5F, G = 0xE9, B = 0xF7;
  for (int e = 0; e < 2; e++) {
    const int cx = WIDE / 2 + (int)lroundf(e ? EYE_X : -EYE_X), cy = TALL / 2;
    for (int x = -BOX_W / 2; x < BOX_W / 2; x++) {
      const int X = cx + x;
      if (X < 0 || X >= WIDE) continue;
      uint16_t* row = to + (UPSIDE_DOWN ? WIDE - 1 - X : X) * PANEL_W;
      for (int y = -BOX_H / 2; y < BOX_H / 2; y++) {
        const int a = (int)(face.dot(x + .5f, y + .5f, e ? 1 : -1) * 255);
        row[UPSIDE_DOWN ? cy + y : PANEL_W - 1 - cy - y] = a ? ((R * a / 255) >> 3) << 11 | ((G * a / 255) >> 2) << 5 | (B * a / 255) >> 3 : 0;
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
  panelOk = panel.begin();
  if (panelOk) for (uint16_t* f : panel.frame) memset(f, 0, PANEL_W * PANEL_H * 2);
  else Serial.println(F("The screen did not start."));
}

void loop() {
  static uint32_t last = 0, drawnMs = 0;
  static int back = 1;
  keepWifi();
  hear();
  const uint32_t now = millis();
  if (heardMs && now - heardMs > 5000) { face.state = State(); heardMs = 0; }              // the camera board is gone: calm eyes
  if (now - last < 33) { delay(2); return; }
  face.tick(now, now - last);
  last = now;
  if (panelOk) {
    draw(panel.frame[back]);
    panel.show(back);
    back = !back;
    if (!drawnMs) { drawnMs = now; panel.light(BRIGHTNESS); }        // the light goes on when there is something to see
  }
}
