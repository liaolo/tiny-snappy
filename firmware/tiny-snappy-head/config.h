#pragma once
// Tiny Snappy's head board: camera, microphone and speaker. Everything you may want to change is here.

// Your home WiFi: copy wifi-secrets.example.h to wifi-secrets.h and type it there (git ignores that file).
#if __has_include("wifi-secrets.h")
#include "wifi-secrets.h"
#else
#error "Type your home WiFi first: copy wifi-secrets.example.h to wifi-secrets.h (same folder) and fill it in."
#define NETWORK_SSID ""
#define NETWORK_PASS ""
#endif
#define HOSTNAME "tiny-snappy-head"       // http://tiny-snappy-head.local

// --- Which board. 1 = Seeed XIAO ESP32S3 Sense (camera, microphone). 2 = AI-Thinker ESP32-CAM (camera only, no sound).
#define HEAD_BOARD 1

// --- Camera. An OV2640, OV3660 or OV5640 is recognised by itself. How the picture lies depends on the camera you bought and on
// how its ribbon runs, so look at http://tiny-snappy-head.local/frame first, then set these three.
#define CAMERA_FLIP 0                     // 1: the picture is upside down
#define CAMERA_MIRROR 0                   // 1: left and right are swapped. Upside down AND swapped = turned by 180: set both
#define CAMERA_ROTATE 0                   // 0, 90, 180 or 270: turned clockwise, by the program on the computer
#define CAMERA_QUALITY 12                 // JPEG: 10 = best, 30 = small files

// --- Sound
#define MIC_GAIN 8                        // the microphone is quiet. 1-32; lower it if loud speech crackles
#define SPEAKER_VOLUME 60                 // percent, the loudest it may ever be. A 20 mm speaker rattles near 100
// MAX98357A amplifier: BCLK to D3, LRC to D4, DIN to D5, VIN to 5V, GND to GND. Leave GAIN and SD unplugged.
#define SPEAKER_BCLK 4                    // D3
#define SPEAKER_LRC 5                     // D4
#define SPEAKER_DIN 6                     // D5
