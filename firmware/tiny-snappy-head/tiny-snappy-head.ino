// Tiny Snappy's head: a small WiFi camera, microphone and speaker for the program in brain/. It only hands over pictures and
// sound and plays what it is sent; it decides nothing, and stores nothing.
//
// Only devices on the same home network are answered. There is no password: anyone on your WiFi could look or listen.
//   port 80  GET  /frame    one JPEG, 640 x 480, taken now (header X-Rotate: see config.h)
//            GET  /status   JSON
//            POST /hush     stop talking at once
//   port 81  GET  /mic      16 kHz, 16 bit, one channel, no header, for as long as you stay connected. One listener at a time.
//                           Nothing is read from the microphone otherwise. The board's yellow light is on meanwhile.
//   port 82  POST /speak    the same format, played as it arrives
#include <ESP_I2S.h>
#include <ESPmDNS.h>
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <lwip/sockets.h>

#include "config.h"

#if HEAD_BOARD == 1
static const bool SOUND = true;
static const int MIC_CLK = 42, MIC_DATA = 41, LIGHT = 21;          // the light is on when its pin is low
static const camera_config_t PINS = {.pin_pwdn = -1, .pin_reset = -1, .pin_xclk = 10, .pin_sccb_sda = 40, .pin_sccb_scl = 39,
  .pin_d7 = 48, .pin_d6 = 11, .pin_d5 = 12, .pin_d4 = 14, .pin_d3 = 16, .pin_d2 = 18, .pin_d1 = 17, .pin_d0 = 15,
  .pin_vsync = 38, .pin_href = 47, .pin_pclk = 13};
#else
static const bool SOUND = false;
static const int MIC_CLK = -1, MIC_DATA = -1, LIGHT = -1;
static const camera_config_t PINS = {.pin_pwdn = 32, .pin_reset = -1, .pin_xclk = 0, .pin_sccb_sda = 26, .pin_sccb_scl = 27,
  .pin_d7 = 35, .pin_d6 = 34, .pin_d5 = 39, .pin_d4 = 36, .pin_d3 = 21, .pin_d2 = 19, .pin_d1 = 18, .pin_d0 = 5,
  .pin_vsync = 25, .pin_href = 23, .pin_pclk = 22};
#endif
static const int RATE = 16000;
static const uint32_t LONGEST_SPEECH = RATE * 2 * 20;               // 20 seconds

I2SClass mic, speaker;
bool cameraOk = false, micOk = false, speakerOk = false;
volatile bool listening = false, talking = false, hush = false;
const char* sensorName = "none";

// Only the home network: refuse anyone who isn't on the same subnet.
bool fromHome(httpd_req_t* r) {
  sockaddr_in6 a;
  socklen_t n = sizeof(a);
  uint32_t ip = 0;
  if (getpeername(httpd_req_to_sockfd(r), (sockaddr*)&a, &n) == 0)
    ip = a.sin6_family == AF_INET ? ((sockaddr_in*)&a)->sin_addr.s_addr : a.sin6_addr.un.u32_addr[3];
  uint32_t mask = (uint32_t)WiFi.subnetMask(), mine = (uint32_t)WiFi.localIP();
  if (ip && (ip & mask) == (mine & mask)) return true;
  httpd_resp_send_err(r, HTTPD_403_FORBIDDEN, "Home network only");
  return false;
}

esp_err_t busy(httpd_req_t* r, const char* why) {
  httpd_resp_set_status(r, "503 Service Unavailable");
  return httpd_resp_sendstr(r, why);
}

esp_err_t handleFrame(httpd_req_t* r) {
  if (!fromHome(r)) return ESP_OK;
  camera_fb_t* f = cameraOk ? esp_camera_fb_get() : nullptr;
  if (!f) return busy(r, "No picture from the camera");
  httpd_resp_set_type(r, "image/jpeg");
  httpd_resp_set_hdr(r, "Cache-Control", "no-store");
  char turn[4];
  snprintf(turn, sizeof(turn), "%d", CAMERA_ROTATE);
  httpd_resp_set_hdr(r, "X-Rotate", turn);
  esp_err_t e = httpd_resp_send(r, (const char*)f->buf, f->len);
  esp_camera_fb_return(f);
  return e;
}

esp_err_t handleStatus(httpd_req_t* r) {
  if (!fromHome(r)) return ESP_OK;
  char s[320];
  snprintf(s, sizeof(s),
           "{\"camera\":%s,\"sensor\":\"%s\",\"rotate\":%d,\"microphone\":%s,\"speaker\":%s,\"listening\":%s,\"talking\":%s,"
           "\"rate\":%d,\"psram\":%s,\"rssi\":%d,\"uptime\":%lu}",
           cameraOk ? "true" : "false", sensorName, CAMERA_ROTATE, micOk ? "true" : "false", speakerOk ? "true" : "false",
           listening ? "true" : "false", talking ? "true" : "false", RATE, psramFound() ? "true" : "false", (int)WiFi.RSSI(),
           (unsigned long)(millis() / 1000));
  httpd_resp_set_type(r, "application/json");
  return httpd_resp_sendstr(r, s);
}

esp_err_t handleHush(httpd_req_t* r) {
  if (!fromHome(r)) return ESP_OK;
  hush = talking;
  return httpd_resp_sendstr(r, "OK");
}

esp_err_t handleMic(httpd_req_t* r) {
  if (!fromHome(r)) return ESP_OK;
  if (!micOk) return busy(r, "No microphone");
  static int16_t buf[512];                                          // 32 ms (this server has one task: one listener)
  httpd_resp_set_type(r, "application/octet-stream");
  if (LIGHT >= 0) digitalWrite(LIGHT, LOW);
  listening = true;
  mic.readBytes((char*)buf, sizeof(buf));                           // stale sound from before
  for (;;) {
    size_t n = mic.readBytes((char*)buf, sizeof(buf)) / 2;
    if (!n) break;
    for (size_t i = 0; i < n; i++) buf[i] = constrain((int)buf[i] * MIC_GAIN, -32768, 32767);
    if (httpd_resp_send_chunk(r, (const char*)buf, n * 2) != ESP_OK) break;      // they hung up
  }
  listening = false;
  if (LIGHT >= 0) digitalWrite(LIGHT, HIGH);
  return ESP_FAIL;                                                  // close the connection
}

esp_err_t handleSpeak(httpd_req_t* r) {
  if (!fromHome(r)) return ESP_OK;
  if (!speakerOk) return busy(r, "No speaker");
  if (r->content_len == 0 || r->content_len > LONGEST_SPEECH || r->content_len % 2) {
    httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "Send 16 kHz 16 bit mono, 20 seconds at most");
    return ESP_FAIL;
  }
  static int16_t in[512], out[1024];
  const int volume = constrain(SPEAKER_VOLUME, 0, 100) * 256 / 100;
  size_t left = r->content_len, have = 0;
  hush = false;
  talking = true;
  while (left && !hush) {
    int n = httpd_req_recv(r, (char*)in + have, min(left, sizeof(in) - have));
    if (n <= 0) break;                                              // the connection was lost: stop here
    left -= n; have += n;
    size_t samples = have / 2;
    for (size_t i = 0; i < samples; i++) out[2 * i] = out[2 * i + 1] = (int16_t)((int)in[i] * volume / 256);
    speaker.write((uint8_t*)out, samples * 4);
    if (have & 1) ((char*)in)[0] = ((char*)in)[have - 1];
    have &= 1;
  }
  memset(out, 0, sizeof(out));
  for (int i = 0; i < 6; i++) speaker.write((uint8_t*)out, sizeof(out));         // push the end out, then silence
  talking = false;
  if (left) return ESP_FAIL;
  return httpd_resp_sendstr(r, "OK");
}

httpd_handle_t serve(int port, int ctrl) {
  httpd_config_t c = HTTPD_DEFAULT_CONFIG();
  c.server_port = port;
  c.ctrl_port = ctrl;
  c.max_open_sockets = 3;
  c.lru_purge_enable = true;
  c.stack_size = 6144;
  httpd_handle_t h = nullptr;
  if (httpd_start(&h, &c) != ESP_OK) Serial.printf("Server on port %d did not start\n", port);
  return h;
}
void on(httpd_handle_t h, const char* path, httpd_method_t how, esp_err_t (*f)(httpd_req_t*)) {
  httpd_uri_t u = {};
  u.uri = path; u.method = how; u.handler = f;
  if (h) httpd_register_uri_handler(h, &u);
}

void startCamera() {
  camera_config_t c = PINS;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_VGA;                                     // 640 x 480
  c.jpeg_quality = CAMERA_QUALITY;
  bool roomy = psramFound();
  c.fb_count = roomy ? 2 : 1;
  c.fb_location = roomy ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode = roomy ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;
  if (!roomy) Serial.println("PSRAM is off: choose Tools > PSRAM > OPI PSRAM and upload again.");
  esp_err_t e = esp_camera_init(&c);
  if (e != ESP_OK) { Serial.printf("Camera not found (0x%x): push its flat cable in and lock it.\n", e); return; }
  cameraOk = true;
  sensor_t* s = esp_camera_sensor_get();
  bool ov3660 = s->id.PID == OV3660_PID;                            // this one is made upside down and too colourful
  sensorName = ov3660 ? "OV3660" : s->id.PID == OV2640_PID ? "OV2640" : s->id.PID == OV5640_PID ? "OV5640" : "other";
  s->set_vflip(s, CAMERA_FLIP ^ ov3660);
  s->set_hmirror(s, CAMERA_MIRROR);
  if (ov3660) { s->set_brightness(s, 1); s->set_saturation(s, -2); }
}

void startSound() {
  if (!SOUND) return;
  if (LIGHT >= 0) { pinMode(LIGHT, OUTPUT); digitalWrite(LIGHT, HIGH); }
  // the microphone first: this kind works only on the chip's first sound port, and the speaker takes the second
  mic.setPinsPdmRx(MIC_CLK, MIC_DATA);
  micOk = mic.begin(I2S_MODE_PDM_RX, RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
  speaker.setPins(SPEAKER_BCLK, SPEAKER_LRC, SPEAKER_DIN);
  speakerOk = speaker.begin(I2S_MODE_STD, RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
}

void setup() {
  Serial.begin(115200);
  startSound();
  startCamera();
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  if (!strlen(NETWORK_SSID)) Serial.println("No WiFi set: copy wifi-secrets.example.h to wifi-secrets.h, fill it in, upload again.");
  else WiFi.begin(NETWORK_SSID, NETWORK_PASS);
  httpd_handle_t a = serve(80, 32768), b = serve(81, 32769), c = serve(82, 32770);
  on(a, "/frame", HTTP_GET, handleFrame);
  on(a, "/status", HTTP_GET, handleStatus);
  on(a, "/hush", HTTP_POST, handleHush);
  on(b, "/mic", HTTP_GET, handleMic);
  on(c, "/speak", HTTP_POST, handleSpeak);
}

void loop() {
  static bool joined = false;
  static uint32_t triedMs = 0;
  bool now = WiFi.status() == WL_CONNECTED;
  if (now && !joined) {
    MDNS.end();
    if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
    Serial.printf("On %s as http://%s.local (%s)\n", NETWORK_SSID, HOSTNAME, WiFi.localIP().toString().c_str());
  }
  if (now != joined) { joined = now; triedMs = millis(); if (!now) Serial.println("WiFi lost, trying again"); }
  if (!now && strlen(NETWORK_SSID) && millis() - triedMs > 20000) { triedMs = millis(); WiFi.disconnect(); WiFi.begin(NETWORK_SSID, NETWORK_PASS); }
  delay(200);
}
