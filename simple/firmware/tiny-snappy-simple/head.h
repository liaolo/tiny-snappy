#pragma once
// The head: camera, microphone and speaker for the program in brain/. It only hands over pictures and sound and plays what it is
// sent; it decides nothing, and stores nothing.
//
// Only devices on the same home network are answered. There is no password: anyone on your WiFi could look or listen.
// All on port 83 (port 80 is the robot's own page). Sound has a task of its own each way, so /hush and /frame are never held up.
//            GET  /frame    one JPEG, 640 x 480, taken now (header X-Rotate: see config.h)
//            GET  /status   JSON
//            POST /hush     stop talking at once
//            GET  /mic      16 kHz, 16 bit, one channel, no header, for as long as you stay connected. One listener at a time.
//                           Nothing is read from the microphone otherwise. The board's own light is on meanwhile, and the eyes don't go dark.
//            POST /speak    the same format, played as it arrives
#include <ESP_I2S.h>
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <lwip/sockets.h>

#include "config.h"

// Pins from DFRobot's schematic V1.1 and its examples (github.com/DFRobot/DFR1154_Examples)
static const int MIC_CLK = 38, MIC_DATA = 39, LIGHT = 3;           // the light: high = on
static const int AMP_BCLK = 45, AMP_LRC = 46, AMP_DIN = 42, AMP_ON = 40, INFRARED = 47;      // AMP_ON low: the amplifier is off
static const camera_config_t PINS = {.pin_pwdn = -1, .pin_reset = -1, .pin_xclk = 5, .pin_sccb_sda = 8, .pin_sccb_scl = 9,
  .pin_d7 = 4, .pin_d6 = 6, .pin_d5 = 7, .pin_d4 = 14, .pin_d3 = 17, .pin_d2 = 21, .pin_d1 = 18, .pin_d0 = 16,
  .pin_vsync = 1, .pin_href = 2, .pin_pclk = 15};
static const int RATE = 16000;
static const uint32_t LONGEST_SPEECH = RATE * 2 * 20;               // 20 seconds

I2SClass mic, speaker;
bool cameraOk = false, micOk = false, speakerOk = false;
volatile bool listening = false, talking = false, hush = false;
volatile bool micTaken = false, speakerTaken = false;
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

esp_err_t unavailable(httpd_req_t* r, const char* why) {
  httpd_resp_set_status(r, "503 Service Unavailable");
  return httpd_resp_sendstr(r, why);
}

// A picture taken after it was asked for: older ones are thrown away.
SemaphoreHandle_t cameraLock;
camera_fb_t* freshFrame() {
  xSemaphoreTake(cameraLock, portMAX_DELAY);
  int64_t from = esp_timer_get_time();
  camera_fb_t* f = esp_camera_fb_get();
  for (int k = 0; f && k < 3 && f->timestamp.tv_sec * 1000000LL + f->timestamp.tv_usec < from; k++) {
    esp_camera_fb_return(f);
    f = esp_camera_fb_get();
  }
  xSemaphoreGive(cameraLock);
  return f;
}

esp_err_t handleFrame(httpd_req_t* r) {
  if (!fromHome(r)) return ESP_OK;
  camera_fb_t* f = cameraOk ? freshFrame() : nullptr;
  if (!f) return unavailable(r, "No picture from the camera");
  uint8_t* jpeg = f->buf;                                           // the GC2145 makes no JPEG itself: the chip does, in about a third of a second
  size_t size = f->len;
  bool made = f->format != PIXFORMAT_JPEG;
  if (made && !frame2jpg(f, CAMERA_SOFT_QUALITY, &jpeg, &size)) { esp_camera_fb_return(f); return unavailable(r, "No memory for the picture"); }
  httpd_resp_set_type(r, "image/jpeg");
  httpd_resp_set_hdr(r, "Cache-Control", "no-store");
  char turn[4];
  snprintf(turn, sizeof(turn), "%d", CAMERA_ROTATE);
  httpd_resp_set_hdr(r, "X-Rotate", turn);
  if (made) esp_camera_fb_return(f);
  esp_err_t e = httpd_resp_send(r, (const char*)jpeg, size);
  if (made) free(jpeg); else esp_camera_fb_return(f);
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
  if (!micOk) return unavailable(r, "No microphone");
  static int16_t buf[512];                                          // 32 ms (one listener at a time)
  httpd_resp_set_type(r, "application/octet-stream");
  digitalWrite(LIGHT, HIGH);
  listening = true;
  mic.readBytes((char*)buf, sizeof(buf));                           // stale sound from before
  for (;;) {
    size_t n = mic.readBytes((char*)buf, sizeof(buf)) / 2;
    if (!n) break;
    for (size_t i = 0; i < n; i++) buf[i] = constrain((int)buf[i] * MIC_GAIN, -32768, 32767);
    if (httpd_resp_send_chunk(r, (const char*)buf, n * 2) != ESP_OK) break;      // they hung up
  }
  listening = false;
  digitalWrite(LIGHT, LOW);
  return ESP_FAIL;                                                  // close the connection
}

esp_err_t handleSpeak(httpd_req_t* r) {
  if (!fromHome(r)) return ESP_OK;
  if (!speakerOk) return unavailable(r, "No speaker");
  if (r->content_len == 0 || r->content_len > LONGEST_SPEECH || r->content_len % 2) {
    httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "Send 16 kHz 16 bit mono, 20 seconds at most");
    return ESP_FAIL;
  }
  static int16_t in[512], out[1024];
  const int volume = constrain(SPEAKER_VOLUME, 0, 100) * 256 / 100;
  size_t left = r->content_len, have = 0;
  hush = false;
  talking = true;
  digitalWrite(AMP_ON, HIGH);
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
  delay(80);                                                        // what is still in the sound port's memory
  digitalWrite(AMP_ON, LOW);
  talking = false;
  if (left) return ESP_FAIL;
  return httpd_resp_sendstr(r, "OK");
}

// One server, few sockets (the chip has 16 for everything). The two long ones, /mic and /speak, move to a task of their own.
httpd_handle_t serve(int port) {
  httpd_config_t c = HTTPD_DEFAULT_CONFIG();
  c.server_port = port;
  c.max_open_sockets = 5;
  c.lru_purge_enable = false;                                       // it would cut the microphone off first
  c.keep_alive_enable = true;                                       // forget a computer that vanished, after about 20 s
  c.keep_alive_idle = 5; c.keep_alive_interval = 5; c.keep_alive_count = 3;
  c.stack_size = 8192;
  c.core_id = 0;                                                    // the servos have the other core
  httpd_handle_t h = nullptr;
  if (httpd_start(&h, &c) != ESP_OK) Serial.printf("Server on port %d did not start\n", port);
  return h;
}
struct Job { httpd_req_t* r; esp_err_t (*work)(httpd_req_t*); volatile bool* taken; };
void sideTask(void* p) {
  Job j = *(Job*)p;
  delete (Job*)p;
  int fd = httpd_req_to_sockfd(j.r);
  httpd_handle_t h = j.r->handle;
  esp_err_t e = j.work(j.r);
  httpd_req_async_handler_complete(j.r);
  if (e != ESP_OK) httpd_sess_trigger_close(h, fd);
  *j.taken = false;
  vTaskDelete(nullptr);
}
esp_err_t aside(httpd_req_t* r, esp_err_t (*work)(httpd_req_t*), volatile bool* taken) {
  if (!fromHome(r)) return ESP_OK;
  if (*taken) return unavailable(r, "Somebody else is using it");
  httpd_req_t* copy = nullptr;
  if (httpd_req_async_handler_begin(r, &copy) != ESP_OK) return ESP_FAIL;
  *taken = true;
  Job* j = new Job{copy, work, taken};
  if (xTaskCreatePinnedToCore(sideTask, "sound", 6144, j, 5, nullptr, 0) == pdPASS) return ESP_OK;
  delete j;
  *taken = false;
  httpd_req_async_handler_complete(copy);
  return ESP_FAIL;
}
esp_err_t startMic(httpd_req_t* r) { return aside(r, handleMic, &micTaken); }
esp_err_t startSpeak(httpd_req_t* r) { return aside(r, handleSpeak, &speakerTaken); }
void on(httpd_handle_t h, const char* path, httpd_method_t how, esp_err_t (*f)(httpd_req_t*)) {
  httpd_uri_t u = {};
  u.uri = path; u.method = how; u.handler = f;
  if (h) httpd_register_uri_handler(h, &u);
}

void startCamera() {
  cameraLock = xSemaphoreCreateMutex();
  if (!psramFound()) { Serial.println("PSRAM is off: choose Tools > PSRAM > OPI PSRAM and upload again."); return; }
  camera_config_t c = PINS;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.xclk_freq_hz = 20000000;
  c.frame_size = FRAMESIZE_VGA;                                     // 640 x 480
  c.jpeg_quality = CAMERA_QUALITY;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.pixel_format = PIXFORMAT_JPEG;                                  // OV3660: it makes the JPEG itself
  c.fb_count = 2;
  c.grab_mode = CAMERA_GRAB_LATEST;
  esp_err_t e = esp_camera_init(&c);
  if (e != ESP_OK) {                                                // GC2145: plain pictures only
    esp_camera_deinit();
    c.pixel_format = PIXFORMAT_RGB565;
    c.fb_count = 1;
    c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;                           // works only when a picture was fetched
    e = esp_camera_init(&c);
  }
  if (e != ESP_OK) { Serial.printf("Camera not found (0x%x): push its flat cable in and lock it.\n", e); return; }
  cameraOk = true;
  sensor_t* s = esp_camera_sensor_get();
  bool ov3660 = s->id.PID == OV3660_PID;                            // this one is made upside down and too colourful
  sensorName = ov3660 ? "OV3660" : s->id.PID == GC2145_PID ? "GC2145" : "other";
  s->set_vflip(s, CAMERA_FLIP ^ ov3660);
  s->set_hmirror(s, CAMERA_MIRROR);
  if (ov3660) { s->set_brightness(s, 1); s->set_saturation(s, -2); }
}

void startSound() {
  pinMode(LIGHT, OUTPUT); digitalWrite(LIGHT, LOW);
  pinMode(INFRARED, OUTPUT); digitalWrite(INFRARED, LOW);           // the night light is never used: it costs current
  pinMode(AMP_ON, OUTPUT); digitalWrite(AMP_ON, LOW);
  // the microphone first: this kind works only on the chip's first sound port, and the speaker takes the second
  mic.setPinsPdmRx(MIC_CLK, MIC_DATA);
  micOk = mic.begin(I2S_MODE_PDM_RX, RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
  speaker.setPins(AMP_BCLK, AMP_LRC, AMP_DIN);
  speakerOk = speaker.begin(I2S_MODE_STD, RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
}

void startHead() {
  httpd_handle_t a = serve(83);
  on(a, "/frame", HTTP_GET, handleFrame);
  on(a, "/status", HTTP_GET, handleStatus);
  on(a, "/hush", HTTP_POST, handleHush);
  on(a, "/mic", HTTP_GET, startMic);
  on(a, "/speak", HTTP_POST, startSpeak);
}
