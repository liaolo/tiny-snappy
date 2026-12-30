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
//                           Nothing is read from the microphone otherwise. The board's yellow light is on meanwhile.
//            POST /speak    the same format, played as it arrives
#include <ESP_I2S.h>
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <lwip/sockets.h>

#include "config.h"

static const int MIC_CLK = 42, MIC_DATA = 41, LIGHT = 21;          // the light is on when its pin is low
static const camera_config_t PINS = {.pin_pwdn = -1, .pin_reset = -1, .pin_xclk = 10, .pin_sccb_sda = 40, .pin_sccb_scl = 39,
  .pin_d7 = 48, .pin_d6 = 11, .pin_d5 = 12, .pin_d4 = 14, .pin_d3 = 16, .pin_d2 = 18, .pin_d1 = 17, .pin_d0 = 15,
  .pin_vsync = 38, .pin_href = 47, .pin_pclk = 13};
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

// Between looks the camera stands by: the sensor stops, its picture memory keeps an old picture, so after waking the first ones
// are thrown away until its exposure has settled. Only for the sensors whose switch we know.
volatile uint32_t frameMs = 0;
bool napping = false;
SemaphoreHandle_t cameraLock;
void cameraNap(bool nap) {
  sensor_t* s = esp_camera_sensor_get();
  if (!s || nap == napping) return;
  if (s->id.PID == OV2640_PID) s->set_reg(s, 0x109, 0x10, nap ? 0x10 : 0);
  else if (s->id.PID == OV3660_PID || s->id.PID == OV5640_PID) s->set_reg(s, 0x3008, 0xFF, nap ? 0x42 : 0x02);
  else return;
  napping = nap;
}
camera_fb_t* freshFrame() {
  xSemaphoreTake(cameraLock, portMAX_DELAY);
  frameMs = millis();
  int64_t from = 0;
  if (napping) { cameraNap(false); from = esp_timer_get_time() + 300000; }
  camera_fb_t* f = esp_camera_fb_get();
  for (int k = 0; f && k < 12 && f->timestamp.tv_sec * 1000000LL + f->timestamp.tv_usec < from; k++) {
    esp_camera_fb_return(f);
    f = esp_camera_fb_get();
  }
  xSemaphoreGive(cameraLock);
  return f;
}
void updateCamera() {                                               // from loop()
  if (!CAMERA_NAP_MS || !cameraOk || napping || millis() - frameMs < CAMERA_NAP_MS) return;
  if (!xSemaphoreTake(cameraLock, 0)) return;
  cameraNap(true);
  xSemaphoreGive(cameraLock);
}

esp_err_t handleFrame(httpd_req_t* r) {
  if (!fromHome(r)) return ESP_OK;
  camera_fb_t* f = cameraOk ? freshFrame() : nullptr;
  if (!f) return unavailable(r, "No picture from the camera");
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
  if (!micOk) return unavailable(r, "No microphone");
  static int16_t buf[512];                                          // 32 ms (one listener at a time)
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

// One server, few sockets (the chip has 16 for everything). The two long ones, /mic and /speak, move to a task of their own.
httpd_handle_t serve(int port) {
  httpd_config_t c = HTTPD_DEFAULT_CONFIG();
  c.server_port = port;
  c.max_open_sockets = 5;
  c.lru_purge_enable = false;                                       // it would cut the microphone off first
  c.keep_alive_enable = true;                                       // forget a computer that vanished, after about 20 s
  c.keep_alive_idle = 5; c.keep_alive_interval = 5; c.keep_alive_count = 3;
  c.stack_size = 6144;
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
  if (LIGHT >= 0) { pinMode(LIGHT, OUTPUT); digitalWrite(LIGHT, HIGH); }
  // the microphone first: this kind works only on the chip's first sound port, and the speaker takes the second
  mic.setPinsPdmRx(MIC_CLK, MIC_DATA);
  micOk = mic.begin(I2S_MODE_PDM_RX, RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
  speaker.setPins(SPEAKER_BCLK, SPEAKER_LRC, SPEAKER_DIN);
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
