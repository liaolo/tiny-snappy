// A pretend Arduino, so that the robot's own program (simple12/firmware/tiny-snappy-12) runs on a computer, unchanged. Only what that program uses.
// Pretended: the clock (20 ms a step), the servo board, the motion chip, flash memory, WiFi. The web server's handlers are called directly.
#pragma once
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <thread>

typedef uint8_t byte;
#define PROGMEM
#define F(x) x
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define ARDUINO_USB_CDC_ON_BOOT 1
template <class T, class A, class B> T constrain(T v, A lo, B hi) { return v < (T)lo ? (T)lo : v > (T)hi ? (T)hi : v; }
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline void delayMicroseconds(int) {}
inline void randomSeed(uint32_t) {}
inline uint32_t esp_random() { return 4; }

struct Clock {                                    // the simulation's time, and the motion task's turn
  std::mutex m; std::condition_variable moved;
  uint32_t ms = 0; int turns = 0; bool resting = false, started = false;
};
extern Clock CLOCK;
extern thread_local bool STEPPING;               // this thread moves the clock on: it can't wait for it
inline uint32_t millis() { std::lock_guard<std::mutex> l(CLOCK.m); return CLOCK.ms; }
inline void delay(uint32_t t) {                   // in a web handler: until the simulation has gone on that long
  std::unique_lock<std::mutex> l(CLOCK.m);
  if (!CLOCK.started || STEPPING) return;
  const uint32_t end = CLOCK.ms + t;
  CLOCK.moved.wait_for(l, std::chrono::seconds(2), [&] { return (int32_t)(CLOCK.ms - end) >= 0; });
}

class String {
 public:
  std::string s;
  String() {}
  String(const char* c) : s(c ? c : "") {}
  String(const std::string& c) : s(c) {}
  String(char c) : s(1, c) {}
  String(int v) : s(std::to_string(v)) {}
  String(unsigned v) : s(std::to_string(v)) {}
  String(long v) : s(std::to_string(v)) {}
  String(unsigned long v) : s(std::to_string(v)) {}
  String(float v, int n) { char b[40]; snprintf(b, sizeof(b), "%.*f", n, v); s = b; }
  int length() const { return s.size(); }
  const char* c_str() const { return s.c_str(); }
  int toInt() const { return atoi(s.c_str()); }
  float toFloat() const { return strtof(s.c_str(), nullptr); }
  void toLowerCase() { for (char& c : s) c = tolower(c); }
  void reserve(int) {}
  char operator[](int i) const { return s[i]; }
  int indexOf(const String& w, int from = 0) const { size_t p = s.find(w.s, from); return p == std::string::npos ? -1 : (int)p; }
  int indexOf(char w, int from = 0) const { size_t p = s.find(w, from); return p == std::string::npos ? -1 : (int)p; }
  String substring(int a, int b) const { return s.substr(a, b - a); }
  bool startsWith(const char* w) const { return s.rfind(w, 0) == 0; }
  bool operator==(const char* w) const { return s == w; }
  bool operator!=(const char* w) const { return s != w; }
  String& operator+=(const String& w) { s += w.s; return *this; }
};
inline String operator+(const String& a, const String& b) { return a.s + b.s; }
inline String operator+(const String& a, const char* b) { return a.s + b; }
inline String operator+(const char* a, const String& b) { return a + b.s; }

struct SerialPort {                               // typed lines are not simulated
  void begin(int) {}
  int available() { return 0; }
  int read() { return -1; }
  template <class T> void print(const T&) {}
  template <class T> void println(const T&) {}
  void println() {}
  void printf(const char*, ...) {}
};
static SerialPort Serial;

// ----- FreeRTOS
typedef std::deque<std::string>* QueueHandle_t;
extern std::mutex QUEUE;
#define pdMS_TO_TICKS(x) (x)
typedef uint32_t TickType_t;
inline TickType_t xTaskGetTickCount() { return millis(); }
inline QueueHandle_t xQueueCreate(int, size_t size) { (void)size; return new std::deque<std::string>; }
template <class T> bool xQueueSend(QueueHandle_t q, const T* v, int) {
  std::lock_guard<std::mutex> l(QUEUE);
  if (q->size() >= 32) return false;
  q->push_back(std::string((const char*)v, sizeof(T))); return true;
}
template <class T> bool xQueueReceive(QueueHandle_t q, T* v, int) {
  std::lock_guard<std::mutex> l(QUEUE);
  if (q->empty()) return false;
  memcpy((void*)v, q->front().data(), sizeof(T)); q->pop_front(); return true;
}
inline void vTaskDelayUntil(TickType_t*, int) {   // the motion task hands over and waits for its next turn
  std::unique_lock<std::mutex> l(CLOCK.m);
  CLOCK.resting = true; CLOCK.moved.notify_all();
  CLOCK.moved.wait(l, [] { return CLOCK.turns > 0; });
  CLOCK.turns--; CLOCK.resting = false;
}
inline int xTaskCreatePinnedToCore(void (*f)(void*), const char*, int, void* p, int, void*, int) { std::thread(f, p).detach(); return 1; }

// ----- the chip
enum { ESP_RST_POWERON, ESP_RST_USB, ESP_RST_EXT, ESP_RST_SW, ESP_RST_BROWNOUT, ESP_RST_TASK_WDT, ESP_RST_INT_WDT, ESP_RST_WDT };
inline int esp_reset_reason() { return ESP_RST_POWERON; }
enum { ESP_OK = 0 };
struct esp_task_wdt_config_t { uint32_t timeout_ms; int idle_core_mask; bool trigger_panic; };
inline int esp_task_wdt_reconfigure(void*) { return 0; }
inline int esp_task_wdt_init(void*) { return 0; }
inline int esp_task_wdt_add(void*) { return 0; }
inline int esp_task_wdt_reset() { return 0; }
struct wdt_hal_context_t { int x; };
#define RWDT_HAL_CONTEXT_DEFAULT() {0}
enum { WDT_RWDT, WDT_STAGE0, WDT_STAGE_ACTION_RESET_SYSTEM };
inline void wdt_hal_init(void*, int, int, bool) {}
inline void wdt_hal_write_protect_disable(void*) {}
inline void wdt_hal_write_protect_enable(void*) {}
inline void wdt_hal_config_stage(void*, int, uint32_t, int) {}
inline void wdt_hal_enable(void*) {}
inline void wdt_hal_feed(void*) {}
inline uint32_t rtc_clk_slow_freq_get_hz() { return 136000; }

// ----- the two wires: a PCA9685 servo board at 0x40 and a QMI8658 motion chip at 0x6B
struct Pretend {
  std::mutex m;
  uint8_t mode = 0, servo[64] = {0};              // as last written to the servo board
  bool board = true, gyro = true;                 // false: unplugged
  float rate = 0;                                 // the body's real turning, degrees a second, + = left
};
extern Pretend WIRES;
struct TwoWire {
  int at = 0; std::string sent, got; size_t next = 0;
  void begin(int, int, int) {}
  void setTimeOut(int) {}
  void beginTransmission(int a) { at = a; sent.clear(); }
  void write(uint8_t v) { sent.push_back((char)v); }
  void write(const uint8_t* v, size_t n) { sent.append((const char*)v, n); }
  int endTransmission(bool = true) {
    std::lock_guard<std::mutex> l(WIRES.m);
    if (at == 0x40) {
      if (!WIRES.board) return 2;
      const uint8_t r = sent[0];
      if (r == 0 && sent.size() == 2) WIRES.mode = sent[1];
      if (r == 0xFA) for (int c = 0; c < 16; c++) { memset(WIRES.servo + 4 * c, 0, 4); WIRES.servo[4 * c + 3] = 0x10; }
      if (r == 6 && sent.size() == 65) memcpy(WIRES.servo, sent.data() + 1, 64);
      return 0;
    }
    return at == 0x6B && WIRES.gyro ? 0 : 2;
  }
  int requestFrom(int, int n) {
    std::lock_guard<std::mutex> l(WIRES.m);
    got.assign(n, 0); next = 0;
    const uint8_t r = sent.empty() ? 0 : sent[0];
    if (at == 0x40) got[0] = WIRES.mode;
    else if (r == 0) got[0] = 5;
    else if (r == 0x35 && n == 12) { int16_t v[6] = {0, 0, 8192, 0, 0, (int16_t)lroundf(constrain(WIRES.rate, -250, 250) * 128)}; memcpy(&got[0], v, 12); }
    return n;
  }
  int read() { return next < got.size() ? (uint8_t)got[next++] : -1; }
};
static TwoWire Wire;

struct Preferences {                              // flash: empty at every start, except what the simulation puts there
  static inline std::map<std::string, float> kept;
  std::string p;
  void begin(const char* n, bool) { p = std::string(n) + "/"; }
  void end() {}
  bool getBool(const char* k, bool d) { auto i = kept.find(p + k); return i == kept.end() ? d : i->second != 0; }
  float getFloat(const char* k, float d) { auto i = kept.find(p + k); return i == kept.end() ? d : i->second; }
  void putBool(const char* k, bool v) { kept[p + k] = v; }
  void putFloat(const char* k, float v) { kept[p + k] = v; }
  size_t getBytesLength(const char*) { return 0; }
  void getBytes(const char*, void*, int) {}
  void putBytes(const char*, const void*, int) {}
};

// ----- network: always on the home WiFi
struct IPAddress { String toString() const { return "127.0.0.1"; } };
enum wl_status_t { WL_CONNECTED, WL_CONNECT_FAILED, WL_NO_SSID_AVAIL };
enum { WIFI_AP, WIFI_AP_STA, WIFI_AUTH_OPEN };
enum { WIFI_SCAN_RUNNING = -1 };
enum { ARDUINO_EVENT_WIFI_AP_STADISCONNECTED };
typedef int WiFiEvent_t;
struct WiFiClass {
  void persistent(bool) {}
  void mode(int) {}
  int getMode() { return WIFI_AP_STA; }
  void setHostname(const char*) {}
  void begin(const char*, const char*) {}
  wl_status_t status() { return WL_CONNECTED; }
  void disconnect() {}
  IPAddress localIP() { return {}; }
  IPAddress softAPIP() { return {}; }
  IPAddress broadcastIP() { return {}; }
  IPAddress softAPBroadcastIP() { return {}; }
  void onEvent(void (*)(WiFiEvent_t), int) {}
  void softAP(const char*, const char*) {}
  void softAPdisconnect(bool) {}
  int softAPgetStationNum() { return 0; }
  void setSleep(bool) {}
  String SSID(int = 0) { return "pretend"; }
  int RSSI(int = 0) { return -50; }
  int encryptionType(int) { return 1; }
  int scanComplete() { return 0; }
  void scanNetworks(bool) {}
  void scanDelete() {}
};
static WiFiClass WiFi;
struct WiFiUDP { void beginPacket(IPAddress, int) {} void write(const uint8_t*, size_t) {} void endPacket() {} };
struct MDNSClass { bool begin(const char*) { return true; } void end() {} void addService(const char*, const char*, int) {} };
static MDNSClass MDNS;
struct DNSServer { void start(int, const char*, IPAddress) {} void stop() {} void processNextRequest() {} };

enum { HTTP_GET, HTTP_POST };
struct WebServer {
  std::map<std::string, std::function<void()>> on_;
  std::function<void()> lost;
  std::map<std::string, std::string> args;
  std::string path, body; int how = HTTP_GET, code = 0;
  WebServer(int) {}
  void on(const char* p, std::function<void()> f) { on_[p] = f; }
  void onNotFound(std::function<void()> f) { lost = f; }
  void begin() {}
  void handleClient() {}
  int method() { return how; }
  String uri() { return path; }
  bool hasArg(const char* k) { return args.count(k); }
  String arg(const char* k) { auto i = args.find(k); return i == args.end() ? String() : String(i->second); }
  void sendHeader(const char*, const char*) {}
  void send(int c, const char*, const String& b) { code = c; body = b.s; }
};
