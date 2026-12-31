// Tiny Snappy with 12 servos: 12 MG90S on one PCA9685 servo board, and a DFRobot DFR1154 (ESP32-S3 AI camera, hardware V1.1), which is its brain
// stem, camera, microphone and speaker. Its eyes are drawn by a second board, the Waveshare ESP32-S3-LCD-3.16 (../eye-screen).
//
// Derived, by way of ../../../simple/firmware, from the Sesame robot's firmware by Dorian Todd (github.com/dorianborian/sesame-robot, Apache-2.0; its
// license is LICENSE-Apache-2.0-sesame.txt). Kept: the access point, captive portal, WiFi setup, web page, /cmd and /api routes, the serial commands and
// the face names. Changed: everything about movement (motion.h, gait.h), which runs in a task of its own; a servo board; eyes over WiFi; a gyroscope and
// counted steps (place.h); a charging dock; saved trims, assembly mode, watchdogs, rests with the servos off; camera and sound; a guarded door for an AI
// on your computer (brain/, brain-guard.h).
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "brain-guard.h"
#include "captive-portal.h"
#include "config.h"
#include "eyes.h"
#include "head.h"
#include "imu.h"
#include "motion.h"
#include "place.h"
#include "servos.h"

DNSServer dnsServer;
const byte DNS_PORT = 53;
WebServer server(80);
Eyes eyes;
Servos servos;
Motion motion;
Imu imu;
Place place;
Heading heading;
Errand errand;

// ---------------------------------------------------------------- movement (its own task, 50 times a second)
// The web page, API and serial line only put orders in this queue; the task alone touches motion and the servos.
struct Order {
  enum Kind : uint8_t { Play, Stop, Sit, Stand, Off, Centre, Test, Trim, Dir, Save, ZeroTrims, Allow, Beat, Release,
                        Go, Dock, PutOnDock, TookOff, Told } kind;
  int16_t a, b;                                  // Go: a = Errand::Kind
  bool brain;                                    // asked by the AI, not by a person
  float x, y, h;                                 // Go: x = degrees or mm. Told: where it stands
};
QueueHandle_t orders;
volatile int nowPlaying = -1;
volatile uint8_t nowPosture = SITTING;
volatile bool servosOn = false, centring = false, servoFault = false, resting = false;
volatile bool aiAllowed = false, aiHeld = false, busy = false;         // published by the motion task
volatile float playSpeed = DEFAULT_SPEED;
bool mayWalk(int s) { return s >= USUAL && s < STYLES && (s != SPRINT || ALLOW_SPRINT); }
volatile uint8_t playWalks = DEFAULT_WALKS;                          // Style in gait.h: 0 usual, 1 high steps, 2 gentle walk, 3 sprint. It counts from the next walk that starts
volatile uint32_t servosOffMs = 0;                // since when
volatile bool onDock = false, hasGyro = false, placeKnown = false;
volatile float placeX = 0, placeY = 0, placeH = 0, learnedAhead = 1, learnedDrift = 0;
volatile uint32_t walkLeftMs = 0;
float exitMm = 0;                                // how far it has backed off the dock's pad
bool docking = false;                            // it is sitting down on the dock
Watchdogs watchdogs;

BrainGuard guard;                                // the motion task alone touches these
LoopGuard loops;
uint32_t setupMs = 0;                            // the last touch on Centre, Test, Trim or Flip
int brainMove = -1;

void order(Order::Kind k, int a = 0, int b = 0, bool brain = false, float x = 0, float y = 0, float h = 0) {
  Order o = {k, (int16_t)a, (int16_t)b, brain, x, y, h};
  xQueueSend(orders, &o, 0);
}

void go(Errand::Kind kind, float amount) {       // an order with an amount: it ends by itself
  const char* name = errand.begin(kind, amount, place, heading);
  if (name) motion.play(findMove(name));
}

void centreAll() {
  float q[NJ];
  for (int j = 0; j < NJ; j++) q[j] = SERVO_MAP[j].centre;
  servos.sleep(); errand.cancel(); motion.holdPose(q);
  servos.centring = true; servos.wake();
}

void obey(const Order& o) {
  uint32_t now = millis();
  if (o.kind == Order::Allow) { if (!o.a && guard.driving()) { errand.cancel(); motion.stop(); } guard.allow(o.a); return; }
  if (o.kind == Order::Beat) { guard.hear(now); return; }
  if (o.kind == Order::Release) { if (!guard.driving() && !errand.on() && motion.looping()) motion.stop(); return; }   // a button let go
  if (o.kind == Order::Told) {                                        // a picture is only true for a robot that has not moved since
    if (motion.still() && !motion.onDock() && (!o.brain || guard.mayDrive(now))) place.set(o.x, o.y, o.h, o.a);
    return;
  }
  const bool off = o.kind == Order::Play && motion.onDock();          // off the dock it goes only backward, and the whole way in one go
  if (off && (MOVES[o.a].walk != 2 || errand.on())) return;
  bool loop = (o.kind == Order::Play && MOVES[o.a].loop) || o.kind == Order::Go;
  if (loop && loops.resting(now)) return;
  if (o.kind == Order::Go && motion.onDock()) return;
  if (o.kind == Order::Dock) {                                        // the AI only where its last look says the contacts are
    const bool there = place.known && place.walked < 80 && fabsf(place.x) < 25 && fabsf(place.y) < 25;
    if (!motion.maySitOnDock() || (o.brain && !there)) return;
  }
  if (!o.brain) loops.hear(now);
  if (o.brain) {
    const bool amount = off || o.kind == Order::Go;
    if (o.kind == Order::Stop ? !guard.driving() : !guard.start(now, amount ? BRAIN_MAX_ERRAND_MS : o.b, amount ? BRAIN_MAX_ERRAND_MS : 0)) return;
    brainMove = o.kind == Order::Play ? o.a : -1;
  } else if (o.kind == Order::Stop || o.kind == Order::Off || o.kind == Order::Centre) guard.personStopped();
  else guard.personMoved(now);
  bool moves = o.kind == Order::Play || o.kind == Order::Stand || o.kind == Order::Sit || o.kind == Order::Go || o.kind == Order::Dock;
  if (moves && servos.centring) return;                             // assembly mode: only "off" leaves it
  if (o.kind == Order::Sit && !servos.on() && motion.posture() == SITTING) return;      // it already sits, with its servos off
  if (moves) { errand.cancel(); servos.wake(); }
  if (moves && o.kind != Order::Dock) docking = false;
  bool joint = o.a >= 0 && o.a < NJ;
  if (o.kind == Order::Centre || (o.kind >= Order::Test && o.kind <= Order::ZeroTrims)) setupMs = now;
  switch (o.kind) {
    case Order::Play:
      if (off) { go(Errand::BACK, fmaxf(DOCK_EXIT_MM + 20 - exitMm, 20)); break; }
      if (motion.playing() != o.a) { if (MOVES[o.a].walk == 1 || MOVES[o.a].walk == 2) heading.hold(place.heading); else heading.free(); }
      motion.play(o.a);
      break;
    case Order::Go: {
      go((Errand::Kind)o.a, o.x);
      const char* name = o.a == Errand::TURN ? (o.x > 0 ? "left" : "right") : o.a == Errand::BACK ? "backward" : "forward";
      if (o.brain) brainMove = findMove(name);
      break;
    }
    case Order::Stand: motion.goTo(STANDING); break;
    case Order::Sit: motion.goTo(SITTING); break;
    case Order::Dock: motion.sitOnDock(); docking = true; break;
    case Order::PutOnDock: if (!servos.on()) { motion.reset(true); place.set(0, 0, 0); exitMm = 0; } break;            // by hand, servos off
    case Order::TookOff: motion.leftDock(); if (!servos.on()) motion.reset(false); place.known = false; break;
    case Order::Stop: errand.cancel(); motion.stop(); break;
    case Order::Off: errand.cancel(); servos.sleep(); if (motion.posture() != SITTING) place.known = false; motion.reset(motion.onDock()); break;
    case Order::Centre: centreAll(); motion.leftDock(); place.known = false; break;
    case Order::Test: if (joint && servos.centring) motion.byHand(o.a, byHand(o.a, servos.dir[o.a], constrain(o.b, 0, 180))); break;
    case Order::Trim: if (joint) servos.trim[o.a] = constrain(o.b, -TRIM_MAX, TRIM_MAX); break;
    case Order::Dir: if (joint) servos.dir[o.a] = o.b < 0 ? -1 : 1; break;
    case Order::ZeroTrims: memset(servos.trim, 0, NJ); break;
    case Order::Save: servos.save(); break;
    case Order::Allow: case Order::Beat: case Order::Release: case Order::Told: break;     // done above
  }
}

void motionTask(void*) {
  TickType_t wake = xTaskGetTickCount();
  uint32_t busyMs = millis();
  watchdogs.begin();
  for (;;) {
    watchdogs.feed();
    uint32_t now = millis();
    Order o;
    while (xQueueReceive(orders, &o, 0)) { obey(o); if (o.kind != Order::Beat) busyMs = now; }      // "I'm still here" is no order: it must not keep the robot standing
    int walk;
    const float going = motion.going(walk);
    imu.tick(!servos.on() || (servos.awake() && motion.still()), now);
    place.style = motion.walking();
    place.tick(0.02f, walk, going, imu.gyro.ready, imu.gyro.rate);
    if (walk == 2 && motion.onDock()) { exitMm += place.usual(2) * going * 0.02f; if (exitMm > DOCK_EXIT_MM) motion.leftDock(); }
    if (!servos.on() && imu.gyro.ready && fabsf(imu.gyro.rate) > 25) { place.known = false; motion.leftDock(); }           // somebody carries it
    motion.steer = walk == 1 || walk == 2 ? heading.steer(place) : 0;
    if (walk && errand.enough(place, motion.toCome(), imu.gyro.ready ? imu.gyro.rate : going * place.usual(3))) motion.stop();
    if (servos.awake()) {                                             // (a movement waits for the last servo to wake)
      motion.speed = playSpeed;
      motion.style = errand.toDock() ? (uint8_t)USUAL : playWalks;      // over the dock's pad only the usual walks were tested
      motion.tick(0.02f);
      if (docking && motion.still() && motion.posture() == SITTING) {   // down on the contacts: this is where its map begins
        docking = false; exitMm = 0; place.set(0, 0, 0);
      }
      const uint32_t idle = now - busyMs;
      if (servos.centring) ;
      else if (!motion.still()) busyMs = now;
      else if (motion.posture() == READY) {                           // the crouch costs more than standing. While the AI looks and thinks it may last longer
        if (motion.onDock() || guard.driving()) { if (idle > (motion.onDock() ? READY_REST_MS : READY_AI_MS)) { motion.goTo(SITTING); busyMs = now; } }
        else if (idle > READY_REST_MS) { motion.goTo(STANDING); busyMs = now; }
      }
      else if (motion.posture() != SITTING && idle > IDLE_REST_MS) { motion.goTo(SITTING); busyMs = now; }
      else if (motion.posture() == SITTING && idle > IDLE_DETACH_MS) servos.sleep();
    }
    if (errand.on() && motion.still()) errand.cancel();               // it ended some other way
    // A walk's time is up: stop. The AI has gone silent: stop.
    if (guard.tick(now, motion.playing() == brainMove) != BrainGuard::NONE) { errand.cancel(); motion.stop(); }
    LoopGuard::Act loop = loops.tick(now, motion.looping(), guard.driving() || errand.on());
    if (loop == LoopGuard::STOP_SILENT) motion.stop();                // nobody asks any more
    if (loop == LoopGuard::STOP_REST) { errand.cancel(); motion.goTo(SITTING); }            // the servos need a pause: down, and off
    if (servos.centring && now - setupMs > SETUP_OFF_MS) { servos.sleep(); motion.reset(false); }
    aiAllowed = guard.allowed(); aiHeld = guard.held(now); resting = loops.resting(now);
    busy = servos.on() && (!servos.awake() || !motion.still());
    eyes.micOn = listening;
    servos.write(motion.out, motion.onDock(), now);
    onDock = motion.onDock(); hasGyro = imu.gyro.ready; placeKnown = place.known; walkLeftMs = loops.resting(now) ? 0 : loops.left();
    placeX = place.x; placeY = place.y; placeH = place.heading; learnedAhead = place.ahead; learnedDrift = place.drift;
    if (servos.fault && !servos.on() && motion.posture() != SITTING) motion.reset(motion.onDock());     // it went limp and sank down
    nowPlaying = motion.playing(); nowPosture = motion.posture();
    if (servosOn && !servos.on()) servosOffMs = now;
    servoFault = servos.fault;
    servosOn = servos.on(); centring = servos.centring;
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
  }
}

// A command by name: a movement of motion.h's, or one of Sesame's names for the same thing.
bool command(String name) {
  name.toLowerCase();
  if (name == "stop") { order(Order::Stop); return true; }
  if (name == "release") { order(Order::Release); return true; }
  if (name == "rest" || name == "sit") { order(Order::Sit); return true; }
  if (name == "stand") { order(Order::Stand); return true; }
  if (name == "off") { order(Order::Off); return true; }
  if (name == "centre" || name == "center") { order(Order::Centre); return true; }
  if (name == "dock") { order(Order::Dock); return true; }           // it stands lined up on the dock: sit down on the contacts
  if (name == "leave") name = "backward";
  if (name == "on_dock") { order(Order::PutOnDock); return true; }   // a person has put it there
  if (name == "off_dock") { order(Order::TookOff); return true; }
  if (name == "walk") name = "forward";
  int c = findMove(name.c_str());
  if (c < 0) return false;
  order(Order::Play, c);
  return true;
}

// ---------------------------------------------------------------- web page and API (Sesame's routes)
String deviceHostname = HOSTNAME;
bool mdnsOk = false, networkConnected = false;
IPAddress networkIP;
String wifiInfoText;
enum WifiSetupState : uint8_t { WIFI_SETUP_IDLE, WIFI_SETUP_QUEUED, WIFI_SETUP_CONNECTING };
WifiSetupState wifiSetupState = WIFI_SETUP_IDLE;
String wifiSetupSsid, wifiSetupPass, wifiSetupError;
unsigned long wifiSetupQueuedMs = 0, wifiSetupStartMs = 0;
bool wifiRestoreApOnly = false;
const uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;
const uint32_t WIFI_SETUP_START_DELAY_MS = 300;  // let the HTTP response flush before the AP channel may hop
String faceAsked;                                // a face set by hand stays until the next movement

void handleRoot() {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.sendHeader("Pragma", "no-cache");
  server.send(200, "text/html", index_html);
}

void handleCommandWeb() {
  if (server.hasArg("motor") && server.hasArg("value")) {           // 1-12, 0-180 degrees, 90 = its middle. Only after "Centre all servos"
    int m = server.arg("motor").toInt(), v = server.arg("value").toInt();
    if (m < 1 || m > NJ || v < 0 || v > 180) { server.send(400, "text/plain", "Invalid motor or angle"); return; }
    if (!centring) { server.send(409, "text/plain", "Press Centre all servos first"); return; }
    order(Order::Test, m - 1, v);
    server.send(200, "text/plain", "OK");
    return;
  }
  String name = server.hasArg("stop") ? String("stop") : server.hasArg("go") ? server.arg("go") : server.arg("pose");
  faceAsked = "";
  if (name.length() && command(name)) server.send(200, "text/plain", "OK");
  else server.send(400, "text/plain", "Unknown command");
}

void handleGetSettings() {
  server.send(200, "application/json", "{\"speed\":" + String((int)lroundf(playSpeed * 100)) + ",\"walks\":" + String((int)playWalks) + ",\"sprint\":" + String((int)ALLOW_SPRINT) + "}");
}
void handleSetSettings() {
  if (server.hasArg("walks")) {
    const String w = server.arg("walks");
    if (w.length() != 1 || !mayWalk(w[0] - '0')) { server.send(400, "text/plain", "That way of walking is switched off"); return; }
    playWalks = w[0] - '0';
  }
  if (server.hasArg("speed")) playSpeed = constrain(server.arg("speed").toInt(), 50, 100) / 100.0f;
  server.send(200, "text/plain", "OK");
}

// POST /api/brain, for the program in brain/. Any of: cmd=<name>&ms=<how long, for walks and dances>, face=<mood>,
// mic=0|1, listen=0|1 (steady eyes). Movements with an amount, which end by themselves: cmd=turn&deg=<+ left>, cmd=go&mm=<- back>,
// cmd=line&x=<mm> (along the line into the dock), cmd=dock, cmd=leave. Where it stands, seen in a picture taken while it was still, in the dock's
// frame: x=&y=&heading=&learn=0|1. Every call also says "I am still here"; answers with the status.
uint32_t brainHeardMs = 0;
void handleGetStatus();
void handleBrain() {
  if (server.method() != HTTP_POST) { server.send(405, "application/json", "{\"error\":\"Method not allowed\"}"); return; }
  brainHeardMs = millis();
  order(Order::Beat);
  if (server.hasArg("heading")) {
    const float x = server.arg("x").toFloat(), y = server.arg("y").toFloat(), h = server.arg("heading").toFloat();
    if (!(fabsf(x) < 20000 && fabsf(y) < 20000 && fabsf(h) < 100000)) { server.send(400, "application/json", "{\"error\":\"Not a place\"}"); return; }
    order(Order::Told, server.arg("learn") == "1", 0, true, x, y, h);
  }
  if (server.hasArg("cmd")) {
    String name = server.arg("cmd");
    if (name == "leave") name = "backward";
    int c = findMove(name.c_str());
    if (name == "stop") order(Order::Stop, 0, 0, true);
    else if (!aiAllowed || aiHeld || centring) { server.send(423, "application/json", "{\"error\":\"A person is in charge\"}"); return; }
    else if (onDock && name != "sit" && name != "backward") { server.send(409, "application/json", "{\"error\":\"On the dock: leave first\"}"); return; }
    else if (name == "sit") order(Order::Sit, 0, 0, true);
    else if (name == "dock") order(Order::Dock, 0, 0, true);
    else if (name == "turn" || name == "go" || name == "line") {
      const float v = server.arg(name == "turn" ? "deg" : name == "go" ? "mm" : "x").toFloat();
      if (!(fabsf(v) <= (name == "turn" ? 180 : 1000))) { server.send(400, "application/json", "{\"error\":\"Too much at once\"}"); return; }
      faceAsked = "";
      order(Order::Go, name == "turn" ? Errand::TURN : name == "line" ? Errand::LINE : v < 0 ? Errand::BACK : Errand::WALK, 0, true, name == "go" ? fabsf(v) : v);
    }
    else if (name == "stand") order(Order::Stand, 0, 0, true);
    else if (c >= 0 && brainMayPlay(name.c_str())) {
      int ms = constrain(server.arg("ms").toInt(), 0, (int)BRAIN_MAX_MOVE_MS);
      if (MOVES[c].loop && ms < 200 && !onDock) { server.send(400, "application/json", "{\"error\":\"This one needs ms\"}"); return; }
      faceAsked = "";
      order(Order::Play, c, MOVES[c].loop ? ms : 0, true);
    } else { server.send(400, "application/json", "{\"error\":\"Not a movement the AI may use\"}"); return; }
  }
  if (server.hasArg("face") && eyes.set(server.arg("face").c_str())) faceAsked = server.arg("face");
  if (server.hasArg("mic") || server.hasArg("listen")) eyes.listening = server.arg("listen") == "1";
  handleGetStatus();
}

// POST /api/ai?allow=0|1: the person's switch, from the web page or the keyboard of the computer
void handleAi() {
  if (server.method() != HTTP_POST) { server.send(405, "application/json", "{\"error\":\"Method not allowed\"}"); return; }
  order(Order::Allow, server.arg("allow") == "1");
  delay(30);                                                         // let the motion task take it
  handleGetStatus();
}

const char* restartedBy() {                      // why the chip last started
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: case ESP_RST_USB: case ESP_RST_EXT: case ESP_RST_SW: return "";
    case ESP_RST_BROWNOUT: return "low voltage";
    case ESP_RST_TASK_WDT: case ESP_RST_INT_WDT: case ESP_RST_WDT: return "watchdog";
    default: return "crash";
  }
}

void handleGetStatus() {
  int c = nowPlaying;
  const char* postures[] = {"sitting", "standing", "ready"};
  String json = "{\"currentCommand\":\"" + String(c >= 0 ? MOVES[c].name : "") + "\",";
  json += "\"posture\":\"" + String(postures[nowPosture]) + "\",";
  json += "\"servos\":" + String(servosOn ? "true" : "false") + ",\"centring\":" + String(centring ? "true" : "false") + ",";
  json += "\"ai\":" + String(aiAllowed ? "true" : "false") + ",\"personDriving\":" + String(aiHeld ? "true" : "false") + ",";
  json += "\"resting\":" + String(resting ? "true" : "false") + ",";
  json += "\"onDock\":" + String(onDock ? "true" : "false") + ",\"gyro\":" + String(hasGyro ? "true" : "false") + ",\"walkLeftMs\":" + String(walkLeftMs) + ",";
  json += "\"place\":{\"known\":" + String(placeKnown ? "true" : "false") + ",\"x\":" + String(placeX, 1) + ",\"y\":" + String(placeY, 1) + ",\"heading\":" + String(placeH, 1) + "},";
  json += "\"busy\":" + String(busy ? "true" : "false") + ",";
  json += "\"servoBoard\":" + String(servos.boardFound ? "true" : "false") + ",\"servoFault\":" + String(servoFault ? "true" : "false") + ",";
  json += "\"restarted\":\"" + String(restartedBy()) + "\",";
  json += "\"uptime\":" + String(millis() / 1000) + ",";
  json += "\"currentFace\":\"" + String(eyes.name()) + "\",";
  json += "\"networkConnected\":" + String(networkConnected ? "true" : "false") + ",";
  json += "\"apIP\":\"" + WiFi.softAPIP().toString() + "\"";
  if (networkConnected) json += ",\"networkIP\":\"" + networkIP.toString() + "\"";
  server.send(200, "application/json", json + "}");
}

// GET /api/servos: the 12 joints; POST /api/servos?motor=1-12&trim=-12..12 | &dir=-1|1 | save=1 | reset=1
void handleServos() {
  if (server.method() == HTTP_POST) {
    int m = server.arg("motor").toInt() - 1;
    if (server.hasArg("trim")) order(Order::Trim, m, server.arg("trim").toInt());
    if (server.hasArg("dir")) order(Order::Dir, m, server.arg("dir").toInt());
    if (server.hasArg("reset")) order(Order::ZeroTrims);
    if (server.hasArg("save")) order(Order::Save);
    server.send(200, "application/json", "{\"status\":\"ok\"}");
    return;
  }
  String json = "[";
  for (int j = 0; j < NJ; j++) {
    const ServoDef& s = SERVO_MAP[j];
    if (j) json += ",";
    json += "{\"joint\":\"" + String(s.joint) + "\",\"plug\":\"" +
            String(s.channel) +
            "\",\"trim\":" + String(servos.trim[j]) + ",\"dir\":" + String(servos.dir[j]) + "}";
  }
  server.send(200, "application/json", json + "]");
}

// One string field of a flat JSON object ("" if it isn't there).
String jsonField(const String& body, const char* key) {
  int i = body.indexOf("\"" + String(key) + "\"");
  if (i < 0) return "";
  i = body.indexOf(':', i + strlen(key) + 2);
  if (i < 0) return "";
  int a = body.indexOf('"', i + 1), b = a < 0 ? -1 : body.indexOf('"', a + 1);
  return b < 0 ? String("") : body.substring(a + 1, b);
}

void handleApiCommand() {                        // POST {"command": "...", "face": "..."}, either or both
  if (server.method() != HTTP_POST) { server.send(405, "application/json", "{\"error\":\"Method not allowed\"}"); return; }
  String body = server.arg("plain"), cmd = jsonField(body, "command"), face = jsonField(body, "face");
  if (!cmd.length() && !face.length()) { server.send(400, "application/json", "{\"error\":\"Missing command field\"}"); return; }
  if (cmd.length()) {
    faceAsked = "";
    if (!command(cmd)) { server.send(400, "application/json", "{\"error\":\"Unknown command\"}"); return; }
  }
  if (face.length()) {
    if (!eyes.set(face.c_str())) { server.send(400, "application/json", "{\"error\":\"Unknown face\"}"); return; }
    faceAsked = face;
  }
  server.send(200, "application/json", cmd.length() ? "{\"status\":\"ok\",\"message\":\"Command executed\"}"
                                                    : "{\"status\":\"ok\",\"message\":\"Face updated\"}");
}

// ---------------------------------------------------------------- WiFi (from here to setup(): Sesame's own code)
// Escape a string for embedding in a JSON string literal. Handles backslash,
// double-quote, and control characters (SSIDs are arbitrary octets — a nearby
// network with a newline in its name must not break the whole response).
String jsonEscape(const String& s) {
  String out;
  out.reserve(s.length() + 8);
  for (unsigned int i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '\\') out += "\\\\";
    else if (c == '"') out += "\\\"";
    else if ((uint8_t)c < 0x20) {
      char buf[8];
      snprintf(buf, sizeof(buf), "\\u%04x", (uint8_t)c);
      out += buf;
    } else out += c;
  }
  return out;
}

// Start (or restart, after MDNS.end()) the mDNS responder. Tracks the result
// in mdnsOk so the API can avoid advertising a .local name that won't resolve.
bool startMdns() {
  mdnsOk = MDNS.begin(deviceHostname.c_str());
  if (mdnsOk) {
    MDNS.addService("http", "tcp", 80);
    Serial.println("mDNS responder started: http://" + deviceHostname + ".local");
  } else {
    Serial.println("Error setting up mDNS responder!");
  }
  return mdnsOk;
}

// Post-join side effects shared by the boot path and the web provisioning
// path: re-announce mDNS on the new station interface and rebuild the serial
// line for the joined network.
void announceNetwork(const String& ssid) {
  MDNS.end();
  startMdns();
  wifiInfoText = "AP: " + String(AP_SSID) + " (" + WiFi.softAPIP().toString() +
                 ")  |  Network: " + ssid + " (" + networkIP.toString() + ") or " +
                 deviceHostname + ".local  |  ";
}

// Serial line for AP-only operation (no station connection).
void setApOnlyInfoText() {
  wifiInfoText = "Connect to WiFi: " + String(AP_SSID) + "  |  IP: " + WiFi.softAPIP().toString() + "  |  Captive Portal will auto-open!  |  ";
}

// Force the WiFi info scroll back on, even if the user has already driven the
// robot (recordInput() normally suppresses it permanently). Used after web
// provisioning so the new address is actually visible on the OLED.
void showWifiInfoNow() {
  Serial.println(wifiInfoText);
}

// Blocking connect for the BOOT path only (the web server isn't running yet,
// so waiting here is harmless). Keeps the SoftAP alive via WIFI_AP_STA.
// Fast-fails on terminal states (wrong password / SSID not found) and stops
// background retries on failure. The web path uses updateWifiSetup() instead.
bool connectToWifi(const String& ssid, const String& pass, uint32_t timeoutMs) {
  if (ssid.length() == 0) return false;

  Serial.println("Connecting to WiFi network: " + ssid);
  WiFi.mode(WIFI_AP_STA);                 // keep AP up alongside station
  WiFi.setHostname(deviceHostname.c_str());
  WiFi.begin(ssid.c_str(), pass.c_str());

  unsigned long start = millis();
  while ((millis() - start) < timeoutMs) {
    wl_status_t st = WiFi.status();
    if (st == WL_CONNECTED) break;
    // Terminal states — waiting longer won't help.
    if ((millis() - start) > 1000 && (st == WL_CONNECT_FAILED || st == WL_NO_SSID_AVAIL)) break;
    delay(250);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi connect failed.");
    WiFi.disconnect();  // stop the driver retrying bad credentials in the background
    return false;
  }

  networkConnected = true;
  networkIP = WiFi.localIP();
  Serial.print("Connected! IP: ");
  Serial.println(networkIP);
  return true;
}

// Finish a web-initiated connect attempt (success or failure).
void finishWifiSetup(const String& err) {
  wifiSetupError = err;
  wifiSetupPass = "";  // don't keep the password in RAM longer than needed
  wifiSetupState = WIFI_SETUP_IDLE;
}

// Drives the non-blocking web connect from loop(). Also acts as a watchdog
// that keeps the cached networkConnected/networkIP honest if the router
// drops (or restores) the station link later.
void updateWifiSetup() {
  if (wifiSetupState == WIFI_SETUP_IDLE) {
    static unsigned long lastCheckMs = 0;
    if (millis() - lastCheckMs >= 5000) {
      lastCheckMs = millis();
      bool live = (WiFi.status() == WL_CONNECTED);
      if (live != networkConnected) {
        networkConnected = live;
        if (live) {
          networkIP = WiFi.localIP();
          announceNetwork(WiFi.SSID());
        } else {
          Serial.println("Station link lost.");
        }
      }
    }
    return;
  }

  if (wifiSetupState == WIFI_SETUP_QUEUED) {
    // Wait for the HTTP response to reach the client: joining a router on
    // another channel drags the SoftAP with it and deauths AP clients.
    if (millis() - wifiSetupQueuedMs < WIFI_SETUP_START_DELAY_MS) return;
    Serial.println("Connecting to WiFi network: " + wifiSetupSsid);
    WiFi.mode(WIFI_AP_STA);
    WiFi.setHostname(deviceHostname.c_str());
    WiFi.begin(wifiSetupSsid.c_str(), wifiSetupPass.c_str());
    wifiSetupStartMs = millis();
    wifiSetupState = WIFI_SETUP_CONNECTING;
    return;
  }

  // WIFI_SETUP_CONNECTING
  wl_status_t st = WiFi.status();
  if (st == WL_CONNECTED) {
    networkConnected = true;
    networkIP = WiFi.localIP();
    Serial.println("Connected! IP: " + networkIP.toString());
    announceNetwork(wifiSetupSsid);
    showWifiInfoNow();
    finishWifiSetup("");
    return;
  }
  // Grace period before trusting terminal states: right after WiFi.begin()
  // the status can still reflect the previous attempt.
  bool terminal = (millis() - wifiSetupStartMs > 1000) &&
                  (st == WL_CONNECT_FAILED || st == WL_NO_SSID_AVAIL);
  if (terminal || (millis() - wifiSetupStartMs) >= WIFI_CONNECT_TIMEOUT_MS) {
    String err = (st == WL_NO_SSID_AVAIL)  ? "Network not found"
               : (st == WL_CONNECT_FAILED) ? "Wrong password or connection rejected"
                                           : "Connection timed out";
    Serial.println("WiFi connect failed: " + err);
    WiFi.disconnect();        // cancel the attempt; stop background retries
    networkConnected = false; // WiFi.begin() already tore down any previous link
    setApOnlyInfoText();      // OLED must not keep advertising a dead network IP
    finishWifiSetup(err);
  }
}

// GET /api/wifi/scan -> {"scanning":true} while the async scan runs, then a
// JSON array of nearby networks (raw; the UI dedups/sorts). Async keeps the
// captive portal responsive — the blocking scan stalls loop() for 2-4s.
void handleWifiScan() {
  int n = WiFi.scanComplete();
  if (n == WIFI_SCAN_RUNNING) {
    server.send(200, "application/json", "{\"scanning\":true}");
    return;
  }
  if (n < 0) {  // no scan results yet -> start one (unless a connect is mid-flight)
    if (wifiSetupState != WIFI_SETUP_IDLE) {
      server.send(200, "application/json", "{\"scanning\":true}");
      return;
    }
    if (WiFi.getMode() == WIFI_AP) {
      WiFi.mode(WIFI_AP_STA);   // station iface must be up to scan
      wifiRestoreApOnly = true; // drop it again once the scan is done
    }
    WiFi.scanNetworks(true /*async*/);
    server.send(200, "application/json", "{\"scanning\":true}");
    return;
  }

  String json = "[";
  json.reserve(n * 64 + 2);
  for (int i = 0; i < n; i++) {
    if (i > 0) json += ",";
    json += "{\"ssid\":\"" + jsonEscape(WiFi.SSID(i)) + "\",";
    json += "\"rssi\":" + String(WiFi.RSSI(i)) + ",";
    json += "\"secure\":" + String(WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? "false" : "true") + "}";
  }
  json += "]";
  WiFi.scanDelete();
  // Restore the deliberate AP-only fallback if the scan was the only reason
  // the station interface came up.
  if (wifiRestoreApOnly && wifiSetupState == WIFI_SETUP_IDLE && WiFi.status() != WL_CONNECTED) {
    WiFi.mode(WIFI_AP);
  }
  wifiRestoreApOnly = false;
  server.send(200, "application/json", json);
}

// POST /api/wifi/connect (form: ssid, password) -> {"success":true,"pending":true}.
// The attempt itself runs from loop() (updateWifiSetup) so this handler never
// blocks; the UI polls /api/wifi/status for the outcome.
void handleWifiConnect() {
  if (server.method() != HTTP_POST) {
    server.send(405, "application/json", "{\"success\":false,\"error\":\"Method not allowed\"}");
    return;
  }
  String ssid = server.arg("ssid");
  if (ssid.length() == 0) {
    server.send(400, "application/json", "{\"success\":false,\"error\":\"SSID required\"}");
    return;
  }
  if (wifiSetupState != WIFI_SETUP_IDLE) {
    server.send(409, "application/json", "{\"success\":false,\"error\":\"Connection attempt already in progress\"}");
    return;
  }

  wifiSetupSsid = ssid;
  wifiSetupPass = server.arg("password");
  wifiSetupError = "";
  wifiSetupQueuedMs = millis();
  wifiSetupState = WIFI_SETUP_QUEUED;
  wifiRestoreApOnly = false;  // an explicit connect supersedes scan cleanup
  server.send(200, "application/json", "{\"success\":true,\"pending\":true}");
}

// GET /api/wifi/status -> station state for the Settings panel, including
// in-progress attempts and the last error so the UI can poll for the result.
void handleWifiStatus() {
  bool connected = (WiFi.status() == WL_CONNECTED);
  String json = "{\"connected\":" + String(connected ? "true" : "false");
  json += ",\"connecting\":" + String(wifiSetupState != WIFI_SETUP_IDLE ? "true" : "false");
  if (wifiSetupError.length() > 0) {
    json += ",\"lastError\":\"" + jsonEscape(wifiSetupError) + "\"";
  }
  if (connected) {
    json += ",\"ssid\":\"" + jsonEscape(WiFi.SSID()) + "\"";
    json += ",\"ip\":\"" + WiFi.localIP().toString() + "\"";
    json += ",\"host\":\"" + deviceHostname + ".local\"";
    json += ",\"mdns\":" + String(mdnsOk ? "true" : "false");
    json += ",\"rssi\":" + String(WiFi.RSSI());
  }
  json += "}";
  server.send(200, "application/json", json);
}

// Unmatched routes: JSON 404 for API paths (a typo'd /api/* URL must not get
// 200 + portal HTML), captive-portal redirect for everything else.
void handleNotFound() {
  if (server.uri().startsWith("/api/")) {
    server.send(404, "application/json", "{\"error\":\"Not found\"}");
    return;
  }
  handleRoot();
}

// ---------------------------------------------------------------- setup and loop
void setup() {
  servos.begin();                                // first: holds every servo off
  Serial.begin(115200);
  randomSeed(esp_random());
  if (!servos.boardFound) Serial.println("Servo board missing. Check 43 to SDA, 44 to SCL, + to VCC, - to GND, and that the camera board says V1.1.");

  Preferences p;                                 // switched on on the dock: it knows, and stays still with its servos off
  p.begin("place", true);
  const bool docked = p.getBool("docked", false);
  place.ahead = within(p.getFloat("ahead", 1), 0.6f, 1.4f); place.drift = within(p.getFloat("drift", 0), -0.3f, 0.3f);
  p.end();
  motion.sprintOn = ALLOW_SPRINT; motion.gentle = GENTLE_MOVES;
  motion.style = playWalks; motion.reset(docked);
  if (docked) place.set(0, 0, 0);
  onDock = docked; learnedAhead = place.ahead; learnedDrift = place.drift;

  orders = xQueueCreate(32, sizeof(Order));
  loops.silentMs = KEEP_ASKING_MS; loops.longestMs = LONGEST_WALK_MS; loops.restMs = WALK_REST_MS;
  guard.silentMs = BRAIN_SILENT_MS; guard.holdMs = PERSON_HOLD_MS; guard.maxMoveMs = BRAIN_MAX_MOVE_MS;
  xTaskCreatePinnedToCore(motionTask, "motion", 6144, nullptr, 20, nullptr, 1);     // WiFi and the camera work on core 0
  if (docked) Serial.println(F("It was on its dock: servos off until somebody asks for something."));
  if (*restartedBy()) Serial.printf("It restarted by itself: %s\n", restartedBy());

  startSound();
  startCamera();

  WiFi.persistent(false);                        // WiFi details typed into the web page are not kept in flash
  WiFi.mode(WIFI_AP);
  if (ENABLE_NETWORK_MODE && strlen(NETWORK_SSID) && !connectToWifi(NETWORK_SSID, NETWORK_PASS, WIFI_CONNECT_TIMEOUT_MS)) WiFi.mode(WIFI_AP);
  WiFi.onEvent([](WiFiEvent_t) { order(Order::Release); }, ARDUINO_EVENT_WIFI_AP_STADISCONNECTED);   // a phone went away
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);
  if (networkConnected) announceNetwork(NETWORK_SSID);
  else { setApOnlyInfoText(); startMdns(); }
  dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());

  server.on("/", handleRoot);
  server.on("/cmd", handleCommandWeb);
  server.on("/getSettings", handleGetSettings);
  server.on("/setSettings", handleSetSettings);
  server.on("/api/status", handleGetStatus);
  server.on("/api/command", handleApiCommand);
  server.on("/api/servos", handleServos);
  server.on("/api/brain", handleBrain);
  server.on("/api/ai", handleAi);
  server.on("/api/wifi/scan", handleWifiScan);
  server.on("/api/wifi/connect", handleWifiConnect);
  server.on("/api/wifi/status", handleWifiStatus);
  server.onNotFound(handleNotFound);
  server.begin();
  startHead();
  showWifiInfoNow();
  Serial.println(F("Tiny Snappy is ready. Type help."));
}

void updateFace() {                              // the eyes follow the movement unless a face was asked for
  static int seen = -2, seenPosture = -1;
  if (nowPlaying != seen || nowPosture != seenPosture) {
    seen = nowPlaying; seenPosture = nowPosture;
    if (!faceAsked.length()) eyes.set(seen >= 0 ? MOVES[seen].eyes : seenPosture == SITTING ? "sleepy" : "default");
  }
  static uint32_t awakeMs = 0;
  if (servosOn || eyes.listening || talking) awakeMs = millis();
  eyes.asleep = millis() - awakeMs > 120000;
}

// The robot's own hotspot is only needed without the home WiFi. The radio never naps: some power banks switch off when little is drawn.
void updateHotspot() {
  static bool hotspot = true;
  static uint32_t useMs = 0, goneMs = 0;
  uint32_t now = millis();
  bool wifiWork = wifiSetupState != WIFI_SETUP_IDLE || WiFi.scanComplete() == WIFI_SCAN_RUNNING;
  if (networkConnected) goneMs = now;
  if (!networkConnected || wifiWork || (hotspot && WiFi.softAPgetStationNum())) useMs = now;
  if (HOTSPOT_OFF_MS && hotspot && now - useMs > HOTSPOT_OFF_MS) {
    hotspot = false;
    dnsServer.stop();
    WiFi.softAPdisconnect(true);
    Serial.println(F("On the home WiFi: the robot's own hotspot is off."));
  } else if (!hotspot && now - goneMs > 10000) {                     // the way in for a person, whatever happens to the router
    hotspot = true; useMs = now;
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(AP_SSID, AP_PASS);
    dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());
    if (strlen(NETWORK_SSID)) WiFi.begin(NETWORK_SSID, NETWORK_PASS);
    Serial.println(F("Home WiFi lost: the robot's own hotspot is on again."));
  }
}

// Kept through a restart: whether it sits on the dock, and how it really walks. Flash is written only when that changes, and never while it moves.
void rememberPlace() {
  static bool saved = onDock;
  if (saved == onDock || busy) return;
  saved = onDock;
  Preferences p;
  p.begin("place", false);
  p.putBool("docked", saved);
  p.putFloat("ahead", learnedAhead); p.putFloat("drift", learnedDrift);
  p.end();
}

// The screen board listens on both networks: the home one, or the robot's own hotspot
void tellEyes() {
  static WiFiUDP udp;
  static char last[80] = "";
  static uint32_t sentMs = 0;
  char now[80];
  eyes.line(now, sizeof(now));
  if (!strcmp(now, last) && millis() - sentMs < 500) return;
  strcpy(last, now); sentMs = millis();
  for (int net = 0; net < 2; net++) {
    if (net == 0 ? !networkConnected : !WiFi.softAPgetStationNum()) continue;
    udp.beginPacket(net == 0 ? WiFi.broadcastIP() : WiFi.softAPBroadcastIP(), EYES_PORT);
    udp.write((const uint8_t*)now, strlen(now));
    udp.endPacket();
  }
}

void serialLine(char* s) {
  int a, b;
  if (!strcmp(s, "help")) {
    Serial.println(F("run <name> (a walk or dance lasts 1 second: keep sending it) | list | stop | off | centre | face <name> | <1-12> <0-180> | trim | trim <1-12> <deg>"
                     " | trim save | trim reset | dir <1-12> <1|-1> | speed <50-100> | walks <0 usual, 1 high steps, 2 gentle walk, 3 sprint>"));
  } else if (!strcmp(s, "list")) {
    Serial.print(F("sit stand stop off centre dock leave on_dock off_dock"));
    for (int i = 0; i < MOVE_COUNT; i++) { Serial.print(' '); Serial.print(MOVES[i].name); }
    Serial.println();
  } else if (!strncmp(s, "run ", 4)) {
    faceAsked = "";
    Serial.println(command(s + 4) ? F("OK") : F("Unknown movement: try list"));
  } else if (!strcmp(s, "stop") || !strcmp(s, "off") || !strcmp(s, "centre") || !strcmp(s, "center")) {
    command(s); Serial.println(F("OK"));
  } else if (!strncmp(s, "face ", 5)) {
    if (eyes.set(s + 5)) { faceAsked = s + 5; Serial.println(F("OK")); } else Serial.println(F("Unknown face"));
  } else if (!strcmp(s, "trim")) {
    for (int j = 0; j < NJ; j++)
      Serial.printf("%2d %-16s trim %+d  dir %+d\n", j + 1, SERVO_MAP[j].joint, servos.trim[j], servos.dir[j]);
  } else if (!strcmp(s, "trim save")) { order(Order::Save); Serial.println(F("Saved in flash"));
  } else if (!strcmp(s, "trim reset")) { order(Order::ZeroTrims); Serial.println(F("All trims 0 (not saved yet)"));
  } else if (sscanf(s, "trim %d %d", &a, &b) == 2) { order(Order::Trim, a - 1, b); Serial.println(F("OK"));
  } else if (sscanf(s, "dir %d %d", &a, &b) == 2) { order(Order::Dir, a - 1, b); Serial.println(F("OK"));
  } else if (sscanf(s, "walks %d", &a) == 1) { if (mayWalk(a)) { playWalks = a; Serial.println(F("OK")); } else Serial.println(F("Switched off (ALLOW_SPRINT in config.h), or no such walk"));
  } else if (sscanf(s, "speed %d", &a) == 1) { playSpeed = constrain(a, 50, 100) / 100.0f; Serial.println(F("OK"));
  } else if (sscanf(s, "%d %d", &a, &b) == 2 && a >= 1 && a <= NJ) { order(Order::Test, a - 1, b); Serial.println(F("OK"));
  } else Serial.println(F("Type help"));
}

void loop() {
  dnsServer.processNextRequest();
  server.handleClient();
  updateWifiSetup();
  updateFace();
  updateHotspot();
  rememberPlace();
  tellEyes();
  if (brainHeardMs && millis() - brainHeardMs > BRAIN_SILENT_MS) { brainHeardMs = 0; eyes.listening = false; }   // it is gone
  static char line[48];
  static uint8_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { line[n] = 0; if (n) serialLine(line); n = 0; }
    else if (n < sizeof(line) - 1) line[n++] = c;
  }
  delay(2);
}
