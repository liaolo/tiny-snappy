// Table test, before you print a body: can your power bank feed the 8 servos?
// Parts: the DFR1154 (hardware V1.1), the PCA9685 servo board, 8 MG90S servos lying loose on the table, the power bank. Nothing else.
//
//   1. Arduino IDE: ESP32S3 Dev Module, USB CDC On Boot: Enabled, PSRAM: OPI PSRAM, Flash Size: 16MB. Upload this sketch.
//   2. Unplug the computer. Connect both boards to the power bank the way they will be in the robot.
//   3. Press BOOT on the camera board. The test runs by itself for about 7 minutes.
//
//   The board's light blinks the number of the step before each step:
//     1-8   that many servos swing together, at the robot's own speed
//     9     all 8 start at the same moment, as fast as they can, while the radio works: harder than the robot ever is
//     10    three minutes of nothing, then one movement. Some banks switch off when little is drawn
//   Light on without blinking: every step passed.
//   Light flickers fast, pauses, and then blinks a number: the power went away in that step. Press BOOT to begin again.
// Watch as well: does the bank's own display or light go out? Do the servos stutter, or go limp? If only the servos stop and the light goes on
// counting, the bank switched off the servos' socket: that is a failure too, and only you can see it.
// The servos turn freely here. In the robot they also carry weight, so passing is needed but does not prove everything.
#include <Preferences.h>
#include <WiFi.h>
#include <Wire.h>

#if !ARDUINO_USB_CDC_ON_BOOT
#error "Tools > USB CDC On Boot > Enabled. Otherwise the serial monitor uses the two wires of the servo board."
#endif
static const int SDA_PIN = 43, SCL_PIN = 44, LIGHT = 3, BUTTON = 0, PCA = 0x40;
static const int CHANNELS = 8;                   // servos on channels 0 to 7
Preferences store;

bool put(uint8_t reg, uint8_t v) { Wire.beginTransmission(PCA); Wire.write(reg); Wire.write(v); return Wire.endTransmission() == 0; }
bool allOff() { Wire.beginTransmission(PCA); const uint8_t b[5] = {0xFA, 0, 0, 0, 0x10}; Wire.write(b, 5); return Wire.endTransmission() == 0; }
bool setUpServoBoard() {
  bool ok = allOff() && put(0x00, 0x30) && put(0xFE, 121) && put(0x01, 0x04) && allOff() && put(0x00, 0x20);      // 50 pulses a second
  delay(1);
  return ok;
}
// Servo n to an angle around its middle, -45 to 45 degrees
void servo(int n, float degrees) {
  uint16_t us = 1500 + constrain(degrees, -45.0f, 45.0f) * 1000 / 90, from = n * 440, to = from + (uint32_t)us * 4096 / 20000;
  Wire.beginTransmission(PCA);
  Wire.write(0x06 + 4 * n);
  Wire.write(from & 255); Wire.write(from >> 8); Wire.write(to & 255); Wire.write(to >> 8);
  Wire.endTransmission();
}
void blinks(int n, int ms = 250) {
  for (int i = 0; i < n; i++) { digitalWrite(LIGHT, HIGH); delay(ms); digitalWrite(LIGHT, LOW); delay(ms); }
  delay(800);
}
void waitForButton() { while (digitalRead(BUTTON)) delay(10); while (!digitalRead(BUTTON)) delay(10); delay(200); }
void begin(int step, const char* what) {
  store.putInt("step", step);                    // if the power goes away now, the next start knows where
  Serial.printf("Step %d: %s\n", step, what);
  blinks(step);
}

void test() {
  if (!setUpServoBoard()) {
    Serial.println("The servo board does not answer. 43 to SDA, 44 to SCL, + to VCC, - to GND. The camera board must say V1.1.");
    for (;;) { blinks(1, 60); delay(1000); }
  }
  for (int n = 1; n <= CHANNELS; n++) {
    begin(n, "servos swinging together");
    for (int c = 0; c < n; c++) { servo(c, 0); delay(300); }
    for (uint32_t t0 = millis(); millis() - t0 < 10000; delay(20))
      for (int c = 0; c < n; c++) servo(c, 25 * sinf((millis() - t0) / 1000.0f * 6.283f * 1.2f + (c & 1 ? 3.1416f : 0)));
    allOff();
    delay(2000);
  }
  begin(9, "all 8 jump at once, radio on");
  WiFi.mode(WIFI_STA);
  WiFi.scanNetworks(true);
  for (int i = 0; i < 20; i++) {
    for (int c = 0; c < CHANNELS; c++) servo(c, i & 1 ? 30 : -30);
    delay(500);
    if (WiFi.scanComplete() >= 0) { WiFi.scanDelete(); WiFi.scanNetworks(true); }
  }
  allOff();
  begin(10, "three minutes of nothing, then one movement");
  delay(180000);
  for (int i = 0; i < 6; i++) { servo(0, i & 1 ? 20 : -20); delay(500); }
  allOff();
  store.putInt("step", 0);
  Serial.println("Finished. Did servo 1 move at the very end, and did the bank stay on? Then it passed.");
  digitalWrite(LIGHT, HIGH);
}

void setup() {
  pinMode(LIGHT, OUTPUT);
  pinMode(BUTTON, INPUT_PULLUP);
  Wire.begin(SDA_PIN, SCL_PIN, 200000);
  allOff();
  Serial.begin(115200);
  store.begin("banktest", false);
  int failed = store.getInt("step", 0);
  while (failed && digitalRead(BUTTON)) { blinks(10, 50); blinks(failed); Serial.printf("The power went away in step %d. BOOT: again.\n", failed); }
  store.putInt("step", 0);
  digitalWrite(LIGHT, LOW);
  if (failed) { while (!digitalRead(BUTTON)) delay(10); delay(200); }
  Serial.println("Press BOOT to begin.");
  waitForButton();
  test();
}
void loop() { delay(1000); }
