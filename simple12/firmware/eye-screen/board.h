#pragma once
// The Waveshare ESP32-S3-LCD-3.16: pins and the screen's start-up. Pins from docs.waveshare.com/ESP32-S3-LCD-3.16. The start-up table is the maker's own
// (lcd_init_cmds), from github.com/waveshareteam/ESP32-S3-LCD-3.16, examples/arduino/examples/08_LVGL_V9_Test/lvgl_port.c, Apache-2.0: the same license text
// as LICENSE-Apache-2.0-sesame.txt in this folder.
#include <Arduino.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_rgb.h>

#define PANEL_W 320                  // the panel stands upright by itself; in the robot it lies on its side
#define PANEL_H 820
#define PIN_SDA 1
#define PIN_CLK 2
#define PIN_CS_A 0                   // the maker's program says 0, the maker's table of pins says 42: both are driven
#define PIN_CS_B 42
#define PIN_RESET 16
#define PIN_LIGHT 6
// GPIO 15 and 7 are the motion chip's two wires. The camera board reads that chip over them: never use them here.

struct Cmd { uint8_t cmd; uint8_t n; uint8_t wait; uint8_t d[16]; };
static const Cmd START_UP[] = {
  {0xFF, 5, 0, {0x77, 0x01, 0x00, 0x00, 0x13}}, {0xEF, 1, 0, {0x08}}, {0xFF, 5, 0, {0x77, 0x01, 0x00, 0x00, 0x10}}, {0xC0, 2, 0, {0xE5, 0x02}},
  {0xC1, 2, 0, {0x15, 0x0A}}, {0xC2, 2, 0, {0x07, 0x02}}, {0xCC, 1, 0, {0x10}},
  {0xB0, 16, 0, {0x00, 0x08, 0x51, 0x0D, 0xCE, 0x06, 0x00, 0x08, 0x08, 0x24, 0x05, 0xD0, 0x0F, 0x6F, 0x36, 0x1F}},
  {0xB1, 16, 0, {0x00, 0x10, 0x4F, 0x0C, 0x11, 0x05, 0x00, 0x07, 0x07, 0x18, 0x02, 0xD3, 0x11, 0x6E, 0x34, 0x1F}},
  {0xFF, 5, 0, {0x77, 0x01, 0x00, 0x00, 0x11}}, {0xB0, 1, 0, {0x4D}}, {0xB1, 1, 0, {0x37}}, {0xB2, 1, 0, {0x87}}, {0xB3, 1, 0, {0x80}}, {0xB5, 1, 0, {0x4A}},
  {0xB7, 1, 0, {0x85}}, {0xB8, 1, 0, {0x21}}, {0xB9, 2, 0, {0x00, 0x13}}, {0xC0, 1, 0, {0x09}}, {0xC1, 1, 0, {0x78}}, {0xC2, 1, 0, {0x78}}, {0xD0, 1, 0, {0x88}},
  {0xE0, 3, 100, {0x80, 0x00, 0x02}}, {0xE1, 11, 0, {0x0F, 0xA0, 0x00, 0x00, 0x10, 0xA0, 0x00, 0x00, 0x00, 0x60, 0x60}},
  {0xE2, 13, 0, {0x30, 0x30, 0x60, 0x60, 0x45, 0xA0, 0x00, 0x00, 0x46, 0xA0, 0x00, 0x00, 0x00}}, {0xE3, 4, 0, {0x00, 0x00, 0x33, 0x33}}, {0xE4, 2, 0, {0x44, 0x44}},
  {0xE5, 16, 0, {0x0F, 0x4A, 0xA0, 0xA0, 0x11, 0x4A, 0xA0, 0xA0, 0x13, 0x4A, 0xA0, 0xA0, 0x15, 0x4A, 0xA0, 0xA0}}, {0xE6, 4, 0, {0x00, 0x00, 0x33, 0x33}},
  {0xE7, 2, 0, {0x44, 0x44}}, {0xE8, 16, 0, {0x10, 0x4A, 0xA0, 0xA0, 0x12, 0x4A, 0xA0, 0xA0, 0x14, 0x4A, 0xA0, 0xA0, 0x16, 0x4A, 0xA0, 0xA0}},
  {0xEB, 7, 0, {0x02, 0x00, 0x4E, 0x4E, 0xEE, 0x44, 0x00}},
  {0xED, 16, 0, {0xFF, 0xFF, 0x04, 0x56, 0x72, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x27, 0x65, 0x40, 0xFF, 0xFF}}, {0xEF, 6, 0, {0x08, 0x08, 0x08, 0x40, 0x3F, 0x64}},
  {0xFF, 5, 0, {0x77, 0x01, 0x00, 0x00, 0x13}}, {0xE8, 2, 0, {0x00, 0x0E}}, {0xFF, 5, 0, {0x77, 0x01, 0x00, 0x00, 0x00}}, {0x11, 0, 120, {}},
  {0xFF, 5, 0, {0x77, 0x01, 0x00, 0x00, 0x13}}, {0xE8, 2, 10, {0x00, 0x0C}}, {0xE8, 2, 0, {0x00, 0x00}}, {0xFF, 5, 0, {0x77, 0x01, 0x00, 0x00, 0x00}},
  {0x3A, 1, 0, {0x55}}, {0x36, 1, 0, {0x00}}, {0x35, 1, 0, {0x00}}, {0x29, 0, 20, {}}};

class Panel {
 public:
  uint16_t* frame[2] = {nullptr, nullptr};
  bool begin() {
    for (int p : {PIN_SDA, PIN_CLK, PIN_CS_A, PIN_CS_B, PIN_RESET}) pinMode(p, OUTPUT);
    select(false); digitalWrite(PIN_CLK, LOW);
    ledcAttach(PIN_LIGHT, 50000, 8); ledcWrite(PIN_LIGHT, 0);
    digitalWrite(PIN_RESET, LOW); delay(10); digitalWrite(PIN_RESET, HIGH); delay(120);
    const uint8_t page0[5] = {0x77, 0x01, 0x00, 0x00, 0x00}, zero = 0, colour = 0x50;       // as the maker's driver does before its table
    send(0xFF, page0, 5); send(0x36, &zero, 1); send(0x3A, &colour, 1);
    for (const Cmd& c : START_UP) { send(c.cmd, c.d, c.n); if (c.wait) delay(c.wait); }

    esp_lcd_rgb_panel_config_t c = {};
    c.clk_src = LCD_CLK_SRC_DEFAULT;
    c.timings.pclk_hz = 18000000; c.timings.h_res = PANEL_W; c.timings.v_res = PANEL_H;
    c.timings.hsync_back_porch = 30; c.timings.hsync_front_porch = 30; c.timings.hsync_pulse_width = 6;
    c.timings.vsync_back_porch = 20; c.timings.vsync_front_porch = 20; c.timings.vsync_pulse_width = 40;
    c.data_width = 16; c.in_color_format = LCD_COLOR_FMT_RGB565; c.out_color_format = LCD_COLOR_FMT_RGB565;
    c.num_fbs = 2; c.bounce_buffer_size_px = 10 * PANEL_W; c.dma_burst_size = 64;
    c.hsync_gpio_num = GPIO_NUM_38; c.vsync_gpio_num = GPIO_NUM_39; c.de_gpio_num = GPIO_NUM_40; c.pclk_gpio_num = GPIO_NUM_41; c.disp_gpio_num = GPIO_NUM_NC;
    static const int DATA[16] = {21, 5, 45, 48, 47, 14, 13, 12, 11, 10, 9, 17, 46, 3, 8, 18};      // blue, green, red
    for (int i = 0; i < 16; i++) c.data_gpio_nums[i] = (gpio_num_t)DATA[i];
    c.flags.fb_in_psram = 1;
    if (esp_lcd_new_rgb_panel(&c, &panel_) != ESP_OK || esp_lcd_panel_reset(panel_) != ESP_OK || esp_lcd_panel_init(panel_) != ESP_OK) return false;
    void *a, *b;
    if (esp_lcd_rgb_panel_get_frame_buffer(panel_, 2, &a, &b) != ESP_OK) return false;
    frame[0] = (uint16_t*)a; frame[1] = (uint16_t*)b;
    return true;
  }
  void show(int i) { esp_lcd_panel_draw_bitmap(panel_, 0, 0, PANEL_W, PANEL_H, frame[i]); }        // its own buffer: it only switches to it
  void light(uint8_t v) { ledcWrite(PIN_LIGHT, v); }

 private:
  esp_lcd_panel_handle_t panel_ = nullptr;
  static void select(bool on) { digitalWrite(PIN_CS_A, !on); digitalWrite(PIN_CS_B, !on); }
  static void word9(bool data, uint8_t v) {                           // nine bits: first "is it data", then the byte
    for (int i = 8; i >= 0; i--) {
      digitalWrite(PIN_SDA, i == 8 ? data : (v >> i) & 1);
      delayMicroseconds(1); digitalWrite(PIN_CLK, HIGH); delayMicroseconds(1); digitalWrite(PIN_CLK, LOW);
    }
  }
  static void send(uint8_t cmd, const uint8_t* d, int n) {
    select(true);
    word9(false, cmd);
    for (int i = 0; i < n; i++) word9(true, d[i]);
    select(false);
  }
};
