// WatchSensor - the Waveshare ESP32-S3-Touch-AMOLED-2.06 watch as an XPlus steering sensor.
// Worn on a wrist, head or knee, or held in the hand and pointed: calibration learns whatever
// movement is used (MotionSteer: gyro + accelerometer). It sends XPlusLink packets over
// ESP-NOW to an XPlus receiver (CardputerDongle).
//
// Screen: tap to use.
//   Calibrate  Keep still, then as far LEFT as is comfortable and back, RIGHT and back
//              (and UP and DOWN with 4 directions)
//   Centre     where it is now becomes the middle (keeps the learnt movements)
//   Pause      stick to the middle until Go
//   Settings   two pages: Worn on, Directions, Steadiness, Dead zone / Response, Full steering at,
//              Screen button, Pair
// Worn (screen button off): the main screen LOCKS after 20 s without a touch, so an arm or sleeve
// brushing it can't press anything; hold the lock for 1 s to unlock.
// Held (screen button on): the lower half of the screen is a gamepad button; tap the status pill
// at the top for the controls.
// Start-up: once it's first still, it checks it's worn as at the last calibration; tilted more than
// 25 deg shows "Worn differently: Calibrate?" until Calibrate or Centre.
// BOOT button (side): press = pause/go, hold 2 s = calibrate, hold 6 s = pair. Never locked.
// Serial (115200): INFO (JSON), CAL, ZERO, PAIR, FORGET, PAUSE 1|0, STREAM 1|0 (values at 50 Hz),
//   IMU, PMU (diagnostics), SIMTEST (checks the motion maths with made-up movements)
//
// Hardware (Waveshare's pin_config.h): CO5300 AMOLED 410x502 on QSPI, FT3168 touch (0x38),
// QMI8658 IMU (0x6B) and AXP2101 PMU (0x34) on I2C SDA 15 / SCL 14. The panel's corners are
// rounded (about 60 px), so nothing important goes near them.
//
// Build: tools/xp.ps1 build WatchSensor (sketch.yaml has the board settings).

#include <Wire.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <atomic>
#include <Arduino_GFX_Library.h>
#include <XPlusLink.h>
#include <XPlusRadio.h>
#include <MotionSteer.h>
#include "ui_types.h"
#include <MotionSimTest.h>
#include "fonts/FreeSansBold24pt7b.h"
#include "fonts/FreeSansBold18pt7b.h"
#include "fonts/FreeSansBold12pt7b.h"
#include "fonts/FreeSans12pt7b.h"
#include "fonts/FreeSans9pt7b.h"

using namespace xlink;

static const char* FW_VERSION = "1.4.0";

// ---- pins ----
static const int LCD_CS = 12, LCD_SCLK = 11, LCD_D0 = 4, LCD_D1 = 5, LCD_D2 = 6, LCD_D3 = 7, LCD_RST = 8;
static const int W = 410, H = 502;
static const int I2C_SDA = 15, I2C_SCL = 14;
static const int BOOT_BTN = 0;
static const uint8_t IMU_ADDR = 0x6B, TOUCH_ADDR = 0x38, PMU_ADDR = 0x34;

Arduino_DataBus* bus = new Arduino_ESP32QSPI(LCD_CS, LCD_SCLK, LCD_D0, LCD_D1, LCD_D2, LCD_D3);
Arduino_CO5300* panel = new Arduino_CO5300(bus, LCD_RST, 0, W, H, 22, 0, 0, 0);
Arduino_Canvas* gfx = new Arduino_Canvas(W, H, panel);

SensorLink radio;
MotionSteer steer;
Preferences prefs;
SemaphoreHandle_t mtx;  // the I2C bus and `steer` (see the sensor task)

bool imuOk = false, touchOk = false, pmuOk = false, displayOk = false;
volatile bool paused = false;
bool wornMoved = false;   // at start-up, tilted more than 25 deg from the last calibration's rest
float wornDeg = -1;       // ...by this much (-1 = not checked yet)
volatile bool screenPressed = false;  // the screen button is held
bool streaming = false;
uint8_t battery = 255;
bool charging = false;

// ---- colours (RGB565) ----
constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) { return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3); }
static const uint16_t C_BG = rgb(0, 0, 0), C_CARD = rgb(28, 32, 40), C_CARD_DOWN = rgb(60, 70, 88),
                      C_TEXT = rgb(245, 247, 250), C_DIM = rgb(150, 158, 172), C_LINE = rgb(70, 76, 90),
                      C_HELP = rgb(118, 126, 140), C_KEY = rgb(44, 50, 62),
                      C_ACCENT = rgb(47, 211, 255), C_GREEN = rgb(61, 220, 132), C_GREEN_DK = rgb(18, 90, 52),
                      C_AMBER = rgb(255, 176, 32), C_AMBER_DK = rgb(110, 70, 0), C_RED = rgb(255, 77, 94),
                      C_RED_DK = rgb(120, 20, 32), C_BLUE_DK = rgb(16, 60, 120), C_YELLOW = rgb(255, 224, 102);

// ============================== I2C helpers ==============================
bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}
bool i2cRead(uint8_t addr, uint8_t reg, uint8_t* buf, size_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)n) != n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

// ============================== QMI8658 (accelerometer + gyro) ==============================
bool imuBegin() {
  uint8_t id = 0;
  if (!i2cRead(IMU_ADDR, 0x00, &id, 1) || id != 0x05) return false;  // WHO_AM_I
  i2cWrite(IMU_ADDR, 0x60, 0xB0);  // soft reset
  delay(30);
  i2cWrite(IMU_ADDR, 0x02, 0x40);  // CTRL1: address auto-increment, little endian
  i2cWrite(IMU_ADDR, 0x03, 0x15);  // CTRL2: accel +-4 g, ~250 Hz
  i2cWrite(IMU_ADDR, 0x04, 0x55);  // CTRL3: gyro +-512 dps, ~250 Hz
  i2cWrite(IMU_ADDR, 0x06, 0x00);  // CTRL5: no on-chip low-pass (MotionSteer filters)
  i2cWrite(IMU_ADDR, 0x08, 0x03);  // CTRL7: accelerometer and gyro on
  delay(50);
  return true;
}
// accel in g, gyro in degrees/s
bool imuRead(float& ax, float& ay, float& az, float& gx, float& gy, float& gz) {
  uint8_t b[12];
  if (!i2cRead(IMU_ADDR, 0x35, b, 12)) return false;  // AX_L .. GZ_H
  auto v = [&](int i) { return (int16_t)(b[i] | (b[i + 1] << 8)); };
  const float sa = 1.0f / 8192.0f, sg = 1.0f / 64.0f;  // +-4 g, +-512 dps
  ax = v(0) * sa; ay = v(2) * sa; az = v(4) * sa;
  gx = v(6) * sg; gy = v(8) * sg; gz = v(10) * sg;
  return true;
}

// ============================== FT3168 touch ==============================
bool touchRead(int& x, int& y) {
  uint8_t b[5];
  if (!i2cRead(TOUCH_ADDR, 0x02, b, 5)) return false;
  if ((b[0] & 0x0F) == 0) return false;
  x = ((b[1] & 0x0F) << 8) | b[2];
  y = ((b[3] & 0x0F) << 8) | b[4];
  return x < W && y < H;
}

// ============================== AXP2101 (measurements only) ==============================
bool batteryPresent = false;
uint16_t batteryMv = 0;
bool pmuBegin() {
  uint8_t id = 0;
  if (!i2cRead(PMU_ADDR, 0x03, &id, 1) || id != 0x4A) return false;  // chip ID
  // Only measurement switches are touched, never a power rail: battery detection (0x68 bit 0)
  // and the battery voltage ADC (0x30 bit 0).
  uint8_t v;
  if (i2cRead(PMU_ADDR, 0x68, &v, 1)) i2cWrite(PMU_ADDR, 0x68, v | 0x01);
  if (i2cRead(PMU_ADDR, 0x30, &v, 1)) i2cWrite(PMU_ADDR, 0x30, v | 0x01);
  return true;
}
void pmuRead() {
  if (!pmuOk) return;
  uint8_t s1, st, pct, vb[2];
  if (i2cRead(PMU_ADDR, 0x00, &s1, 1)) batteryPresent = s1 & 0x08;
  if (i2cRead(PMU_ADDR, 0x01, &st, 1)) charging = batteryPresent && ((st >> 5) & 0x03) == 0x01;
  if (i2cRead(PMU_ADDR, 0x34, vb, 2)) batteryMv = ((vb[0] & 0x3F) << 8) | vb[1];
  battery = 255;  // unknown
  if (!batteryPresent) return;
  // The AXP2101's fuel gauge read 0% with a full 4.2 V battery (2 Dec 2026), so when it says 0,
  // estimate from the voltage (a rough Li-ion curve; reads high while charging).
  if (i2cRead(PMU_ADDR, 0xA4, &pct, 1) && pct > 0 && pct <= 100) { battery = pct; return; }
  static const uint16_t MV[] = {3300, 3600, 3700, 3800, 3900, 4000, 4100, 4200};
  static const uint8_t PCT[] = {0, 10, 30, 55, 72, 85, 95, 100};
  if (batteryMv <= MV[0]) { battery = 0; return; }
  for (int i = 1; i < 8; i++)
    if (batteryMv <= MV[i]) { battery = PCT[i - 1] + (PCT[i] - PCT[i - 1]) * (batteryMv - MV[i - 1]) / (MV[i] - MV[i - 1]); return; }
  battery = 100;
}

// ============================== settings ==============================
struct Choice { const char* name; float a; float b; };
static const Choice WORN[] = {{"Wrist or arm", 0, 0}, {"Head", 0, 0}, {"Leg or foot", 0, 0}, {"Body (chest)", 0, 0}, {"Held in hand", 0, 0}};
static const Choice DIRS[] = {{"Left / right", 0, 0}, {"4 directions", 1, 0}};
static const Choice STEADY[] = {{"Quick", 2.0f, 1.2f}, {"Balanced", 1.0f, 0.8f}, {"Steady", 0.5f, 0.5f}, {"Very steady", 0.25f, 0.3f}};
static const Choice DEAD[] = {{"Tiny", 0.03f, 0}, {"Small", 0.06f, 0}, {"Medium", 0.10f, 0}, {"Large", 0.15f, 0}, {"Huge", 0.22f, 0}};
static const Choice CURVE[] = {{"Straight", 1.0f, 0}, {"Gentle", 1.5f, 0}, {"Soft", 2.2f, 0}};
static const Choice REACH[] = {{"Small move", 0.5f, 0}, {"Medium move", 0.7f, 0}, {"Big move", 0.9f, 0}};
static const Choice SCRBTN[] = {{"Off", 0, 0}, {"Button 1", 1, 0}, {"Button 2", 2, 0}, {"Button 3", 3, 0}, {"Button 4", 4, 0}};

struct Setting {
  const char* label;
  const char* help;  // one short line under the value
  const Choice* choices;
  uint8_t count;
  const char* key;
  uint8_t def;
  uint8_t idx;
};
enum SetId { S_WORN, S_DIRS, S_STEADY, S_DEAD, S_CURVE, S_REACH, S_SCRBTN, N_SETTINGS };
Setting SETTINGS[N_SETTINGS] = {
  {"Worn on", "sets good starting values", WORN, 5, "worn2", 0, 0},
  {"Directions", "4 = up and down too", DIRS, 2, "dirs", 0, 0},
  {"Steadiness", "less wobble when still", STEADY, 4, "steady2", 1, 1},
  {"Dead zone", "ignored middle area", DEAD, 5, "dead", 2, 2},
  {"Response", "finer near the middle", CURVE, 3, "curve", 1, 1},
  {"Full steering at", "move needed for full", REACH, 3, "reach", 1, 1},
  {"Screen button", "screen sends a button", SCRBTN, 5, "scrbtn", 0, 0},
};
// Starting values for each "Worn on": steadiness, dead zone, full steering at, screen button.
// These are first guesses, to be refined with real use (and OT/physio advice).
static const uint8_t PRESETS[5][4] = {
  {1, 2, 1, 0},  // Wrist or arm: balanced, medium, medium move
  {2, 2, 0, 0},  // Head: steady, medium, small move (head movements are small)
  {1, 3, 1, 0},  // Leg or foot: balanced, large dead zone (legs rest less still)
  {2, 2, 0, 0},  // Body (a lean, strapped to the chest): steady, medium, small move
  {1, 1, 1, 1},  // Held in hand (pointing): balanced, small dead zone, the screen is button 1
};
// Settings pages: 4 rows each; page 2's last row is Pair.
static const int PAGE_ROWS[2][4] = {{S_WORN, S_DIRS, S_STEADY, S_DEAD}, {S_CURVE, S_REACH, S_SCRBTN, -1}};

bool screenButtonOn() { return SETTINGS[S_SCRBTN].idx != 0; }
bool fourWay() { return SETTINGS[S_DIRS].idx == 1; }

void applySettings() {
  steer.set.minCutoffHz = STEADY[SETTINGS[S_STEADY].idx].a;
  steer.set.beta = STEADY[SETTINGS[S_STEADY].idx].b;
  steer.set.dead = DEAD[SETTINGS[S_DEAD].idx].a;
  steer.set.curve = CURVE[SETTINGS[S_CURVE].idx].a;
  steer.set.full = REACH[SETTINGS[S_REACH].idx].a;
  steer.set.fourWay = fourWay();
  // Steadiness also sets the PC mouse's Follow smoothing and steadiness (Low..High)
  static const float FSMOOTH[] = {0.03f, 0.06f, 0.12f, 0.20f}, FSTEADY[] = {1.0f, 2.0f, 3.5f, 6.0f};
  steer.set.followSmoothS = FSMOOTH[SETTINGS[S_STEADY].idx];
  steer.set.followSteadyDps = FSTEADY[SETTINGS[S_STEADY].idx];
}
void loadAll() {
  for (auto& s : SETTINGS) s.idx = min<uint8_t>(prefs.getUChar(s.key, s.def), s.count - 1);
  applySettings();
  MotionCal c;
  if (prefs.getBytes("mcal", &c, sizeof(c)) == sizeof(c) && c.version == 2 && c.valid) steer.cal = c;
  V3 g;
  if (prefs.getBytes("restg", &g, sizeof(g)) == sizeof(g)) steer.setRestGravity(g);
  else wornDeg = -2;  // calibrated before 1.4.0: nothing to compare with
}
void saveSetting(int i) {
  prefs.putUChar(SETTINGS[i].key, SETTINGS[i].idx);
  if (i == S_WORN) {  // a new "worn on" sets its starting values
    const uint8_t* p = PRESETS[SETTINGS[S_WORN].idx];
    const int ids[4] = {S_STEADY, S_DEAD, S_REACH, S_SCRBTN};
    for (int k = 0; k < 4; k++) { SETTINGS[ids[k]].idx = p[k]; prefs.putUChar(SETTINGS[ids[k]].key, p[k]); }
  }
  applySettings();
}
void saveCal() {
  prefs.putBytes("mcal", &steer.cal, sizeof(steer.cal));
  const V3 g = steer.restGravity();
  prefs.putBytes("restg", &g, sizeof(g));
  wornMoved = false;
}

// ============================== drawing helpers ==============================
enum Align : uint8_t { LEFT_A, CENTRE_A, RIGHT_A };
// Draw text with its top edge at `top` (GFX fonts draw from the baseline; this hides that).
void text(const String& s, int x, int top, const GFXfont* f, uint16_t col, Align a = CENTRE_A) {
  gfx->setFont(f);
  gfx->setTextSize(1);
  gfx->setTextColor(col);
  int16_t x1, y1;
  uint16_t w, h;
  gfx->getTextBounds(s.c_str(), 0, 0, &x1, &y1, &w, &h);
  const int cx = a == CENTRE_A ? x - (int)w / 2 - x1 : a == RIGHT_A ? x - (int)w - x1 : x - x1;
  gfx->setCursor(cx, top - y1);
  gfx->print(s);
}
int capHeight(const GFXfont* f) {
  gfx->setFont(f);
  int16_t x1, y1;
  uint16_t w, h;
  gfx->getTextBounds("H", 0, 0, &x1, &y1, &w, &h);
  return h;
}
void textInBox(const String& s, int x, int y, int w, int h, const GFXfont* f, uint16_t col) {
  text(s, x + w / 2, y + (h - capHeight(f)) / 2, f, col, CENTRE_A);
}

// ============================== touch targets ==============================
enum Target : uint8_t {
  T_NONE = 0, T_CAL, T_ZERO, T_PAUSE, T_SETTINGS, T_LOCK, T_SCREENBTN, T_PILL,
  T_ROW_DN0, T_ROW_UP0 = T_ROW_DN0 + 4, T_PAIR = T_ROW_UP0 + 4, T_DONE, T_PREV, T_NEXT, T_CANCEL
};
const Rect R_PILL = {80, 10, W - 160, 62};
const Rect R_CAL = {24, 312, 177, 80}, R_ZERO = {209, 312, 177, 80};
const Rect R_PAUSE = {44, 400, 157, 80}, R_SETTINGS = {209, 400, 157, 80};
const Rect R_LOCK = {44, 312, 322, 168};
const Rect R_SCREENBTN = {30, 300, W - 60, 182};
const int SET_TOP = 70, SET_ROW = 82;
Rect setRow(int i) { return {16, SET_TOP + i * SET_ROW, W - 32, SET_ROW - 8}; }
Rect setDn(int i) { Rect r = setRow(i); return {r.x, r.y, 76, r.h}; }
Rect setUp(int i) { Rect r = setRow(i); return {r.x + r.w - 76, r.y, 76, r.h}; }
const Rect R_PREV = {44, 414, 96, 70}, R_DONE = {148, 414, 114, 70}, R_NEXT = {270, 414, 96, 70};
const Rect R_CANCEL = {105, 410, 200, 74};

// ============================== UI state ==============================
enum Screen : uint8_t { SCR_MAIN, SCR_SETTINGS, SCR_CAL, SCR_CAL_RESULT };
Screen scr = SCR_MAIN;
int setPage = 0;
uint32_t resultUntil = 0;
bool resultOk = false;
String resultText, resultText2;

bool locked = false;
static const uint32_t LOCK_AFTER_MS = 20000, UNLOCK_HOLD_MS = 1000, CONTROLS_FOR_MS = 15000;
uint32_t lastTouchAt = 0;
uint32_t controlsUntil = 0;  // screen-button mode: the controls are showing until then

bool touching = false;
int touchX = 0, touchY = 0;
uint8_t pressTarget = T_NONE;
uint32_t pressAt = 0;
bool pressUsed = false;

bool showControls() { return !screenButtonOn() || (int32_t)(controlsUntil - millis()) > 0; }
bool canLock() { return scr == SCR_MAIN && steer.cal.valid && radio.paired() && !screenButtonOn(); }

void drawTile(const Rect& r, const String& label, uint16_t bg, uint8_t target, const GFXfont* f = &FreeSansBold12pt7b) {
  const bool down = touching && pressTarget == target && r.in(touchX, touchY);
  gfx->fillRoundRect(r.x, r.y, r.w, r.h, 18, down ? C_CARD_DOWN : bg);
  textInBox(label, r.x, r.y, r.w, r.h, f, C_TEXT);
}

void drawStatus() {
  uint16_t bg, dot;
  String s;
  if (!radio.radioOk()) { bg = C_RED_DK; dot = C_RED; s = "Radio failed"; }
  else if (radio.pairing()) { bg = C_BLUE_DK; dot = C_ACCENT; s = "Pairing..."; }
  else if (!radio.paired()) { bg = C_AMBER_DK; dot = C_AMBER; s = "Not paired"; }
  else if (radio.linkOk()) { bg = C_GREEN_DK; dot = C_GREEN; s = "Connected"; }
  else { bg = C_AMBER_DK; dot = C_AMBER; s = "No receiver"; }
  const bool down = touching && pressTarget == T_PILL;
  gfx->fillRoundRect(80, 18, W - 160, 46, 23, down ? C_CARD_DOWN : bg);
  gfx->fillCircle(108, 41, 8, dot);
  text(s, W / 2 + 12, 30, &FreeSansBold12pt7b, C_TEXT);
  String b = battery <= 100 ? "Battery " + String(battery) + "%" + (charging ? "  charging" : "") : String("");
  if (paused) b = "Paused" + (b.length() ? "  -  " + b : "");
  if (wornMoved && !paused) { text("Worn differently: Calibrate?", W / 2, 74, &FreeSans9pt7b, C_AMBER); return; }
  text(b, W / 2, 74, &FreeSans9pt7b, paused ? C_RED : C_DIM);
}

void drawSteerBar(int y, float out, float raw) {
  const int bx = 24, bw = W - 48, bh = 64, cx = bx + bw / 2;
  gfx->fillRoundRect(bx, y, bw, bh, 16, C_CARD);
  const int dz = (int)(steer.set.dead * (bw / 2 - 8));
  gfx->fillRect(cx - dz, y + 8, dz * 2, bh - 16, rgb(40, 46, 58));
  const int px = cx + (int)lroundf(out * (bw / 2 - 8));
  const uint16_t col = fabsf(out) >= 0.99f ? C_YELLOW : C_ACCENT;
  if (px > cx) gfx->fillRoundRect(cx, y + 8, px - cx, bh - 16, 8, col);
  else if (px < cx) gfx->fillRoundRect(px, y + 8, cx - px, bh - 16, 8, col);
  gfx->fillRect(cx - 2, y - 6, 4, bh + 12, C_TEXT);
  const float r = max(-1.0f, min(1.0f, raw / steer.set.full));
  const int mx = cx + (int)lroundf(r * (bw / 2 - 8));
  gfx->fillTriangle(mx, y + bh + 6, mx - 9, y + bh + 20, mx + 9, y + bh + 20, C_DIM);
}

void drawPad(int cy, float x, float y) {  // 4 directions: a square with a dot
  const int s = 190, x0 = W / 2 - s / 2, y0 = cy - s / 2;
  gfx->fillRoundRect(x0, y0, s, s, 20, C_CARD);
  const int dz = (int)(steer.set.dead * (s / 2 - 12));
  gfx->fillRect(W / 2 - dz, cy - dz, dz * 2, dz * 2, rgb(40, 46, 58));
  gfx->drawFastHLine(x0 + 10, cy, s - 20, C_LINE);
  gfx->drawFastVLine(W / 2, y0 + 10, s - 20, C_LINE);
  const int px = W / 2 + (int)lroundf(x * (s / 2 - 16)), py = cy + (int)lroundf(y * (s / 2 - 16));
  gfx->fillCircle(px, py, 16, (fabsf(x) > 0.99f || fabsf(y) > 0.99f) ? C_YELLOW : C_ACCENT);
}

String dirText(float x, float y) {
  auto part = [](float v, const char* neg, const char* pos) { return String(v < 0 ? neg : pos) + " " + String((int)lroundf(fabsf(v) * 100)) + "%"; };
  if (x == 0 && y == 0) return "Centre";
  if (y == 0) return part(x, "Left", "Right");
  if (x == 0) return part(y, "Up", "Down");
  return part(x, "L", "R") + "  " + part(y, "U", "D");
}

void drawMain() {
  drawStatus();
  if (!steer.cal.valid) {
    text("Not calibrated", W / 2, 130, &FreeSansBold18pt7b, C_AMBER);
    text("Tap Calibrate to start", W / 2, 186, &FreeSans12pt7b, C_TEXT);
  } else if (paused) {
    gfx->fillRoundRect(24, 104, W - 48, 160, 24, C_RED_DK);
    text("PAUSED", W / 2, 144, &FreeSansBold24pt7b, C_TEXT);
    text("stick held in the middle", W / 2, 208, &FreeSans12pt7b, C_TEXT);
  } else if (fourWay() && steer.cal.fourWay) {
    const float x = steer.outX(), y = steer.outY();
    drawPad(198, x, y);
  } else {
    const float out = steer.outX();
    text(dirText(out, 0), W / 2, 108, &FreeSansBold24pt7b, out == 0 ? C_TEXT : C_ACCENT);
    drawSteerBar(166, out, steer.rawX());
    text("range  L " + String((int)steer.rangeDeg(MotionSteer::LEFT)) + "    R " + String((int)steer.rangeDeg(MotionSteer::RIGHT)) + " deg",
         W / 2, 264, &FreeSans9pt7b, C_DIM);
  }
  if (!showControls()) {  // screen-button mode
    const bool down = screenPressed;
    gfx->fillRoundRect(R_SCREENBTN.x, R_SCREENBTN.y, R_SCREENBTN.w, R_SCREENBTN.h, 30, down ? C_ACCENT : C_CARD);
    gfx->drawRoundRect(R_SCREENBTN.x, R_SCREENBTN.y, R_SCREENBTN.w, R_SCREENBTN.h, 30, C_ACCENT);
    textInBox(down ? "PRESSED" : "PRESS", R_SCREENBTN.x, R_SCREENBTN.y, R_SCREENBTN.w, R_SCREENBTN.h - 30, &FreeSansBold24pt7b, down ? C_BG : C_TEXT);
    text(String(SCRBTN[SETTINGS[S_SCRBTN].idx].name) + "  -  tap the top for controls", W / 2, R_SCREENBTN.y + R_SCREENBTN.h - 40,
         &FreeSans9pt7b, down ? C_BG : C_DIM);
    return;
  }
  if (locked) {
    const bool holding = touching && pressTarget == T_LOCK;
    gfx->fillRoundRect(R_LOCK.x, R_LOCK.y, R_LOCK.w, R_LOCK.h, 22, C_CARD);
    if (holding) {
      const float f = min(1.0f, (millis() - pressAt) / (float)UNLOCK_HOLD_MS);
      gfx->fillRoundRect(R_LOCK.x, R_LOCK.y, (int)(R_LOCK.w * f), R_LOCK.h, 22, C_CARD_DOWN);
    }
    const int lx = W / 2, ly = R_LOCK.y + 34;
    gfx->fillRoundRect(lx - 22, ly + 16, 44, 34, 6, C_DIM);
    for (int r = 13; r <= 15; r++) gfx->drawCircle(lx, ly + 16, r, C_DIM);
    gfx->fillRect(lx - 16, ly + 16, 32, 2, C_CARD);
    text(holding ? "Keep holding..." : "Hold to unlock", W / 2, R_LOCK.y + 104, &FreeSansBold12pt7b, C_TEXT);
    return;
  }
  drawTile(R_CAL, "Calibrate", C_CARD, T_CAL);
  drawTile(R_ZERO, "Centre", C_CARD, T_ZERO);
  drawTile(R_PAUSE, paused ? "Go" : "Pause", paused ? C_GREEN_DK : C_RED_DK, T_PAUSE);
  drawTile(R_SETTINGS, "Settings", C_CARD, T_SETTINGS);
}

void drawSettings() {
  text(setPage == 0 ? "Settings  1 / 2" : "Settings  2 / 2", W / 2, 22, &FreeSansBold12pt7b, C_TEXT);
  for (int row = 0; row < 4; row++) {
    const int id = PAGE_ROWS[setPage][row];
    const Rect r = setRow(row);
    if (id < 0) {  // Pair
      drawTile(r, radio.pairing() ? "Pairing..." : (radio.paired() ? "Pair again" : "Pair"), radio.pairing() ? C_BLUE_DK : C_CARD, T_PAIR);
      continue;
    }
    const Setting& s = SETTINGS[id];
    const Rect dn = setDn(row), up = setUp(row);
    gfx->fillRoundRect(r.x, r.y, r.w, r.h, 16, C_CARD);
    const bool dnOn = s.idx > 0, upOn = s.idx < s.count - 1;
    const bool dnDown = touching && pressTarget == T_ROW_DN0 + row, upDown = touching && pressTarget == T_ROW_UP0 + row;
    gfx->fillRoundRect(dn.x + 6, dn.y + 6, dn.w - 12, dn.h - 12, 12, dnDown ? C_CARD_DOWN : C_KEY);
    gfx->fillRoundRect(up.x + 6, up.y + 6, up.w - 12, up.h - 12, 12, upDown ? C_CARD_DOWN : C_KEY);
    const uint16_t dc = dnOn ? C_TEXT : C_LINE, uc = upOn ? C_TEXT : C_LINE;
    gfx->fillRect(dn.x + dn.w / 2 - 14, dn.y + dn.h / 2 - 3, 28, 6, dc);
    gfx->fillRect(up.x + up.w / 2 - 14, up.y + up.h / 2 - 3, 28, 6, uc);
    gfx->fillRect(up.x + up.w / 2 - 3, up.y + up.h / 2 - 14, 6, 28, uc);
    text(s.label, W / 2, r.y + 8, &FreeSans9pt7b, C_DIM);
    text(s.choices[s.idx].name, W / 2, r.y + 30, &FreeSansBold12pt7b, C_TEXT);
    text(s.help, W / 2, r.y + 56, &FreeSans9pt7b, C_HELP);
  }
  drawTile(R_PREV, "<", setPage > 0 ? C_CARD : C_BG, T_PREV, &FreeSansBold18pt7b);
  drawTile(R_DONE, "Done", C_GREEN_DK, T_DONE);
  drawTile(R_NEXT, ">", setPage < 1 ? C_CARD : C_BG, T_NEXT, &FreeSansBold18pt7b);
}

void drawCal() {
  const auto st = steer.step();
  const int steps = fourWay() ? 5 : 3;
  const int stepNo = st == MotionSteer::REST ? 0 : st == MotionSteer::LEFT ? 1 : st == MotionSteer::RIGHT ? 2 : st == MotionSteer::UP ? 3 : 4;
  text("Calibrate", W / 2, 24, &FreeSansBold12pt7b, C_DIM);
  for (int i = 0; i < steps; i++)
    gfx->fillCircle(W / 2 - (steps - 1) * 15 + i * 30, 66, i == stepNo ? 8 : 5, i == stepNo ? C_ACCENT : C_LINE);
  static const char* TITLES[] = {"Keep still", "Move LEFT", "Move RIGHT", "Move UP", "Move DOWN"};
  text(TITLES[stepNo], W / 2, 104, &FreeSansBold24pt7b, stepNo == 0 ? C_TEXT : C_ACCENT);
  if (steer.waitingForMiddle()) text("back to the middle first", W / 2, 166, &FreeSans12pt7b, C_AMBER);
  else text(stepNo == 0 ? "sit comfortably" : "as far as is comfortable, then back", W / 2, 166, &FreeSans12pt7b, C_TEXT);
  gfx->fillRoundRect(40, 210, W - 80, 14, 7, C_CARD);
  gfx->fillRoundRect(40, 210, (int)((W - 80) * steer.stepProgress()), 14, 7, C_ACCENT);
  if (stepNo > 0) {
    const float now = min(60.0f, steer.sideNowDeg()), best = min(60.0f, steer.sideMaxDeg());
    const int bx = 40, bw = W - 80, by = 270;
    gfx->fillRoundRect(bx, by, bw, 40, 12, C_CARD);
    gfx->fillRoundRect(bx, by, (int)(bw * now / 60), 40, 12, C_ACCENT);
    gfx->fillRect(bx + (int)(bw * best / 60) - 2, by - 6, 4, 52, C_YELLOW);
    text("furthest " + String((int)best) + " deg", W / 2, 324, &FreeSans12pt7b, C_YELLOW);
  }
  drawTile(R_CANCEL, "Cancel", C_CARD, T_CANCEL);
}

void drawResult() {
  const uint16_t c = resultOk ? C_GREEN : C_AMBER;
  gfx->fillCircle(W / 2, 170, 56, resultOk ? C_GREEN_DK : C_AMBER_DK);
  if (resultOk) {
    for (int t = -4; t <= 4; t++) {
      gfx->drawLine(W / 2 - 26, 172 + t, W / 2 - 8, 190 + t, c);
      gfx->drawLine(W / 2 - 8, 190 + t, W / 2 + 28, 150 + t, c);
    }
  } else {
    gfx->fillRect(W / 2 - 4, 136, 8, 44, c);
    gfx->fillRect(W / 2 - 4, 190, 8, 9, c);
  }
  text(resultOk ? "Calibrated" : "Not changed", W / 2, 250, &FreeSansBold18pt7b, C_TEXT);
  text(resultText, W / 2, 300, &FreeSans12pt7b, C_DIM);
  if (resultText2.length()) text(resultText2, W / 2, 334, &FreeSans12pt7b, C_DIM);
}

// Called from loop with the lock held; lets go while the frame is sent to the panel.
void drawScreen() {
  static uint32_t last = 0;
  if (!displayOk || millis() - last < 50) return;  // 20 fps
  last = millis();
  gfx->fillScreen(C_BG);
  switch (scr) {
    case SCR_MAIN: drawMain(); break;
    case SCR_SETTINGS: drawSettings(); break;
    case SCR_CAL: drawCal(); break;
    case SCR_CAL_RESULT: drawResult(); break;
  }
  xSemaphoreGive(mtx);
  gfx->flush();
  xSemaphoreTake(mtx, portMAX_DELAY);
}

void handleBrightness() {
  static int lastLevel = -1;
  const int level = millis() - lastTouchAt < 60000 ? 170 : 40;
  if (level != lastLevel && displayOk) { panel->setBrightness(level); lastLevel = level; }
}

// ============================== actions ==============================
void startCal() { steer.startCal(fourWay()); scr = SCR_CAL; locked = false; }
void doAction(uint8_t t) {
  if (t >= T_ROW_DN0 && t < T_ROW_DN0 + 4) {
    const int id = PAGE_ROWS[setPage][t - T_ROW_DN0];
    if (id >= 0 && SETTINGS[id].idx > 0) { SETTINGS[id].idx--; saveSetting(id); }
    return;
  }
  if (t >= T_ROW_UP0 && t < T_ROW_UP0 + 4) {
    const int id = PAGE_ROWS[setPage][t - T_ROW_UP0];
    if (id >= 0 && SETTINGS[id].idx < SETTINGS[id].count - 1) { SETTINGS[id].idx++; saveSetting(id); }
    return;
  }
  switch (t) {
    case T_CAL: startCal(); break;
    case T_ZERO: steer.centre(); wornMoved = false; break;
    case T_PAUSE: paused = !paused; break;
    case T_SETTINGS: scr = SCR_SETTINGS; setPage = 0; break;
    case T_PAIR: radio.startPairing(); break;
    case T_DONE: scr = SCR_MAIN; controlsUntil = 0; break;
    case T_PREV: if (setPage > 0) setPage--; break;
    case T_NEXT: if (setPage < 1) setPage++; break;
    case T_CANCEL: steer.cancelCal(); scr = SCR_MAIN; break;
    case T_PILL: controlsUntil = showControls() && screenButtonOn() ? 0 : millis() + CONTROLS_FOR_MS; break;
  }
}

uint8_t targetAt(int x, int y) {
  if (scr == SCR_MAIN) {
    if (screenButtonOn() && R_PILL.in(x, y)) return T_PILL;
    if (!showControls()) return R_SCREENBTN.in(x, y) ? T_SCREENBTN : T_NONE;
    if (locked) return R_LOCK.in(x, y) ? T_LOCK : T_NONE;
    if (R_CAL.in(x, y)) return T_CAL;
    if (R_ZERO.in(x, y)) return T_ZERO;
    if (R_PAUSE.in(x, y)) return T_PAUSE;
    if (R_SETTINGS.in(x, y)) return T_SETTINGS;
  } else if (scr == SCR_SETTINGS) {
    for (int i = 0; i < 4; i++) {
      if (PAGE_ROWS[setPage][i] < 0) { if (setRow(i).in(x, y)) return T_PAIR; continue; }
      if (setDn(i).in(x, y)) return T_ROW_DN0 + i;
      if (setUp(i).in(x, y)) return T_ROW_UP0 + i;
    }
    if (R_PREV.in(x, y)) return T_PREV;
    if (R_DONE.in(x, y)) return T_DONE;
    if (R_NEXT.in(x, y)) return T_NEXT;
  } else if (scr == SCR_CAL) {
    if (R_CANCEL.in(x, y)) return T_CANCEL;
  }
  return T_NONE;
}

// Taps act when the finger lifts, if it's still on the same thing. The lock needs a hold.
// The screen button is held for as long as the finger is on it.
void handleTouch() {
  int x, y;
  const bool now = touchRead(x, y);
  if (now) { touchX = x; touchY = y; lastTouchAt = millis(); }
  if (now && !touching) {
    pressTarget = targetAt(x, y);
    pressAt = millis();
    pressUsed = false;
  }
  screenPressed = now && pressTarget == T_SCREENBTN && !paused;
  if (now && pressTarget == T_LOCK && !pressUsed && millis() - pressAt >= UNLOCK_HOLD_MS) { locked = false; pressUsed = true; }
  if (!now && touching) {
    if (!pressUsed && pressTarget != T_LOCK && pressTarget != T_SCREENBTN && pressTarget != T_NONE &&
        targetAt(touchX, touchY) == pressTarget) doAction(pressTarget);
    pressTarget = T_NONE;
  }
  touching = now;
  if (!locked && canLock() && !touching && millis() - lastTouchAt >= LOCK_AFTER_MS) locked = true;
  if (!canLock()) locked = false;
}

void handleBootButton() {
  static uint32_t downAt = 0;
  static bool down = false;
  const bool pressed = digitalRead(BOOT_BTN) == LOW;
  if (pressed && !down) { down = true; downAt = millis(); }
  if (!pressed && down) {
    down = false;
    const uint32_t held = millis() - downAt;
    if (held >= 6000) radio.startPairing();
    else if (held >= 2000) startCal();
    else if (held >= 30) paused = !paused;
  }
}

// ============================== the sensor task ==============================
// The motion sensor and the radio run in their own task every 4 ms (250 Hz) on core 0, so the
// display (a full-screen flush takes tens of ms) never slows the steering. Before this they ran
// in loop() and only managed about 13 updates a second (measured 2 Dec 2026).
struct Lock {
  Lock() { xSemaphoreTake(mtx, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(mtx); }
};
volatile float streamRawX = 0, streamOutX = 0, streamOutY = 0;
std::atomic<uint32_t> sensorLoops{0};

void sensorTask(void*) {
  esp_task_wdt_add(NULL);
  TickType_t wake = xTaskGetTickCount();
  uint32_t lastUs = micros();
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(4));
    esp_task_wdt_reset();
    const uint32_t nowUs = micros();
    const float dt = (nowUs - lastUs) / 1e6f;
    lastUs = nowUs;
    GamePacket p = centred();
    {
      Lock l;
      float ax, ay, az, gx, gy, gz;
      if (imuOk && imuRead(ax, ay, az, gx, gy, gz)) steer.feed(gx, gy, gz, ax, ay, az, dt);
      if (steer.cal.valid && !paused && !steer.calibrating()) {
        p.lx = clampAxis(steer.outX());
        if (fourWay()) p.ly = clampAxis(steer.outY());
      }
      streamRawX = steer.rawX();
      streamOutX = steer.outX();
      streamOutY = steer.outY();
    }
    if (screenPressed && screenButtonOn()) p.buttons |= 1u << (SETTINGS[S_SCRBTN].idx - 1);
    // Follow-style pointer movement for a receiver in PC mouse mode, every 10 ms while moving.
    // A whole learnt movement (rest to its extent) = 950 pixels, left/right and up/down alike, at
    // the receiver's 100%: left to right crosses a 1920 px screen. (Up/down was 540, sized to the
    // screen's height, but then the same movement did about half as much up/down: hard to use,
    // 3 Dec 2026. The receiver has its own up/down speed.)
    {
      static float ax = 0, ay = 0;
      static uint32_t lastM = 0;
      float fx, fy;
      { Lock l; steer.takeFollow(fx, fy); }
      if (steer.cal.valid && !paused && !steer.calibrating()) { ax += fx * 950; ay += fy * 950; }
      else { ax = 0; ay = 0; }
      if (millis() - lastM >= 10) {
        lastM = millis();
        const int dx = (int)ax, dy = (int)ay;
        if (dx || dy) { radio.sendMouse(dx, dy, (uint8_t)p.buttons); ax -= dx; ay -= dy; }
      }
    }
    uint8_t flags = 0;
    if (paused) flags |= ST_PAUSED;
    if (steer.cal.valid) flags |= ST_CALIBRATED;
    if (charging) flags |= ST_CHARGING;
    radio.update(p, battery, flags);
    sensorLoops.fetch_add(1);
  }
}

// ============================== serial ==============================
uint32_t sensorHz = 0;

void handleSerial() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd == "INFO") {
    Serial.printf("@INFO {\"sensor\":\"watch\",\"fw\":\"%s\",\"mac\":\"%s\",\"peer\":\"%s\",\"paired\":%s,\"pairing\":%s,"
                  "\"link\":%s,\"radio\":%s,\"imu\":%s,\"touch\":%s,\"pmu\":%s,\"display\":%s,\"battery\":%d,"
                  "\"charging\":%s,\"calibrated\":%s,\"fourWayCal\":%s,\"paused\":%s,\"locked\":%s,\"x\":%.3f,\"y\":%.3f,"
                  "\"rawX\":%.3f,\"rangeL\":%.1f,\"rangeR\":%.1f,\"rangeU\":%.1f,\"rangeD\":%.1f,\"worn\":\"%s\",\"dirs\":\"%s\",\"steady\":\"%s\","
                  "\"dead\":%.2f,\"curve\":%.1f,\"full\":%.2f,\"screenButton\":\"%s\",\"sensorHz\":%lu,\"rate\":%.1f,\"wornDeg\":%.1f,\"wornMoved\":%s}\n",
                  FW_VERSION, ownMac().c_str(), radio.peerText().c_str(), radio.paired() ? "true" : "false",
                  radio.pairing() ? "true" : "false", radio.linkOk() ? "true" : "false",
                  radio.radioOk() ? "true" : "false", imuOk ? "true" : "false", touchOk ? "true" : "false",
                  pmuOk ? "true" : "false", displayOk ? "true" : "false", battery <= 100 ? battery : -1,
                  charging ? "true" : "false", steer.cal.valid ? "true" : "false", steer.cal.fourWay ? "true" : "false",
                  paused ? "true" : "false", locked ? "true" : "false", steer.outX(), steer.outY(), steer.rawX(),
                  steer.rangeDeg(MotionSteer::LEFT), steer.rangeDeg(MotionSteer::RIGHT), steer.rangeDeg(MotionSteer::UP),
                  steer.rangeDeg(MotionSteer::DOWN), WORN[SETTINGS[S_WORN].idx].name,
                  DIRS[SETTINGS[S_DIRS].idx].name, STEADY[SETTINGS[S_STEADY].idx].name, steer.set.dead, steer.set.curve,
                  steer.set.full, SCRBTN[SETTINGS[S_SCRBTN].idx].name, (unsigned long)sensorHz, steer.rateDps(), wornDeg, wornMoved ? "true" : "false");
  } else if (cmd == "PMU") {
    uint8_t r[8] = {0x00, 0x01, 0x18, 0x30, 0x34, 0x35, 0xA2, 0xA4}, v;
    Serial.print("@PMU");
    for (uint8_t a : r) Serial.printf(" %02X=%s", a, i2cRead(PMU_ADDR, a, &v, 1) ? String(v, HEX).c_str() : "--");
    Serial.printf(" present=%d mV=%u pct=%d\n", batteryPresent, batteryMv, battery);
  } else if (cmd == "IMU") {
    float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
    const bool ok = imuRead(ax, ay, az, gx, gy, gz);
    Serial.printf("@IMU ok=%d a=%.3f %.3f %.3f |a|=%.3f g=%.2f %.2f %.2f dps\n", ok, ax, ay, az,
                  sqrtf(ax * ax + ay * ay + az * az), gx, gy, gz);
  } else if (cmd == "SIMTEST") { simtest::run(); }
  else if (cmd == "CAL") { startCal(); Serial.println("@OK"); }
  else if (cmd == "ZERO") { steer.centre(); Serial.println("@OK"); }
  else if (cmd == "PAIR") { radio.startPairing(); Serial.println("@OK"); }
  else if (cmd == "FORGET") { radio.forget(); Serial.println("@OK"); }
  else if (cmd.startsWith("PAUSE ")) { paused = cmd.endsWith("1"); Serial.println("@OK"); }
  else if (cmd.startsWith("STREAM ")) { streaming = cmd.endsWith("1"); Serial.println("@OK"); }
}

// ============================== setup / loop ==============================
void setupWatchdog() {
  esp_task_wdt_config_t c = {};
  c.timeout_ms = 3000;
  c.idle_core_mask = 0;
  c.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&c) != ESP_OK) esp_task_wdt_init(&c);
  esp_task_wdt_add(NULL);
}

void setup() {
  Serial.begin(115200);
  pinMode(BOOT_BTN, INPUT_PULLUP);
  Wire.begin(I2C_SDA, I2C_SCL, 400000);

  displayOk = gfx->begin();
  if (displayOk) {
    panel->setBrightness(170);
    gfx->fillScreen(C_BG);
    text("XPlus", W / 2, 200, &FreeSansBold24pt7b, C_ACCENT);
    text("steering sensor", W / 2, 260, &FreeSans12pt7b, C_DIM);
    gfx->flush();
  }
  imuOk = imuBegin();
  touchOk = true;  // the FT3168 sleeps until touched, so it may not answer now; reads just fail quietly
  pmuOk = pmuBegin();
  pmuRead();

  prefs.begin("watch", false);
  loadAll();
  radio.begin(KIND_WATCH, "Watch");
  lastTouchAt = millis();
  setupWatchdog();
  mtx = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(sensorTask, "sensor", 8192, nullptr, 5, nullptr, 0);
}

void loop() {
  esp_task_wdt_reset();
  Lock l;  // the UI holds the lock except while a frame is sent and between frames

  if (scr == SCR_CAL && (steer.step() == MotionSteer::DONE || steer.step() == MotionSteer::FAILED)) {
    resultOk = steer.step() == MotionSteer::DONE;
    resultText2 = "";
    if (resultOk) {
      saveCal();
      resultText = "Left " + String((int)steer.rangeDeg(MotionSteer::LEFT)) + "   Right " + String((int)steer.rangeDeg(MotionSteer::RIGHT)) + " deg";
      if (steer.cal.fourWay) resultText2 = "Up " + String((int)steer.rangeDeg(MotionSteer::UP)) + "   Down " + String((int)steer.rangeDeg(MotionSteer::DOWN)) + " deg";
      else if (fourWay()) resultText2 = "no up/down seen: left/right only";
    } else {
      resultText = "No movement seen";
    }
    steer.ackDone();
    scr = SCR_CAL_RESULT;
    resultUntil = millis() + 2800;
  }
  if (scr == SCR_CAL_RESULT && (int32_t)(millis() - resultUntil) >= 0) { scr = SCR_MAIN; lastTouchAt = millis(); }

  // Worn as at the last calibration? Checked once, when it's first still for 1 s after start-up.
  static uint32_t stillSince = 0;
  if (wornDeg == -1 && steer.cal.valid && millis() > 2000) {
    if (!steer.still()) stillSince = 0;
    else if (!stillSince) stillSince = millis();
    else if (millis() - stillSince > 1000) {
      wornDeg = MotionSteer::angleDeg(steer.gravity(), steer.restGravity());
      wornMoved = wornDeg > 25;
    }
  }

  static uint32_t lastRateAt = 0, lastLoops = 0;
  if (millis() - lastRateAt >= 1000) { const uint32_t n = sensorLoops.load(); sensorHz = n - lastLoops; lastLoops = n; lastRateAt = millis(); }
  static uint32_t lastPmu = 0;
  if (millis() - lastPmu > 5000) { lastPmu = millis(); pmuRead(); }
  static uint32_t lastStream = 0;
  if (streaming && millis() - lastStream >= 20) {
    lastStream = millis();
    Serial.printf("@V %lu %.3f %.3f %.3f\n", (unsigned long)millis(), streamRawX, streamOutX, streamOutY);
  }

  handleTouch();
  handleBootButton();
  handleSerial();
  handleBrightness();
  drawScreen();
  xSemaphoreGive(mtx);  // let the sensor task in between frames
  delay(5);
  xSemaphoreTake(mtx, portMAX_DELAY);  // (Lock's destructor gives it back)
}
