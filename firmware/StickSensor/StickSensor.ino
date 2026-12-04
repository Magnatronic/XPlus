// StickSensor - the M5Stack StickS3 as an XPlus steering sensor, like the watch (WatchSensor):
// the same steering (MotionSteer: calibrate any movement, Centre, Steadiness, Dead zone, Response,
// Full steering at), the same radio (XPlusLink) and the same worn-position check. Light enough for a
// headband or a strap.
//
// The screen dims after a minute without a button press.
// Buttons (no touch screen):
//   A (front)  press = pause / go, hold 2 s = calibrate. If Front button is set to a gamepad button,
//              A is that button instead (calibrate from Settings).
//   B (side)   press = Centre, hold 1 s = Settings.
//   Settings   A = change, B = next, hold B = done. The rows include Calibrate and Pair.
// Grove port (plug in before switching on; checked at start-up):
//   Unit Joystick2 (I2C 0x63)  "Steer with: Joystick" steers with the stick (dead zone, Response and
//                               Full steering at apply); its button is a gamepad button (Unit button).
//                               In PC mouse Follow style the stick moves the pointer like a joystick.
//                               Its light shows the state.
//   Unit Key (G10 key, G9 LED)  a gamepad button (Unit button): boost in a game, click in PC mouse.
//                               Its light shows the state.
//   Unit ToF4M (VL53L1X, I2C 0x29)  "Steer with: Distance" steers by how far away something is, e.g.
//                               a knee moving side to side, the sensor fixed beside it. Calibrate:
//                               keep still (the middle), move left and hold, move right and hold.
//                               Steadiness smooths it; dead zone, Response and Full steering at apply.
//   With the Joystick2 or the ToF4M, a Key can't share Grove (through a hub its key and light pins are
//   the I2C wires). Wire it to the Hat header: GND pin 1, 5V pin 15, key G5 (pin 2), light G6 (pin 6).
// Camera bridge (web/head.html): plugged into the device running the head-tracking page, the stick
//   steers with what the page sends ("CAM <x>", x -1..1, about 30 a second) instead of its own movement,
//   like any other sensor to the receiver. Steering centres if nothing arrives for 0.4 s (page closed,
//   cable out, tab stalled). B tells the page to recentre (it prints @CENTRE). "CAM OFF" or a restart
//   goes back to normal steering.
// Serial (115200): INFO (JSON), CAL, ZERO, PAIR, FORGET, PAUSE 1|0, STREAM 1|0, IMU, JOY, TOF, SIMTEST,
//   CAM <x> | CAM OFF
//
// Build: tools/xp.ps1 build StickSensor (sketch.yaml has the board settings).

#include <M5Unified.h>
#include <Wire.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <atomic>
#include <VL53L1X.h>
#include <XPlusLink.h>
#include <XPlusRadio.h>
#include <MotionSteer.h>
#include <MotionSimTest.h>

using namespace xlink;

static const char* FW_VERSION = "1.2.0";

SensorLink radio;
MotionSteer steer;
Preferences prefs;
M5Canvas canvas(&M5.Display);
SemaphoreHandle_t mtx;  // the internal I2C bus, the Grove bus and `steer`
struct Lock {
  Lock() { xSemaphoreTake(mtx, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(mtx); }
};

bool imuOk = false, canvasOk = false;
volatile bool paused = false;
bool wornMoved = false;   // at start-up, tilted more than 25 deg from the last calibration's rest
float wornDeg = -1;       // ...by this much (-1 = not checked yet, -2 = nothing to compare with)
bool streaming = false;
uint8_t battery = 255;
bool charging = false;

// ---- colours (RGB565) ----
static const uint16_t C_BG = 0x0000, C_CARD = 0x18E3, C_TEXT = 0xFFFF, C_DIM = 0x94B2, C_LINE = 0x4228,
                      C_ACCENT = 0x2E9F, C_GREEN = 0x3EF0, C_GREEN_DK = 0x12C6, C_AMBER = 0xFD84, C_AMBER_DK = 0x6A20,
                      C_RED = 0xFA6B, C_RED_DK = 0x7884, C_BLUE_DK = 0x11EF;

// ============================== Grove: Unit Joystick2, Unit ToF4M or Unit Key ==============================
static const uint8_t JOY_ADDR = 0x63;
static const int PIN_KEY = 10, PIN_LED = 9;  // Unit Key: key on G10, its SK6812 light on G9
static const int HAT_KEY = 5, HAT_LED = 6;  // with a Joystick2 on Grove: a Unit Key wired to the Hat header (pins 2 and 6)
enum Grove : uint8_t { GROVE_KEY, GROVE_JOY, GROVE_TOF };  // nothing plugged in looks like a Key that's never pressed
Grove grove = GROVE_KEY;
uint8_t joyIdleBtn = 0;              // the Joystick2's button register when not pressed (read at start-up)
volatile bool unitPressed = false;   // the Key, or the Joystick2's button
volatile float joyX = 0, joyY = 0;   // -1..1 after centring and range
float joyCx = 32768, joyCy = 32768;  // centre (raw 16-bit)
float joyL = 20000, joyR = 20000, joyU = 20000, joyD = 20000;  // range each way (grows as it's pushed further)
volatile uint16_t joyRawX = 0, joyRawY = 0;
bool joyCentreNext = false;

// Unit ToF4M: distance in mm, smoothed; the calibration maps it to -1..1.
static const uint8_t TOF_ADDR = 0x29;
VL53L1X tof;
volatile uint16_t tofRaw = 0;          // the last reading, mm
volatile uint8_t tofStatus = 255;      // its range status (0 = valid)
volatile float tofMm = 0;              // smoothed, valid readings only
volatile uint32_t tofSeenAt = 0;       // millis() of the last valid reading
float tofSmoothS = 0.08f;              // smoothing time, from Steadiness
struct TofCal { uint8_t version, valid; float mid, left, right; };  // mm
TofCal tofCal = {1, 0, 0, 0, 0};
bool tofFresh() { return tofSeenAt && millis() - tofSeenAt < 500; }
// -1 (left) .. 1 (right); 0 when nothing's seen, so a lost target stops steering.
float tofX() {
  if (!tofCal.valid || !tofFresh()) return 0;
  const float off = tofMm - tofCal.mid, l = tofCal.left - tofCal.mid, r = tofCal.right - tofCal.mid;
  const float x = off * l > 0 ? -off / l : off * r > 0 ? off / r : 0;
  return constrain(x, -1.0f, 1.0f);
}
void tofRead() {
  static uint8_t n = 0;
  if (++n % 4) return;  // ~60 Hz; it measures every 20 ms
  if (!tof.dataReady()) return;
  const uint16_t mm = tof.read(false);
  tofRaw = mm;
  tofStatus = tof.ranging_data.range_status;
  if (tofStatus != VL53L1X::RangeValid) return;
  const uint32_t now = millis();
  const float dt = (now - tofSeenAt) / 1000.0f;
  tofMm = !tofSeenAt || dt > 0.5f ? mm : tofMm + (mm - tofMm) * dt / (tofSmoothS + dt);
  tofSeenAt = now ? now : 1;
}

bool joyRead(uint8_t reg, uint8_t* b, size_t n) {
  Wire.beginTransmission(JOY_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(JOY_ADDR, (uint8_t)n) != n) return false;
  for (size_t i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}
void joyLight(uint8_t r, uint8_t g, uint8_t b) {
  Wire.beginTransmission(JOY_ADDR);
  Wire.write(0x30);
  Wire.write(b); Wire.write(g); Wire.write(r); Wire.write(0);  // 0x00RRGGBB, little endian
  Wire.endTransmission();
}
void groveBegin() {
  const int sda = M5.getPin(m5::pin_name_t::port_a_sda), scl = M5.getPin(m5::pin_name_t::port_a_scl);
  Wire.begin(sda, scl, 100000);
  Wire.beginTransmission(JOY_ADDR);
  if (Wire.endTransmission() == 0) {
    grove = GROVE_JOY;
    uint8_t b[4];
    if (joyRead(0x20, b, 1)) joyIdleBtn = b[0];
    if (joyRead(0x00, b, 4)) { joyCx = b[0] | (b[1] << 8); joyCy = b[2] | (b[3] << 8); }
    pinMode(HAT_KEY, INPUT_PULLUP);
    return;
  }
  Wire.beginTransmission(TOF_ADDR);
  if (Wire.endTransmission() == 0) {
    Wire.setClock(400000);
    tof.setBus(&Wire);
    tof.setTimeout(100);
    if (tof.init()) {
      tof.setDistanceMode(VL53L1X::Short);  // up to ~1.3 m, steadier in daylight
      tof.setMeasurementTimingBudget(20000);
      tof.startContinuous(20);
      grove = GROVE_TOF;
      pinMode(HAT_KEY, INPUT_PULLUP);
      return;
    }
  }
  Wire.end();
  grove = GROVE_KEY;
  pinMode(PIN_KEY, INPUT_PULLUP);
}
// Called from the sensor task (with the lock held).
void groveRead() {
  if (grove == GROVE_KEY) { unitPressed = digitalRead(PIN_KEY) == LOW; return; }
  if (grove == GROVE_TOF) { tofRead(); unitPressed = digitalRead(HAT_KEY) == LOW; return; }
  static uint8_t n = 0;
  uint8_t b[4];
  if (joyRead(0x00, b, 4)) {
    const float x = b[0] | (b[1] << 8), y = b[2] | (b[3] << 8);
    joyRawX = x; joyRawY = y;
    if (joyCentreNext) { joyCx = x; joyCy = y; joyCentreNext = false; }
    const float dx = x - joyCx, dy = y - joyCy;
    if (dx < -joyL) joyL = -dx;
    if (dx > joyR) joyR = dx;
    if (dy < -joyU) joyU = -dy;
    if (dy > joyD) joyD = dy;
    joyX = dx < 0 ? dx / joyL : dx / joyR;
    joyY = dy < 0 ? dy / joyU : dy / joyD;
  }
  static bool joyBtn = false;
  if (++n % 5 == 0 && joyRead(0x20, b, 1)) joyBtn = b[0] != joyIdleBtn;  // the button at 50 Hz
  unitPressed = joyBtn || digitalRead(HAT_KEY) == LOW;
}

// ============================== settings ==============================
struct Choice { const char* name; float a; float b; };
static const Choice WORN[] = {{"Wrist or arm", 0, 0}, {"Head", 0, 0}, {"Leg or foot", 0, 0}, {"Body (chest)", 0, 0}, {"Held in hand", 0, 0}};
static const Choice DIRS[] = {{"Left / right", 0, 0}, {"4 directions", 1, 0}};
static const Choice STEADY[] = {{"Quick", 2.0f, 1.2f}, {"Balanced", 1.0f, 0.8f}, {"Steady", 0.5f, 0.5f}, {"Very steady", 0.25f, 0.3f}};
static const Choice DEAD[] = {{"Tiny", 0.03f, 0}, {"Small", 0.06f, 0}, {"Medium", 0.10f, 0}, {"Large", 0.15f, 0}, {"Huge", 0.22f, 0}};
static const Choice CURVE[] = {{"Straight", 1.0f, 0}, {"Gentle", 1.5f, 0}, {"Soft", 2.2f, 0}};
static const Choice REACH[] = {{"Small move", 0.5f, 0}, {"Medium move", 0.7f, 0}, {"Big move", 0.9f, 0}};
static const Choice FRONT[] = {{"Pause / go", 0, 0}, {"Button 1", 1, 0}, {"Button 2", 2, 0}, {"Button 3", 3, 0}, {"Button 4", 4, 0}};
static const Choice UNITBTN[] = {{"Off", 0, 0}, {"Button 1", 1, 0}, {"Button 2", 2, 0}, {"Button 3", 3, 0}, {"Button 4", 4, 0}};
static const Choice INPUTS[] = {{"Motion", 0, 0}, {"Joystick", 1, 0}};

struct Setting {
  const char* label;
  const char* help;
  const Choice* choices;
  uint8_t count;
  const char* key;
  uint8_t def;
  uint8_t idx;
};
enum SetId { S_WORN, S_INPUT, S_DIRS, S_STEADY, S_DEAD, S_CURVE, S_REACH, S_FRONT, S_UNIT, N_SETTINGS };
Setting SETTINGS[N_SETTINGS] = {
  {"Worn on", "sets good starting values", WORN, 5, "worn", 0, 0},
  {"Steer with", "the unit, or movement", INPUTS, 2, "input", 1, 1},
  {"Directions", "4 = up and down too", DIRS, 2, "dirs", 0, 0},
  {"Steadiness", "less wobble when still", STEADY, 4, "steady", 1, 1},
  {"Dead zone", "ignored middle area", DEAD, 5, "dead", 2, 2},
  {"Response", "finer near the middle", CURVE, 3, "curve", 1, 1},
  {"Full steering at", "move needed for full", REACH, 3, "reach", 1, 1},
  {"Front button", "A: pause, or a gamepad button", FRONT, 5, "front", 0, 0},
  {"Unit button", "the Key or Joystick button", UNITBTN, 5, "unit", 1, 1},
};
// Starting values for each "Worn on": steadiness, dead zone, full steering at, front button.
static const uint8_t PRESETS[5][4] = {
  {1, 2, 1, 0},  // Wrist or arm
  {2, 2, 0, 0},  // Head: small movements
  {1, 3, 1, 0},  // Leg or foot: legs rest less still
  {2, 2, 0, 0},  // Body (a lean)
  {1, 1, 1, 1},  // Held in hand (pointing): the front button is button 1
};
// The settings screen's rows: two actions, then the settings.
enum Row { R_CAL = -1, R_PAIR = -2, R_DONE = -3 };
int rows[N_SETTINGS + 3], nRows = 0;

bool fourWay() { return SETTINGS[S_DIRS].idx == 1; }
bool joystickSteers() { return grove == GROVE_JOY && SETTINGS[S_INPUT].idx == 1; }
bool tofSteers() { return grove == GROVE_TOF && SETTINGS[S_INPUT].idx == 1; }
// Camera bridge: set by "CAM <x>" over serial
volatile bool camOn = false;
volatile float camXin = 0;
volatile uint32_t camAt = 0;
static const uint32_t CAM_STALE_MS = 400;
bool camFresh() { return camOn && millis() - camAt < CAM_STALE_MS; }
float camX() { return camFresh() ? camXin : 0; }
bool unitSteers() { return camOn || joystickSteers() || tofSteers(); }
const char* inputName() { return camOn ? "camera" : joystickSteers() ? "joystick" : tofSteers() ? "distance" : "motion"; }
uint8_t frontButton() { return SETTINGS[S_FRONT].idx; }  // 0 = pause / go
uint8_t unitButton() { return SETTINGS[S_UNIT].idx; }    // 0 = off

void buildRows() {
  nRows = 0;
  rows[nRows++] = R_CAL;
  for (int i = 0; i < N_SETTINGS; i++) if (i != S_INPUT || grove != GROVE_KEY) rows[nRows++] = i;
  rows[nRows++] = R_PAIR;
  rows[nRows++] = R_DONE;
}
void applySettings() {
  steer.set.minCutoffHz = STEADY[SETTINGS[S_STEADY].idx].a;
  steer.set.beta = STEADY[SETTINGS[S_STEADY].idx].b;
  steer.set.dead = DEAD[SETTINGS[S_DEAD].idx].a;
  steer.set.curve = CURVE[SETTINGS[S_CURVE].idx].a;
  steer.set.full = REACH[SETTINGS[S_REACH].idx].a;
  steer.set.fourWay = fourWay();
  static const float FSMOOTH[] = {0.03f, 0.06f, 0.12f, 0.20f}, FSTEADY[] = {1.0f, 2.0f, 3.5f, 6.0f};
  steer.set.followSmoothS = FSMOOTH[SETTINGS[S_STEADY].idx];
  steer.set.followSteadyDps = FSTEADY[SETTINGS[S_STEADY].idx];
  static const float TSMOOTH[] = {0.04f, 0.08f, 0.15f, 0.25f};
  tofSmoothS = TSMOOTH[SETTINGS[S_STEADY].idx];
}
void loadAll() {
  for (auto& s : SETTINGS) s.idx = min<uint8_t>(prefs.getUChar(s.key, s.def), s.count - 1);
  applySettings();
  MotionCal c;
  if (prefs.getBytes("mcal", &c, sizeof(c)) == sizeof(c) && c.version == 2 && c.valid) steer.cal = c;
  V3 g;
  if (prefs.getBytes("restg", &g, sizeof(g)) == sizeof(g)) steer.setRestGravity(g);
  else wornDeg = -2;
  TofCal t;
  if (prefs.getBytes("tofcal", &t, sizeof(t)) == sizeof(t) && t.version == 1) tofCal = t;
}
void saveSetting(int i) {
  prefs.putUChar(SETTINGS[i].key, SETTINGS[i].idx);
  if (i == S_WORN) {
    const uint8_t* p = PRESETS[SETTINGS[S_WORN].idx];
    const int ids[4] = {S_STEADY, S_DEAD, S_REACH, S_FRONT};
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

// ============================== screens ==============================
enum Screen : uint8_t { SCR_MAIN, SCR_MENU, SCR_CAL, SCR_RESULT };
Screen scr = SCR_MAIN;
int menuRow = 0;
String resultText, resultText2;
bool resultOk = false;
uint32_t resultUntil = 0, noteUntil = 0;
String noteText;
void note(const String& s) { noteText = s; noteUntil = millis() + 1800; }

bool steeringReady() { return camOn || joystickSteers() || (tofSteers() ? tofCal.valid : steer.cal.valid); }
float outX() { return camOn ? camX() : joystickSteers() ? steer.shaped(joyX) : tofSteers() ? steer.shaped(tofX()) : steer.outX(); }
float outY() { return camOn ? 0 : joystickSteers() ? steer.shaped(joyY) : tofSteers() ? 0 : steer.outY(); }

// ---- Distance calibration: keep still (the middle), move left and hold, move right and hold ----
enum TofStep : uint8_t { TC_OFF, TC_REST, TC_LEFT, TC_RIGHT };
TofStep tofStep = TC_OFF;
static const uint32_t TC_MS[] = {0, 2000, 3500, 3500};
uint32_t tofStepAt = 0;
float tofAcc = 0, tofExt = 0;
uint32_t tofN = 0;
TofCal tofNew;

void pill(int x, int y, const String& s, uint16_t bg, uint16_t fg) {
  canvas.setFont(&fonts::FreeSansBold9pt7b);
  const int w = canvas.textWidth(s) + 14;
  canvas.fillRoundRect(x, y, w, 20, 10, bg);
  canvas.setTextColor(fg);
  canvas.setTextDatum(middle_center);
  canvas.drawString(s, x + w / 2, y + 10);
}
void drawStatus() {
  const int W = canvas.width();
  if (radio.pairing()) pill(4, 3, "Pairing...", C_BLUE_DK, C_ACCENT);
  else if (!radio.paired()) pill(4, 3, "Not paired", C_AMBER_DK, C_AMBER);
  else if (!radio.linkOk()) pill(4, 3, "No receiver", C_AMBER_DK, C_AMBER);
  else pill(4, 3, "Connected", C_GREEN_DK, C_GREEN);
  canvas.setFont(&fonts::FreeSans9pt7b);
  canvas.setTextDatum(middle_right);
  canvas.setTextColor(battery <= 15 ? C_RED : C_DIM);
  canvas.drawString(battery <= 100 ? String(battery) + "%" + (charging ? "+" : "") : "", W - 4, 13);
}
String dirText(float x, float y) {
  if (fabsf(x) < 0.02f && fabsf(y) < 0.02f) return "Straight";
  if (fabsf(y) > fabsf(x)) return String(y < 0 ? "Up " : "Down ") + String((int)roundf(fabsf(y) * 100)) + "%";
  return String(x < 0 ? "Left " : "Right ") + String((int)roundf(fabsf(x) * 100)) + "%";
}
void footer(const String& s, uint16_t col = C_DIM) {
  canvas.setFont(&fonts::FreeSans9pt7b);
  canvas.setTextDatum(bottom_center);
  canvas.setTextColor(col);
  canvas.drawString(s, canvas.width() / 2, canvas.height() - 2);
}
void drawMain() {
  const int W = canvas.width(), H = canvas.height();
  drawStatus();
  canvas.setTextDatum(middle_center);
  if (!steeringReady()) {
    canvas.setFont(&fonts::FreeSansBold12pt7b);
    canvas.setTextColor(C_AMBER);
    canvas.drawString("Calibrate first", W / 2, 58);
    footer(frontButton() ? "hold B: settings" : "hold A 2 s: calibrate");
    return;
  }
  const float x = outX(), y = outY();
  canvas.setFont(&fonts::FreeSansBold12pt7b);
  canvas.setTextColor(paused ? C_AMBER : C_TEXT);
  canvas.drawString(paused ? "Paused" : dirText(x, fourWay() ? y : 0), W / 2, 44);
  if (fourWay()) {  // a square with a dot
    const int s = 46, cx = W / 2, cy = 86;
    canvas.drawRect(cx - s / 2, cy - s / 2, s, s, C_LINE);
    canvas.drawFastHLine(cx - s / 2, cy, s, C_LINE);
    canvas.drawFastVLine(cx, cy - s / 2, s, C_LINE);
    canvas.fillCircle(cx + (int)(x * (s / 2 - 4)), cy + (int)(y * (s / 2 - 4)), 5, paused ? C_DIM : C_ACCENT);
  } else {  // a bar that fills left or right
    const int bw = W - 24, bx = 12, by = 72, bh = 18;
    canvas.drawRoundRect(bx, by, bw, bh, 6, C_LINE);
    const int half = bw / 2, len = (int)(fabsf(x) * (half - 2));
    if (len > 0) canvas.fillRect(x < 0 ? bx + half - len : bx + half, by + 2, len, bh - 4, paused ? C_DIM : C_ACCENT);
    canvas.drawFastVLine(bx + half, by - 3, bh + 6, C_TEXT);
    if (!unitSteers()) {  // the movement itself, as a small triangle
      const int tx = bx + half + (int)(constrain(steer.rawX(), -1.2f, 1.2f) / 1.2f * (half - 4));
      canvas.fillTriangle(tx, by + bh + 3, tx - 5, by + bh + 11, tx + 5, by + bh + 11, C_DIM);
    }
  }
  if ((int32_t)(noteUntil - millis()) > 0) footer(noteText, C_ACCENT);
  else if (camOn && !camFresh()) footer("Camera: nothing from the page", C_AMBER);
  else if (camOn) footer(frontButton() ? "Camera  B recentre" : "Camera  A pause  B recentre");
  else if (tofSteers() && !tofFresh()) footer("Distance: nothing seen", C_AMBER);
  else if (wornMoved) footer("Worn differently: calibrate?", C_AMBER);
  else footer(String(joystickSteers() ? "Joystick  " : tofSteers() ? "Distance  " : "") + (frontButton() ? "B centre  hold B settings" : "A pause  B centre"));
  (void)H;
}
void drawMenu() {
  const int W = canvas.width();
  canvas.fillRect(0, 0, W, 24, C_CARD);
  canvas.setFont(&fonts::FreeSansBold9pt7b);
  canvas.setTextColor(C_ACCENT);
  canvas.setTextDatum(middle_left);
  canvas.drawString("Settings", 6, 12);
  canvas.setTextColor(C_DIM);
  canvas.setTextDatum(middle_right);
  canvas.drawString(String(menuRow + 1) + " / " + nRows, W - 6, 12);
  const int r = rows[menuRow];
  String label, value, help;
  if (r == R_CAL) { label = "Calibrate"; value = joystickSteers() ? "Centre joystick" : "Start"; help = "A: start"; }
  else if (r == R_PAIR) { label = "Pair"; value = radio.pairing() ? "Pairing..." : "Start"; help = "P on the Cardputer first"; }
  else if (r == R_DONE) { label = "Done"; value = "Back"; help = "A: back to steering"; }
  else { label = SETTINGS[r].label; value = SETTINGS[r].choices[SETTINGS[r].idx].name; help = SETTINGS[r].help; }
  if (r == S_INPUT && SETTINGS[r].idx == 1) value = grove == GROVE_TOF ? "Distance" : "Joystick";
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::FreeSans9pt7b);
  canvas.setTextColor(C_DIM);
  canvas.drawString(label, W / 2, 40);
  canvas.setFont(&fonts::FreeSansBold12pt7b);
  canvas.setTextColor(C_TEXT);
  canvas.drawString(value, W / 2, 66);
  canvas.setFont(&fonts::FreeSans9pt7b);
  canvas.setTextColor(C_DIM);
  canvas.drawString(help, W / 2, 92);
  footer("A change   B next   hold B done", C_ACCENT);
}
void drawCal() {
  const int W = canvas.width();
  String big, small;
  if (tofStep != TC_OFF) {
    big = tofStep == TC_REST ? "Keep still" : tofStep == TC_LEFT ? "Move LEFT" : "Move RIGHT";
    small = (tofStep == TC_REST ? String("this is the middle") : String("and hold")) + "   " +
            (tofFresh() ? String((int)tofMm) + " mm" : String("nothing seen"));
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::FreeSansBold18pt7b);
    canvas.setTextColor(C_ACCENT);
    canvas.drawString(big, W / 2, 38);
    canvas.setFont(&fonts::FreeSans9pt7b);
    canvas.setTextColor(tofFresh() ? C_DIM : C_AMBER);
    canvas.drawString(small, W / 2, 72);
    const float prog = min(1.0f, (millis() - tofStepAt) / (float)TC_MS[tofStep]);
    canvas.drawRoundRect(20, 88, W - 40, 10, 5, C_LINE);
    canvas.fillRoundRect(20, 88, (int)((W - 40) * prog), 10, 5, C_ACCENT);
    footer("B: cancel");
    return;
  }
  switch (steer.step()) {
    case MotionSteer::REST: big = "Keep still"; small = "this is the middle"; break;
    case MotionSteer::LEFT: big = steer.waitingForMiddle() ? "Back to middle" : "Move LEFT"; small = "as far as is comfortable"; break;
    case MotionSteer::RIGHT: big = steer.waitingForMiddle() ? "Back to middle" : "Move RIGHT"; small = "as far as is comfortable"; break;
    case MotionSteer::UP: big = steer.waitingForMiddle() ? "Back to middle" : "Move UP"; small = "as far as is comfortable"; break;
    case MotionSteer::DOWN: big = steer.waitingForMiddle() ? "Back to middle" : "Move DOWN"; small = "as far as is comfortable"; break;
    default: big = "..."; break;
  }
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::FreeSansBold18pt7b);
  canvas.setTextColor(C_ACCENT);
  canvas.drawString(big, W / 2, 38);
  canvas.setFont(&fonts::FreeSans9pt7b);
  canvas.setTextColor(C_DIM);
  canvas.drawString(small, W / 2, 72);
  canvas.drawRoundRect(20, 88, W - 40, 10, 5, C_LINE);
  canvas.fillRoundRect(20, 88, (int)((W - 40) * steer.stepProgress()), 10, 5, C_ACCENT);
  footer("B: cancel");
}
void drawResult() {
  const int W = canvas.width();
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::FreeSansBold18pt7b);
  canvas.setTextColor(resultOk ? C_GREEN : C_RED);
  canvas.drawString(resultOk ? "Done" : "Try again", W / 2, 36);
  canvas.setFont(&fonts::FreeSans9pt7b);
  canvas.setTextColor(C_TEXT);
  canvas.drawString(resultText, W / 2, 74);
  canvas.drawString(resultText2, W / 2, 96);
}
void drawScreen() {
  if (!canvasOk) return;
  canvas.fillScreen(C_BG);
  switch (scr) {
    case SCR_MAIN: drawMain(); break;
    case SCR_MENU: drawMenu(); break;
    case SCR_CAL: drawCal(); break;
    case SCR_RESULT: drawResult(); break;
  }
  xSemaphoreGive(mtx);  // the sensor task runs while the frame goes out
  canvas.pushSprite(0, 0);
  xSemaphoreTake(mtx, portMAX_DELAY);
}

// ============================== actions and buttons ==============================
void startTofCal() {
  tofStep = TC_REST;
  tofStepAt = millis();
  tofAcc = 0;
  tofN = 0;
  scr = SCR_CAL;
}
void finishTofCal(const char* fail) {
  tofStep = TC_OFF;
  resultOk = !fail;
  resultText2 = "";
  if (fail) resultText = fail;
  else {
    tofCal = tofNew;
    tofCal.valid = 1;
    prefs.putBytes("tofcal", &tofCal, sizeof(tofCal));
    resultText = "Left " + String((int)fabsf(tofCal.left - tofCal.mid)) + "   Right " + String((int)fabsf(tofCal.right - tofCal.mid)) + " mm";
    resultText2 = "middle at " + String((int)tofCal.mid) + " mm";
  }
  scr = SCR_RESULT;
  resultUntil = millis() + 2800;
}
// Called from loop() (lock held). Each step lasts TC_MS; readings come from the sensor task.
void tofCalStep() {
  if (tofStep == TC_OFF) return;
  const uint32_t t = millis() - tofStepAt;
  if (tofFresh()) {
    const float d = tofMm;
    if (tofStep == TC_REST) { if (t > 500) { tofAcc += d; tofN++; } }
    else if (tofStep == TC_LEFT) { if (fabsf(d - tofNew.mid) > fabsf(tofExt - tofNew.mid)) tofExt = d; }
    else if ((d - tofNew.mid) * (tofNew.left - tofNew.mid) < 0 && fabsf(d - tofNew.mid) > fabsf(tofExt - tofNew.mid)) tofExt = d;
  }
  if (t < TC_MS[tofStep]) return;
  if (tofStep == TC_REST) {
    if (!tofN) { finishTofCal("Nothing seen"); return; }
    tofNew = {1, 0, tofAcc / tofN, 0, 0};
    tofExt = tofNew.mid;
    tofStep = TC_LEFT;
  } else if (tofStep == TC_LEFT) {
    tofNew.left = tofExt;
    tofExt = tofNew.mid;
    if (fabsf(tofNew.left - tofNew.mid) < 8) { finishTofCal("No movement seen"); return; }
    tofStep = TC_RIGHT;
  } else {
    tofNew.right = tofExt;
    if (fabsf(tofNew.right - tofNew.mid) < 8) { finishTofCal("Move the other way too"); return; }
    finishTofCal(nullptr);
    return;
  }
  tofStepAt = millis();
}

void startCal() {
  if (camOn) { note("Camera steers"); scr = SCR_MAIN; return; }
  if (joystickSteers()) { joyCentreNext = true; note("Joystick centred"); scr = SCR_MAIN; return; }
  if (tofSteers()) { startTofCal(); return; }
  steer.startCal(fourWay());
  scr = SCR_CAL;
}
void centre() {
  if (camOn) { Serial.println("@CENTRE"); note("Recentred"); return; }  // the page holds the centre
  if (joystickSteers()) joyCentreNext = true;
  else if (tofSteers()) {  // shift the learnt middle and both ends to here
    if (tofCal.valid && tofFresh()) {
      const float d = tofMm - tofCal.mid;
      tofCal.mid += d; tofCal.left += d; tofCal.right += d;
    }
  } else steer.centre();
  wornMoved = false;
  note("Centred");
}
void menuChange() {
  const int r = rows[menuRow];
  if (r == R_CAL) { startCal(); return; }
  if (r == R_PAIR) { radio.startPairing(); return; }
  if (r == R_DONE) { scr = SCR_MAIN; return; }
  SETTINGS[r].idx = (SETTINGS[r].idx + 1) % SETTINGS[r].count;
  saveSetting(r);
}

volatile bool frontPressed = false;  // A held, when it's a gamepad button
// The screen dims after a minute without a button press, to save the battery; a press brightens it.
uint32_t lastPressAt = 0;
void handleBrightness() {
  static int level = -1;
  const int want = millis() - lastPressAt < 60000 ? 120 : 25;
  if (want != level) { M5.Display.setBrightness(want); level = want; }
}

void handleButtons() {
  static uint32_t aAt = 0, bAt = 0;
  static bool aUsed = false, bUsed = false;
  auto& A = M5.BtnA;
  auto& B = M5.BtnB;
  const bool aGame = scr == SCR_MAIN && frontButton() != 0;
  frontPressed = aGame && A.isPressed() && !paused;
  if (A.isPressed() || B.isPressed()) lastPressAt = millis();
  if (A.wasPressed()) { aAt = millis(); aUsed = false; }
  if (B.wasPressed()) { bAt = millis(); bUsed = false; }

  if (scr == SCR_CAL) {
    if (B.wasReleased()) { steer.cancelCal(); tofStep = TC_OFF; scr = SCR_MAIN; }
    return;
  }
  if (scr == SCR_RESULT) return;
  if (scr == SCR_MENU) {
    if (A.wasReleased()) menuChange();
    if (B.isPressed() && !bUsed && millis() - bAt >= 1000) { bUsed = true; scr = SCR_MAIN; }
    if (B.wasReleased() && !bUsed) menuRow = (menuRow + 1) % nRows;
    return;
  }
  // main screen
  if (!aGame) {
    if (A.isPressed() && !aUsed && millis() - aAt >= 2000) { aUsed = true; startCal(); }
    if (A.wasReleased() && !aUsed) { paused = !paused; note(paused ? "Paused" : "Going"); }
  }
  if (B.isPressed() && !bUsed && millis() - bAt >= 1000) { bUsed = true; scr = SCR_MENU; menuRow = 0; }
  if (B.wasReleased() && !bUsed) centre();
}

// The unit's light (Key or Joystick2) shows the state: green going, amber paused, blue pairing,
// red no receiver; white while its button is pressed.
void updateLight() {
  uint8_t r = 0, g = 0, b = 0;
  if (unitPressed) { r = g = b = 60; }
  else if (radio.pairing()) b = 40;
  else if (!radio.linkOk()) r = 40;
  else if (paused || !steeringReady()) { r = 40; g = 20; }
  else g = 30;
  static uint32_t last = 0xFFFFFFFF;
  const uint32_t c = (r << 16) | (g << 8) | b;
  if (c == last) return;
  last = c;
  if (grove == GROVE_JOY) { joyLight(r, g, b); rgbLedWrite(HAT_LED, r, g, b); }
  else if (grove == GROVE_TOF) rgbLedWrite(HAT_LED, r, g, b);
  else rgbLedWrite(PIN_LED, r, g, b);
}

// ============================== the sensor task ==============================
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
    float jx = 0, jy = 0;
    {
      Lock l;
      if (imuOk && M5.Imu.update()) {
        const auto d = M5.Imu.getImuData();
        steer.feed(d.gyro.x, d.gyro.y, d.gyro.z, d.accel.x, d.accel.y, d.accel.z, dt);
      }
      groveRead();
      if (!paused && !steer.calibrating() && steeringReady()) {
        jx = outX(); jy = outY();
        p.lx = clampAxis(jx);
        if (fourWay()) p.ly = clampAxis(jy); else jy = 0;
      }
      streamRawX = camOn ? camX() : joystickSteers() ? joyX : tofSteers() ? tofX() : steer.rawX();
      streamOutX = outX();
      streamOutY = outY();
    }
    if (!paused) {
      if (frontPressed) p.buttons |= 1u << (frontButton() - 1);
      if (unitPressed && unitButton()) p.buttons |= 1u << (unitButton() - 1);
    }
    // Pointer movement for a receiver in PC mouse Follow style, every 10 ms while moving.
    // Motion: a whole learnt movement = 950 pixels (as the watch). Joystick: it keeps moving while
    // pushed, 800 px/s at full push (as the receiver's own Joystick style).
    {
      static float ax = 0, ay = 0;
      static uint32_t lastM = 0;
      float fx, fy;
      { Lock l; steer.takeFollow(fx, fy); }
      const bool live = steeringReady() && !paused && !steer.calibrating();
      if (!live) { ax = 0; ay = 0; }
      else if (unitSteers()) { ax += jx * 800 * dt; ay += jy * 800 * dt; }
      else { ax += fx * 950; ay += fy * 950; }
      if (millis() - lastM >= 10) {
        lastM = millis();
        const int dx = (int)ax, dy = (int)ay;
        if (dx || dy) { radio.sendMouse(dx, dy, (uint8_t)p.buttons); ax -= dx; ay -= dy; }
      }
    }
    uint8_t flags = 0;
    if (paused) flags |= ST_PAUSED;
    if (steeringReady()) flags |= ST_CALIBRATED;
    if (charging) flags |= ST_CHARGING;
    radio.update(p, battery, flags);
    sensorLoops.fetch_add(1);
  }
}

// ============================== serial ==============================
uint32_t sensorHz = 0;
void handleCommand(String cmd);
void handleSerial() {
  for (int n = 0; n < 16 && Serial.available(); n++) {  // the camera page sends ~30 lines a second: keep up
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.length()) handleCommand(cmd);
  }
}
void handleCommand(String cmd) {
  if (cmd.startsWith("CAM ")) {
    if (cmd == "CAM OFF") { camOn = false; note("Camera off"); Serial.println("@OK"); return; }
    const float x = cmd.substring(4).toFloat();
    camXin = isfinite(x) ? constrain(x, -1.0f, 1.0f) : 0.0f;
    camAt = millis();
    if (!camOn) { camOn = true; note("Camera steering"); Serial.println("@OK"); }
    return;
  }
  if (cmd == "INFO") {
    Serial.printf("@INFO {\"sensor\":\"sticks3\",\"fw\":\"%s\",\"mac\":\"%s\",\"peer\":\"%s\",\"paired\":%s,\"pairing\":%s,"
                  "\"link\":%s,\"radio\":%s,\"imu\":%s,\"grove\":\"%s\",\"input\":\"%s\",\"battery\":%d,\"charging\":%s,"
                  "\"calibrated\":%s,\"fourWayCal\":%s,\"paused\":%s,\"x\":%.3f,\"y\":%.3f,\"rawX\":%.3f,"
                  "\"rangeL\":%.1f,\"rangeR\":%.1f,\"rangeU\":%.1f,\"rangeD\":%.1f,\"worn\":\"%s\",\"dirs\":\"%s\",\"steady\":\"%s\","
                  "\"dead\":%.2f,\"curve\":%.1f,\"full\":%.2f,\"front\":\"%s\",\"unit\":\"%s\",\"unitPressed\":%s,"
                  "\"sensorHz\":%lu,\"wornDeg\":%.1f,\"wornMoved\":%s,"
                  "\"tofMm\":%.0f,\"tofRaw\":%u,\"tofStatus\":%u,\"tofSeen\":%s,\"tofCal\":[%d,%.0f,%.0f,%.0f],"
                  "\"cam\":%s,\"camFresh\":%s,\"camX\":%.3f}\n",
                  FW_VERSION, ownMac().c_str(), radio.peerText().c_str(), radio.paired() ? "true" : "false",
                  radio.pairing() ? "true" : "false", radio.linkOk() ? "true" : "false", radio.radioOk() ? "true" : "false",
                  imuOk ? "true" : "false", grove == GROVE_JOY ? "joystick" : grove == GROVE_TOF ? "tof" : "key", inputName(),
                  battery <= 100 ? battery : -1, charging ? "true" : "false", steer.cal.valid ? "true" : "false",
                  steer.cal.fourWay ? "true" : "false", paused ? "true" : "false", outX(), outY(), (float)streamRawX,
                  steer.rangeDeg(MotionSteer::LEFT), steer.rangeDeg(MotionSteer::RIGHT), steer.rangeDeg(MotionSteer::UP),
                  steer.rangeDeg(MotionSteer::DOWN), WORN[SETTINGS[S_WORN].idx].name, DIRS[SETTINGS[S_DIRS].idx].name,
                  STEADY[SETTINGS[S_STEADY].idx].name, steer.set.dead, steer.set.curve, steer.set.full,
                  FRONT[frontButton()].name, UNITBTN[unitButton()].name, unitPressed ? "true" : "false",
                  (unsigned long)sensorHz, wornDeg, wornMoved ? "true" : "false",
                  (float)tofMm, (unsigned)tofRaw, (unsigned)tofStatus, tofFresh() ? "true" : "false",
                  tofCal.valid, tofCal.mid, tofCal.left, tofCal.right,
                  camOn ? "true" : "false", camFresh() ? "true" : "false", (float)camXin);
  } else if (cmd == "IMU") {
    const auto d = M5.Imu.getImuData();
    Serial.printf("@IMU ok=%d a=%.3f %.3f %.3f g=%.2f %.2f %.2f dps\n", imuOk, d.accel.x, d.accel.y, d.accel.z, d.gyro.x, d.gyro.y, d.gyro.z);
  } else if (cmd == "JOY") {
    Serial.printf("@JOY grove=%s raw=%u %u centre=%.0f %.0f x=%.3f y=%.3f pressed=%d range=%.0f %.0f %.0f %.0f\n",
                  grove == GROVE_JOY ? "joystick" : "key", joyRawX, joyRawY, joyCx, joyCy, (float)joyX, (float)joyY,
                  (int)unitPressed, joyL, joyR, joyU, joyD);
  } else if (cmd == "TOF") {
    Serial.printf("@TOF grove=%s raw=%u status=%u mm=%.1f seen=%d x=%.3f out=%.3f cal=%d %.0f %.0f %.0f\n",
                  grove == GROVE_TOF ? "tof" : "none", (unsigned)tofRaw, (unsigned)tofStatus, (float)tofMm, (int)tofFresh(),
                  tofX(), outX(), tofCal.valid, tofCal.mid, tofCal.left, tofCal.right);
  } else if (cmd == "SIMTEST") { simtest::run(); }
  else if (cmd == "CAL") { startCal(); Serial.println("@OK"); }
  else if (cmd == "ZERO") { centre(); Serial.println("@OK"); }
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
void readBattery() {
  const int lvl = M5.Power.getBatteryLevel();
  battery = lvl >= 0 && lvl <= 100 ? lvl : 255;
  charging = M5.Power.isCharging() == m5::Power_Class::is_charging;
}

void setup() {
  auto cfg = M5.config();
  cfg.internal_imu = true;
  cfg.internal_spk = false;
  cfg.internal_mic = false;
  M5.begin(cfg);
  Serial.begin(115200);
  Serial.setTimeout(20);  // a part line mustn't hold up the loop
  M5.Display.setRotation(1);  // landscape, buttons on the right
  M5.Display.setBrightness(120);
  canvasOk = canvas.createSprite(M5.Display.width(), M5.Display.height()) != nullptr;
  M5.Display.fillScreen(C_BG);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setFont(&fonts::FreeSansBold18pt7b);
  M5.Display.setTextColor(C_ACCENT);
  M5.Display.drawString("XPlus", M5.Display.width() / 2, 50);
  M5.Display.setFont(&fonts::FreeSans9pt7b);
  M5.Display.setTextColor(C_DIM);
  M5.Display.drawString("steering sensor", M5.Display.width() / 2, 86);

  imuOk = M5.Imu.getType() != m5::imu_none;
  groveBegin();
  readBattery();
  prefs.begin("stick", false);
  loadAll();
  buildRows();
  radio.begin(KIND_STICKS3, "StickS3");
  setupWatchdog();
  mtx = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(sensorTask, "sensor", 8192, nullptr, 5, nullptr, 0);
}

void loop() {
  esp_task_wdt_reset();
  Lock l;
  M5.update();

  if (scr == SCR_CAL && (steer.step() == MotionSteer::DONE || steer.step() == MotionSteer::FAILED)) {
    resultOk = steer.step() == MotionSteer::DONE;
    resultText2 = "";
    if (resultOk) {
      saveCal();
      resultText = "Left " + String((int)steer.rangeDeg(MotionSteer::LEFT)) + "   Right " + String((int)steer.rangeDeg(MotionSteer::RIGHT)) + " deg";
      if (steer.cal.fourWay) resultText2 = "Up " + String((int)steer.rangeDeg(MotionSteer::UP)) + "   Down " + String((int)steer.rangeDeg(MotionSteer::DOWN)) + " deg";
      else if (fourWay()) resultText2 = "no up/down seen";
    } else resultText = "No movement seen";
    steer.ackDone();
    scr = SCR_RESULT;
    resultUntil = millis() + 2800;
  }
  tofCalStep();
  if (scr == SCR_RESULT && (int32_t)(millis() - resultUntil) >= 0) scr = SCR_MAIN;

  // Worn as at the last calibration? Checked once, when it's first still for 1 s after start-up.
  static uint32_t stillSince = 0;
  if (wornDeg == -1 && steer.cal.valid && !unitSteers() && millis() > 2000) {
    if (!steer.still()) stillSince = 0;
    else if (!stillSince) stillSince = millis();
    else if (millis() - stillSince > 1000) {
      wornDeg = MotionSteer::angleDeg(steer.gravity(), steer.restGravity());
      wornMoved = wornDeg > 25;
    }
  }

  static uint32_t lastRateAt = 0, lastLoops = 0;
  if (millis() - lastRateAt >= 1000) { const uint32_t n = sensorLoops.load(); sensorHz = n - lastLoops; lastLoops = n; lastRateAt = millis(); }
  static uint32_t lastBat = 0;
  if (millis() - lastBat > 5000) { lastBat = millis(); readBattery(); }
  static uint32_t lastStream = 0;
  if (streaming && millis() - lastStream >= 20) {
    lastStream = millis();
    Serial.printf("@V %lu %.3f %.3f %.3f\n", (unsigned long)millis(), (float)streamRawX, (float)streamOutX, (float)streamOutY);
  }

  handleButtons();
  handleBrightness();
  handleSerial();
  updateLight();
  static uint32_t lastDraw = 0;
  if (millis() - lastDraw >= 40) { lastDraw = millis(); drawScreen(); }
  xSemaphoreGive(mtx);
  delay(5);
  xSemaphoreTake(mtx, portMAX_DELAY);
}
