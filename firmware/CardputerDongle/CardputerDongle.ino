// CardputerDongle - the XPlus receiver: an M5Stack Cardputer ADV. A sensor (the XPlus watch, or
// anything sending the XPlusLink packets) sends it steering over ESP-NOW, and it
// is, by its mode (M):
//   Xbox gamepad  in a USB port of the Xbox Adaptive Controller (or a PC): a gamepad in the XAC's layout
//   PC mouse      in a computer: the steering moves the pointer, as a Joystick (hold away from the
//                 middle to keep it moving, faster further out) or Follow (moves as the sensor moves).
//                 Sensor button 1 = left click, button 2 = right click; or dwell click. Up/down needs
//                 the sensor's 4 directions. Mouse helpers:
//                 hold to pause (2 s), clutch, freeze on click (0.3 s), double-click help, dwell
//                 time and area, separate left/right and up/down speeds, 4 only (Enter: settings).
// The USB device is chosen at start-up (USB starts before setup()), so changing mode restarts it.
// The screen shows the link and the steering; staff change settings on the keyboard.
//
// Keys (H shows them on screen)
//   Space  pause / go (paused = stick centred, buttons up)
//   Enter  settings (; . choose, , / change, Enter closes)
//   S      steering only on/off (only left/right reaches the XAC; on at first)
//   - / =  sensitivity (PC mouse: both speeds) down / up
//   J / U  PC mouse: up/down speed only, slower / faster
//   I      invert left/right
//   O      output: left stick / d-pad / both
//   T      test: sweeps the stick left and right by itself (no sensor needed)
//   P      pair: for 30 s a new sensor that asks is added (up to 4 are remembered: it follows the one
//          that's talking, and a known sensor's own Pair switches to it at once)
//   M      mode: Xbox gamepad / PC mouse (press twice; it restarts)
//   D      PC mouse: dwell click time (Off, 0.8 ... 3 s)
//   F      PC mouse style: Follow (the pointer moves as the sensor moves) or Joystick
//   R      turn the screen round
//   H      help
// Serial (115200): INFO (JSON), PAIR, FORGET, PAUSE 1|0, TEST 0|1|2 (off, sweep, circle), OUT 0|1|2,
//   AXES 2|4 (left/right only, or 4 directions), MODE gamepad|mouse (restarts), DWELL 1|0,
//   SET <key> <choice> (any setting by its key, as in ITEMS; the choice is its number from 0),
//   SIM <x> <y> <buttons> [ms] (a made-up sensor for ms, default 300; for the test scripts),
//   BOOTLOADER (restart into download mode, for flashing; opening the port never does that by itself)
//
// Power: the XAC's USB ports give 100 mA without the XAC's own 5 V 2 A supply; that resets an
// ESP32 receiver once its radio starts (tested 28 Oct 2026). Use the XAC's barrel
// supply or a USB Y cable. See README.md.
//
// Build: tools/xp.ps1 build CardputerDongle (sketch.yaml has the board settings).

#include <M5Cardputer.h>
#include <esp_task_wdt.h>
#include "esp32-hal-tinyusb.h"
#include <XPlusLink.h>
#include <XPlusRadio.h>
#include <XacGamepad.h>
#include "USBHIDMouse.h"
#include <nvs_flash.h>
#include <nvs.h>

using namespace xlink;

static const char* FW_VERSION = "1.6.0";

// ---- the USB device: an Xbox gamepad or a PC mouse ----
// USB starts before setup() (CDC On Boot) and the core adds a HID device when its object is made,
// so the mode is read from flash here, while the globals are made.
enum Mode : uint8_t { MODE_GAMEPAD = 0, MODE_MOUSE = 1 };
static uint8_t readModeEarly() {
  nvs_flash_init();  // (already done is fine)
  uint8_t m = MODE_GAMEPAD;
  nvs_handle_t h;
  if (nvs_open("dongle", NVS_READONLY, &h) == ESP_OK) { nvs_get_u8(h, "mode", &m); nvs_close(h); }
  return m == MODE_MOUSE ? MODE_MOUSE : MODE_GAMEPAD;
}
const uint8_t usbMode = readModeEarly();
XacGamepad* gamepad = usbMode == MODE_GAMEPAD ? new XacGamepad() : nullptr;
USBHIDRelativeMouse* mouse = usbMode == MODE_MOUSE ? new USBHIDRelativeMouse() : nullptr;
ReceiverLink radio;
Preferences prefs;
M5Canvas screen(&M5Cardputer.Display);

enum Output : uint8_t { OUT_STICK = 0, OUT_DPAD = 1, OUT_BOTH = 2 };
static const char* OUT_NAMES[] = {"Stick", "D-pad", "Stick + d-pad"};
static const uint8_t GAINS[] = {50, 75, 100, 125, 150, 200};
// PC mouse choices and defaults
static const uint16_t MSPEEDS[] = {25, 50, 75, 100, 125, 150, 200, 250, 300};  // % of 800 px/s (Joystick) or of the sensor's Follow size
static const uint16_t DWELLS[] = {0, 800, 1000, 1500, 2000, 3000};   // ms
static const uint8_t AREAS[] = {15, 30, 60};                         // px the pointer may drift and still dwell
static const uint16_t HOLDS[] = {0, 1000, 2000, 3000};               // ms held = pause / go
static const uint8_t CLUTCHES[] = {0, 10, 20, 30};                   // % of the learnt movement, moved while held
static const uint16_t FREEZES[] = {0, 200, 300, 500};                // ms still after the button goes down or up
static const uint16_t DOUBLES[] = {0, 500, 1000, 1500};              // ms still after a click

struct Settings {
  uint8_t steerOnly = 1;
  uint8_t gainIdx = 2;  // 100%
  uint8_t invert = 0;
  uint8_t output = OUT_STICK;
  uint8_t rotation = 1;
  uint8_t follow = 0;   // PC mouse: Follow (moves as the sensor moves) or Joystick
  uint8_t speedX = 3, speedY = 3;  // 100%
  uint8_t four = 0;     // Joystick: 4 only (straight moves)
  uint8_t dwellIdx = 0, areaIdx = 1, holdIdx = 2, clutchIdx = 2, freezeIdx = 2, doubleIdx = 0;
} set;

// The settings screen (Enter) and SET: one row per setting. mode: 0 gamepad, 1 PC mouse.
static const char* const N_GAIN[] = {"50%", "75%", "100%", "125%", "150%", "200%"};
static const char* const N_MSPEED[] = {"25%", "50%", "75%", "100%", "125%", "150%", "200%", "250%", "300%"};
static const char* const N_DIRS[] = {"4 ways", "Left / right"};
static const char* const N_ONOFF[] = {"Off", "On"};
static const char* const N_STYLE[] = {"Joystick", "Follow"};
static const char* const N_FOUR[] = {"Any", "4 only"};
static const char* const N_DWELL[] = {"Off", "0.8 s", "1 s", "1.5 s", "2 s", "3 s"};
static const char* const N_AREA[] = {"Small", "Medium", "Large"};
static const char* const N_HOLD[] = {"Off", "1 s", "2 s", "3 s"};
static const char* const N_CLUTCH[] = {"Off", "Small", "Medium", "Large"};
static const char* const N_FREEZE[] = {"Off", "0.2 s", "0.3 s", "0.5 s"};
static const char* const N_DOUBLE[] = {"Off", "0.5 s", "1 s", "1.5 s"};
struct Item { const char* label; const char* key; uint8_t* v; uint8_t n; uint8_t def; const char* const* names; uint8_t mode; };
Item ITEMS[] = {
  {"Sensitivity", "gain", &set.gainIdx, 6, 2, N_GAIN, 0},
  {"Directions", "steer", &set.steerOnly, 2, 1, N_DIRS, 0},
  {"Output", "out", &set.output, 3, 0, OUT_NAMES, 0},
  {"Style", "follow", &set.follow, 2, 0, N_STYLE, 1},
  {"Speed L / R", "sx", &set.speedX, 9, 3, N_MSPEED, 1},
  {"Speed up / dn", "sy", &set.speedY, 9, 3, N_MSPEED, 1},
  {"Directions", "four", &set.four, 2, 0, N_FOUR, 1},
  {"Dwell click", "dwellt", &set.dwellIdx, 6, 0, N_DWELL, 1},
  {"Dwell area", "area", &set.areaIdx, 3, 1, N_AREA, 1},
  {"Hold to pause", "hold", &set.holdIdx, 4, 2, N_HOLD, 1},
  {"Clutch", "clutch", &set.clutchIdx, 4, 2, N_CLUTCH, 1},
  {"Freeze on click", "freeze", &set.freezeIdx, 4, 2, N_FREEZE, 1},
  {"Double-click", "dbl", &set.doubleIdx, 4, 0, N_DOUBLE, 1},
  {"Swap left / right", "inv", &set.invert, 2, 0, N_ONOFF, 2},
};
static const int N_ITEMS = sizeof(ITEMS) / sizeof(ITEMS[0]);

volatile bool paused = false;
volatile uint8_t testSweep = 0;  // 1 = left-right sweep, 2 = a circle (4 directions)
bool radioOk = false;

// What went to the XAC last (for the screen and INFO). Written by the report task.
volatile int8_t outX = 0, outY = 0;
volatile uint8_t outHat = HAT_CENTRE;
volatile uint16_t outButtons = 0;
volatile bool live = false;
volatile uint32_t ignoredYAt = 0;  // when the sensor last sent up/down that "left / right only" dropped

bool itemShown(int i) {
  const Item& it = ITEMS[i];
  if (it.mode != 2 && it.mode != usbMode) return false;
  if (it.v == &set.four) return !set.follow;          // 4 only is for Joystick
  if (it.v == &set.areaIdx) return set.dwellIdx != 0;
  if (it.v == &set.clutchIdx) return set.holdIdx != 0;  // with Hold to pause off, holding drags
  return true;
}
void loadSettings() {
  for (auto& it : ITEMS) { *it.v = prefs.getUChar(it.key, it.def); if (*it.v >= it.n) *it.v = it.def; }  // (putBool is a u8 too)
  if (!prefs.isKey("dwellt") && prefs.getBool("dwell", false)) set.dwellIdx = 2;  // 1.4: dwell on = 1 s
  set.rotation = prefs.getUChar("rot", 255);
}
void saveSettings() {
  for (auto& it : ITEMS) prefs.putUChar(it.key, *it.v);
  prefs.putUChar("rot", set.rotation);
}
void switchMode() {  // the other USB device; it only takes effect from a restart
  prefs.putUChar("mode", usbMode == MODE_GAMEPAD ? MODE_MOUSE : MODE_GAMEPAD);
  delay(200);
  ESP.restart();
}

void setupWatchdog() {
  // Restart if a task ever stalls for 3 s: the XAC then sees the gamepad go and come back
  // (centred), rather than a stick stuck where it was.
  esp_task_wdt_config_t c = {};
  c.timeout_ms = 3000;
  c.idle_core_mask = 0;
  c.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&c) != ESP_OK) esp_task_wdt_init(&c);
  esp_task_wdt_add(NULL);
}

// ============================== the report task ==============================
// Radio -> XAC report every 2 ms in its own task, so drawing the screen never delays steering.
void makeReport(const GamePacket& p, bool isLive) {
  const uint32_t now = millis();
  float x;
  if (testSweep) x = sinf(now / 4000.0f * 2 * PI) * 127;  // 4 s left-right-left
  else if (!isLive || paused) x = 0;
  else x = p.lx != 0 ? p.lx : p.rx;  // a StickS3 set to the right stick still steers
  x = x * GAINS[set.gainIdx] / 100.0f;
  if (set.invert) x = -x;
  if (x > 127) x = 127;
  if (x < -127) x = -127;

  const bool on = isLive && !paused && !testSweep;
  if (on && set.steerOnly && abs(p.ly) > 40) ignoredYAt = now;  // tell staff (the screen shows a hint)
  int8_t y = 0, rx = 0, ry = 0;
  if (on && !set.steerOnly) { y = p.ly; rx = p.rx; ry = p.ry; }
  if (testSweep == 2 && !set.steerOnly) y = (int8_t)lroundf(-cosf(now / 4000.0f * 2 * PI) * 127);
  const uint16_t buttons = on ? (p.buttons & 0x0FFF) : 0;

  uint8_t hat = HAT_CENTRE;
  if (set.output != OUT_STICK) {  // half way = the d-pad pressed; 4 directions: the bigger one wins
    const float ay = y;
    if (!set.steerOnly && fabsf(ay) > fabsf(x) && fabsf(ay) >= 64) hat = ay < 0 ? HAT_UP : HAT_DOWN;
    else if (x <= -64) hat = HAT_LEFT;
    else if (x >= 64) hat = HAT_RIGHT;
  }
  const int8_t lx = set.output == OUT_DPAD ? 0 : (int8_t)lroundf(x);
  if (set.output == OUT_DPAD) y = 0;
  outX = (int8_t)lroundf(x);
  outY = y;

  static int8_t sLx = 1, sY = 1, sRx = 1, sRy = 1;
  static uint8_t sHat = 0xEE;
  static uint16_t sBtn = 0xFFFF;
  static uint32_t lastSent = 0;
  const bool changed = lx != sLx || y != sY || rx != sRx || ry != sRy || hat != sHat || buttons != sBtn;
  // On change (at most every 4 ms), and again every 200 ms in case a report was lost.
  if ((changed && now - lastSent >= 4) || now - lastSent >= 200) {
    if (gamepad->ready() && gamepad->send(lx, y, rx, ry, hat, buttons)) {
      sLx = lx; sY = y; sRx = rx; sRy = ry; sHat = hat; sBtn = buttons;
      outHat = hat;
      outButtons = buttons;
    }
    lastSent = now;
  }
}

// PC mouse: the steering is a joystick for the pointer (or Follow, below). Speed is in proportion
// to the push: the sensor has already applied its dead zone and Response curve (squaring it again
// here made small movements far too slow). Sensor button 1 = left, 2 = right.
// The button helpers, with their defaults:
//   Hold to pause  holding the button this long pauses the pointer, or starts it again. With it on,
//                  a short press clicks when let go (so no drag); Off: the button is held while the
//                  sensor's is (drag).
//   Clutch         (Hold to pause on) moving further than this while holding = lining up again: the
//                  pointer keeps still and there's no click when let go.
//   Freeze         the pointer keeps still this long after the button goes down and up (a press jogs
//                  the wrist); with Hold to pause on, also all the time it's held.
//   Double-click   after a click the pointer keeps still this long, so a second click lands in the
//                  same place (not after the second one).
//   Dwell          the pointer staying inside the area for the time clicks once; it has to leave the
//                  area for the next.
volatile uint32_t dwellClicks = 0, clicks = 0;
volatile bool holdPaused = false;  // the user's own pause (hold the button): pointer still, no clicks
volatile bool clutching = false;
volatile float dwellProgress = 0;
uint32_t followMovedAt = 0;
void mouseStep(const GamePacket& p, bool isLive) {
  const uint32_t now = millis();
  static uint32_t last = 0, lastSent = 0;
  const float dt = last ? (now - last) / 1000.0f : 0.002f;
  last = now;
  const bool live_ = isLive && !paused && !testSweep;  // the sensor is in charge
  const bool on = live_ && !holdPaused;                // ...and the pointer is going
  float x = 0, y = 0;
  if (testSweep) { x = sinf(now / 4000.0f * 2 * PI) * 0.6f; y = -cosf(now / 4000.0f * 2 * PI) * 0.6f; }  // a circle
  else if (live_) { x = (p.lx != 0 ? p.lx : p.rx) / 127.0f; y = p.ly / 127.0f; }
  if (set.invert) x = -x;
  if (!set.follow && set.four) { if (fabsf(x) >= fabsf(y)) y = 0; else x = 0; }  // 4 only: the bigger one
  outX = (int8_t)lroundf(constrain(x, -1.0f, 1.0f) * 127);
  outY = (int8_t)lroundf(constrain(y, -1.0f, 1.0f) * 127);
  int32_t mx, my;
  radio.takeMouse(mx, my);  // Follow's movement, taken every time so none piles up

  // ---- the button ----
  const uint8_t raw = live_ ? (p.buttons & 3) : 0;
  const uint16_t holdMs = HOLDS[set.holdIdx], freezeMs = FREEZES[set.freezeIdx];
  const float clutchAt = holdMs ? CLUTCHES[set.clutchIdx] / 100.0f : 0;
  static uint8_t prev = 0, pressed = 0, pulse = 0;
  static uint32_t downAt = 0, freezeUntil = 0, lastClick = 0, pulseUntil = 0;
  static bool holdUsed = false;
  static float holdX = 0, holdY = 0, clX = 0, clY = 0;
  auto freeze = [&](uint32_t ms) { if (ms && (int32_t)(now + ms - freezeUntil) > 0) freezeUntil = now + ms; };
  auto clicked = [&]() {  // double-click help: a second click soon after doesn't hold the pointer again
    const uint16_t help = DOUBLES[set.doubleIdx];
    const bool second = lastClick && now - lastClick < help + 300u;
    lastClick = second ? 0 : now;
    clicks = clicks + 1;
    if (help && !second) freeze(help);
  };
  auto click = [&](uint8_t bits) { pulse = bits; pulseUntil = now + 60; clicked(); };
  if (raw && !prev) {  // down
    pressed = raw; downAt = now; holdUsed = false; clutching = false;
    holdX = x; holdY = y; clX = 0; clY = 0;
    freeze(freezeMs);
  } else if (raw) {  // held
    pressed |= raw;
    if (holdMs && !holdUsed && !clutching) {
      if (clutchAt > 0 && !holdPaused) {  // how far it moved since the press, in learnt movements
        clX += mx; clY += my;  // (the watch sends 950 px per learnt movement)
        const float d = set.follow ? hypotf(clX, clY) / 950.0f : hypotf(x - holdX, y - holdY);
        if (d > clutchAt) clutching = true;
      }
      if (!clutching && now - downAt >= holdMs) { holdPaused = !holdPaused; holdUsed = true; }
    }
  } else if (prev) {  // up
    freeze(freezeMs);
    if (!holdMs) { if (on) clicked(); }
    else if (live_ && !holdUsed && !clutching && !holdPaused) click((pressed & 1) ? MOUSE_LEFT : MOUSE_RIGHT);
    clutching = false;
  }
  prev = raw;
  const bool frozen = (int32_t)(freezeUntil - now) > 0 || (raw && holdMs && (freezeMs || clutchAt > 0));

  // ---- movement ----
  const float sx = MSPEEDS[set.speedX] / 100.0f, sy = MSPEEDS[set.speedY] / 100.0f;
  static float ax = 0, ay = 0, pendX = 0, pendY = 0;
  const bool moves = testSweep || (on && !frozen);
  if (!moves) { ax = 0; ay = 0; pendX = 0; pendY = 0; }
  else if (set.follow && !testSweep) {  // Follow: the pointer moves as the sensor moves
    // The radio delivers the sensor's movement in uneven bursts; passed on as it came, the pointer
    // moved in uneven steps (looked jittery, 2 Dec 2026). So it's collected and handed out evenly
    // (glides over ~25 ms).
    pendX += mx * sx * (set.invert ? -1 : 1);
    pendY += my * sy;
    if (mx || my) followMovedAt = now;
    const float k = dt / (0.025f + dt);
    const float gx = pendX * k, gy = pendY * k;
    pendX -= gx; pendY -= gy;
    ax += gx; ay += gy;
  } else {  // Joystick: hold away from the middle to keep moving (800 px/s at full push)
    ax += x * 800.0f * sx * dt;
    ay += y * 800.0f * sy * dt;
  }

  // ---- dwell ----
  static float posX = 0, posY = 0, dwX = 0, dwY = 0;
  static uint32_t dwStart = 0;
  static bool armed = false;
  const uint16_t dwellMs = DWELLS[set.dwellIdx];
  if (!dwellMs || !on || raw) { armed = false; dwX = posX; dwY = posY; dwellProgress = 0; }
  else if (hypotf(posX - dwX, posY - dwY) > AREAS[set.areaIdx]) { dwX = posX; dwY = posY; dwStart = now; armed = true; dwellProgress = 0; }
  else if (armed) {
    dwellProgress = min(1.0f, (now - dwStart) / (float)dwellMs);
    if (now - dwStart >= dwellMs) { armed = false; dwellProgress = 0; click(MOUSE_LEFT); dwellClicks = dwellClicks + 1; }
  }

  uint8_t b = 0;
  if (!holdMs && on) { if (raw & 1) b |= MOUSE_LEFT; if (raw & 2) b |= MOUSE_RIGHT; }
  if ((int32_t)(pulseUntil - now) > 0) b |= pulse;
  static uint8_t sentB = 0;
  if (b != sentB) { mouse->buttons(b); sentB = b; }
  if (now - lastSent >= 8) {  // movement about 120 times a second
    const int dx = constrain((int)ax, -127, 127), dy = constrain((int)ay, -127, 127);
    if (dx || dy) { mouse->move(dx, dy); ax -= dx; ay -= dy; posX += dx; posY += dy; }
    lastSent = now;
  }
  outButtons = b;
}

// SIM: a made-up sensor for the test scripts (until simUntil).
volatile uint32_t simUntil = 0;
GamePacket simPacket;

void reportTask(void*) {
  esp_task_wdt_add(NULL);
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(2));
    esp_task_wdt_reset();
    radio.update();
    GamePacket p;
    bool l = radio.latest(p);
    if ((int32_t)(simUntil - millis()) > 0) { p = simPacket; l = true; }
    live = l;
    if (mouse) mouseStep(p, l);
    else makeReport(p, l);
  }
}

// ============================== keys ==============================
String lastKey;
uint32_t lastKeyAt = 0;
bool helpOpen = false;
int helpPage = 0;
static const int HELP_PAGES = 5;
bool menuOpen = false;  // the settings screen (Enter)
int menuSel = 0;        // an index into ITEMS (a shown one)
uint32_t modeAskedAt = 0;  // M pressed once: press again to switch
void note(const String& s) { lastKey = s; lastKeyAt = millis(); }

void applyRotation() {
  M5Cardputer.Display.setRotation(set.rotation);
  screen.deleteSprite();
  screen.createSprite(M5Cardputer.Display.width(), M5Cardputer.Display.height());
}

// The next shown setting from i in direction d (wraps round).
int nextShown(int i, int d) {
  for (int k = 0; k < N_ITEMS; k++) { i = (i + d + N_ITEMS) % N_ITEMS; if (itemShown(i)) return i; }
  return i;
}
void stepSpeeds(int d) {  // - / = in PC mouse: both speeds one step
  set.speedX = constrain(set.speedX + d, 0, 8);
  set.speedY = constrain(set.speedY + d, 0, 8);
  saveSettings();
  note(set.speedX == set.speedY ? "Speed " + String(MSPEEDS[set.speedX]) + "%"
                                : "Speed " + String(MSPEEDS[set.speedX]) + "% / " + MSPEEDS[set.speedY] + "%");
}
void stepSpeedY(int d) {  // J / U in PC mouse: up/down speed only
  set.speedY = constrain(set.speedY + d, 0, 8);
  saveSettings();
  note("Up / dn speed " + String(MSPEEDS[set.speedY]) + "%");
}

void handleKeys() {
  if (!M5Cardputer.Keyboard.isChange() || !M5Cardputer.Keyboard.isPressed()) return;
  auto& st = M5Cardputer.Keyboard.keysState();
  if (helpOpen) {  // , / ; = back, any other key = next page; H or ` closes
    bool back = false, close = st.del;
    for (char c : st.word) { if (c == ',' || c == ';') back = true; if (tolower(c) == 'h' || c == '`') close = true; }
    if (close) helpOpen = false;
    else if (back) { if (helpPage > 0) helpPage--; }
    else if (++helpPage >= HELP_PAGES) helpOpen = false;
    return;
  }
  if (menuOpen) {  // ; . = up / down, , / (or - =) = change, Enter / ` / Del = close
    if (st.enter || st.del) { menuOpen = false; return; }
    if (!itemShown(menuSel)) menuSel = nextShown(menuSel, 1);
    for (char c : st.word) {
      Item& it = ITEMS[menuSel];
      int d = 0;
      switch (c) {
        case ';': menuSel = nextShown(menuSel, -1); break;
        case '.': menuSel = nextShown(menuSel, 1); break;
        case ',': case '-': case '_': d = -1; break;
        case '/': case '=': case '+': d = 1; break;
        case '`': menuOpen = false; return;
      }
      if (d) { *it.v = (uint8_t)((*it.v + d + it.n) % it.n); saveSettings(); }
    }
    return;
  }
  if (st.enter) { menuOpen = true; if (!itemShown(menuSel)) menuSel = nextShown(menuSel, 1); return; }
  if (st.space) { paused = !paused; if (!paused) holdPaused = false; note(paused ? "Paused" : "Going"); }
  for (char c : st.word) {
    switch (tolower(c)) {
      case 's': set.steerOnly = !set.steerOnly; saveSettings(); note(set.steerOnly ? "Left / right only" : "4 directions"); break;
      case '-': case '_':
        if (mouse) { stepSpeeds(-1); break; }
        if (set.gainIdx > 0) set.gainIdx--; saveSettings(); note("Sensitivity " + String(GAINS[set.gainIdx]) + "%"); break;
      case '=': case '+':
        if (mouse) { stepSpeeds(1); break; }
        if (set.gainIdx < sizeof(GAINS) - 1) set.gainIdx++; saveSettings(); note("Sensitivity " + String(GAINS[set.gainIdx]) + "%"); break;
      case 'i': set.invert = !set.invert; saveSettings(); note(set.invert ? "Inverted" : "Not inverted"); break;
      case 'o': set.output = (set.output + 1) % 3; saveSettings(); note(String("Output: ") + OUT_NAMES[set.output]); break;
      case 't': testSweep = testSweep ? 0 : (set.steerOnly ? 1 : 2); note(testSweep ? "Test sweep on" : "Test sweep off"); break;
      case 'p': radio.openPairing(); note("Pairing open 30 s"); break;
      case 'r': set.rotation = (set.rotation + 1) % 4; saveSettings(); applyRotation(); note("Screen turned"); break;
      case 'h': case '?': helpOpen = true; helpPage = 0; break;
      case 'm':
        if (modeAskedAt && millis() - modeAskedAt < 4000) { note("Restarting..."); switchMode(); }
        modeAskedAt = millis();
        note(usbMode == MODE_GAMEPAD ? "M again: PC mouse" : "M again: Xbox gamepad");
        break;
      case 'd': set.dwellIdx = (set.dwellIdx + 1) % 6; saveSettings(); note(String("Dwell click ") + N_DWELL[set.dwellIdx]); break;
      case 'u': case 'j':
        if (mouse) stepSpeedY(tolower(c) == 'u' ? 1 : -1); else note("U / J: PC mouse only");
        break;
      case 'f': set.follow = !set.follow; saveSettings(); note(set.follow ? "Mouse: Follow" : "Mouse: Joystick"); break;
    }
  }
}

// ============================== serial ==============================
void handleSerial() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd == "INFO") {
    StatusPacket s;
    const bool st = radio.status(s);
    Serial.printf("@INFO {\"receiver\":\"cardputer\",\"fw\":\"%s\",\"mac\":\"%s\",\"sensor\":\"%s\",\"sensors\":\"%s\",\"pairing\":%s,"
                  "\"radio\":%s,\"live\":%s,\"rate\":%lu,\"packets\":%lu,\"asks\":%lu,\"name\":\"%s\",\"battery\":%d,"
                  "\"paused\":%s,\"steerOnly\":%s,\"gain\":%d,\"invert\":%s,\"output\":%d,\"x\":%d,\"y\":%d,\"hat\":%d,"
                  "\"buttons\":%u,\"ownBattery\":%d,\"screen\":\"%dx%d r%d\",\"mode\":\"%s\",\"dwell\":%s,\"dwellClicks\":%lu,\"follow\":%s,"
                  "\"holdPaused\":%s,\"clutching\":%s,\"clicks\":%lu",
                  FW_VERSION, ownMac().c_str(), radio.sensorText().c_str(), radio.sensorsText().c_str(), radio.pairing() ? "true" : "false",
                  radioOk ? "true" : "false", live ? "true" : "false", (unsigned long)radio.rate(),
                  (unsigned long)radio.packets(), (unsigned long)radio.asksHeard(), st ? s.name : "",
                  st ? s.battery : -1, paused ? "true" : "false", set.steerOnly ? "true" : "false",
                  GAINS[set.gainIdx], set.invert ? "true" : "false", set.output, outX, outY, outHat, outButtons,
                  (int)M5.Power.getBatteryLevel(), M5Cardputer.Display.width(), M5Cardputer.Display.height(),
                  set.rotation, usbMode == MODE_MOUSE ? "mouse" : "gamepad", set.dwellIdx ? "true" : "false",
                  (unsigned long)dwellClicks, set.follow ? "true" : "false", holdPaused ? "true" : "false",
                  clutching ? "true" : "false", (unsigned long)clicks);
    Serial.print(",\"set\":{");  // every setting: its key, choice (as SET takes) and the choice's name
    for (int i = 0; i < N_ITEMS; i++)
      Serial.printf("%s\"%s\":[%d,\"%s\"]", i ? "," : "", ITEMS[i].key, *ITEMS[i].v, ITEMS[i].names[*ITEMS[i].v]);
    Serial.println("}}");
  } else if (cmd == "PAIR") { radio.openPairing(); Serial.println("@OK"); }
  else if (cmd == "FORGET") { radio.forget(); Serial.println("@OK"); }
  else if (cmd.startsWith("PAUSE ")) { paused = cmd.endsWith("1"); Serial.println("@OK"); }
  else if (cmd == "BOOTLOADER") { Serial.println("@OK"); Serial.flush(); delay(100); usb_persist_restart(RESTART_BOOTLOADER); }
  else if (cmd.startsWith("TEST ")) { testSweep = constrain(cmd.substring(5).toInt(), 0, 2); Serial.println("@OK"); }
  else if (cmd.startsWith("MODE ")) {
    const uint8_t want = cmd.endsWith("mouse") ? MODE_MOUSE : MODE_GAMEPAD;
    Serial.println("@OK"); Serial.flush();
    if (want != usbMode) switchMode();
  }
  else if (cmd.startsWith("DWELL ")) { set.dwellIdx = cmd.endsWith("1") ? 2 : 0; saveSettings(); Serial.println("@OK"); }
  else if (cmd.startsWith("SET ")) {  // SET <key> <choice>
    const int sp = cmd.indexOf(' ', 4);
    const String key = cmd.substring(4, sp);
    const int v = sp > 0 ? cmd.substring(sp + 1).toInt() : -1;
    bool ok = false;
    for (auto& it : ITEMS) if (key == it.key && v >= 0 && v < it.n) { *it.v = v; ok = true; }
    if (ok) saveSettings();
    Serial.println(ok ? "@OK" : "@ERR");
  }
  else if (cmd.startsWith("SIM")) {  // SIM <x> <y> <buttons> [ms]; SIM alone stops
    int v[4] = {0, 0, 0, 300}, n = 0, from = 3;
    while (n < 4) {
      while (from < (int)cmd.length() && cmd[from] == ' ') from++;
      if (from >= (int)cmd.length()) break;
      int to = cmd.indexOf(' ', from);
      if (to < 0) to = cmd.length();
      v[n++] = cmd.substring(from, to).toInt();
      from = to;
    }
    GamePacket g = centred();
    g.lx = constrain(v[0], -127, 127); g.ly = constrain(v[1], -127, 127); g.buttons = v[2];
    simPacket = g;
    simUntil = millis() + (n ? v[3] : 0);
    Serial.println("@OK");
  }
  else if (cmd.startsWith("AXES ")) { set.steerOnly = cmd.substring(5).toInt() != 4; saveSettings(); Serial.println("@OK"); }
  else if (cmd.startsWith("OUT ")) { set.output = constrain(cmd.substring(4).toInt(), 0, 2); saveSettings(); Serial.println("@OK"); }
}

// ============================== screen ==============================
static const uint16_t C_CARD = 0x18E3, C_DIM = 0x9CF3, C_ACCENT = 0x2E9F, C_YELLOW = 0xFF2C;

// Help: three pages of three keys each, big enough to read.
void drawHelp() {
  const int W = screen.width(), H = screen.height();
  static const char* TITLES[HELP_PAGES] = {"Driving", "Output", "PC mouse", "Mouse speed", "Set-up"};
  static const char* KEYS[HELP_PAGES][3][2] = {
    {{"Space", "Pause / go"}, {"-   =", "Less / more sensitive"}, {"I", "Swap left and right"}},
    {{"O", "Stick / d-pad / both"}, {"S", "Left-right only / 4 ways"}, {"T", "Test sweep"}},
    {{"M", "Xbox / PC mouse (x2)"}, {"F", "Follow / joystick"}, {"D", "Dwell click time"}},
    {{"-   =", "Speed slower / faster"}, {"J   U", "Up/dn slower / faster"}, {"Enter", "Each speed"}},
    {{"Enter", "All settings"}, {"P", "Pair a sensor"}, {"R", "Turn the screen"}},
  };
  screen.fillScreen(TFT_BLACK);
  screen.fillRect(0, 0, W, 26, 0x18E3);
  screen.setFont(&fonts::FreeSansBold9pt7b);
  screen.setTextColor(C_ACCENT);
  screen.setTextDatum(middle_left);
  screen.drawString(String("Keys: ") + TITLES[helpPage], 8, 13);
  screen.setTextColor(C_DIM);
  screen.setTextDatum(middle_right);
  screen.drawString(String(helpPage + 1) + " / " + HELP_PAGES, W - 8, 13);
  for (int i = 0; i < 3; i++) {
    const int y = 32 + i * 28;
    screen.fillRoundRect(6, y, 50, 24, 5, 0x31A6);
    screen.setFont(&fonts::FreeSansBold9pt7b);
    screen.setTextColor(TFT_WHITE);
    screen.setTextDatum(middle_center);
    screen.drawString(KEYS[helpPage][i][0], 31, y + 12);
    screen.setFont(&fonts::FreeSans9pt7b);
    screen.setTextDatum(middle_left);
    screen.drawString(KEYS[helpPage][i][1], 64, y + 12);
  }
  screen.setTextColor(C_DIM);
  screen.setTextDatum(bottom_center);
  screen.drawString(helpPage < HELP_PAGES - 1 ? "any key: next    , back    H: close" : "any key: close    , back", W / 2, H - 2);
}

// Settings (Enter): the shown rows of ITEMS, four at a time, the chosen one lit.
void drawMenu() {
  const int W = screen.width();
  int shown[N_ITEMS], n = 0, at = 0;
  for (int i = 0; i < N_ITEMS; i++) if (itemShown(i)) { if (i == menuSel) at = n; shown[n++] = i; }
  screen.fillScreen(TFT_BLACK);
  screen.fillRect(0, 0, W, 24, C_CARD);
  screen.setFont(&fonts::FreeSansBold9pt7b);
  screen.setTextColor(C_ACCENT);
  screen.setTextDatum(middle_left);
  screen.drawString(mouse ? "PC mouse settings" : "Settings", 8, 12);
  screen.setFont(&fonts::FreeSans9pt7b);
  screen.setTextColor(C_DIM);
  screen.setTextDatum(middle_right);
  screen.drawString(String(at + 1) + " / " + n, W - 8, 12);
  const int first = constrain(at - 1, 0, max(0, n - 4));
  for (int r = 0; r < 4 && first + r < n; r++) {
    const Item& it = ITEMS[shown[first + r]];
    const bool sel = first + r == at;
    const int y = 28 + r * 26;
    if (sel) screen.fillRoundRect(2, y, W - 4, 24, 5, 0x31A6);
    screen.setFont(&fonts::FreeSans9pt7b);
    screen.setTextColor(sel ? TFT_WHITE : C_DIM);
    screen.setTextDatum(middle_left);
    screen.drawString(it.label, 8, y + 12);
    screen.setFont(&fonts::FreeSansBold9pt7b);
    screen.setTextColor(sel ? C_YELLOW : TFT_WHITE);
    screen.setTextDatum(middle_right);
    screen.drawString(sel ? String("< ") + it.names[*it.v] + " >" : String(it.names[*it.v]), W - 8, y + 12);
  }
}

void drawScreen() {
  static uint32_t last = 0;
  const uint32_t now = millis();
  if (now - last < 50) return;  // 20 fps is plenty
  last = now;
  if (helpOpen) { drawHelp(); screen.pushSprite(0, 0); return; }
  if (menuOpen) { drawMenu(); screen.pushSprite(0, 0); return; }
  const int W = screen.width(), H = screen.height();
  screen.fillScreen(TFT_BLACK);

  // State banner
  uint16_t bg;
  String state;
  if (!radioOk) { bg = TFT_RED; state = "Radio failed"; }
  else if (testSweep) { bg = TFT_MAGENTA; state = "Test sweep"; }
  else if (paused) { bg = TFT_RED; state = "PAUSED"; }
  else if (radio.pairing()) { bg = TFT_BLUE; state = radio.paired() ? "Pairing " + String(radio.pairingLeftMs() / 1000) + "s" : "Pair a sensor"; }
  else if (live && mouse && holdPaused) { bg = 0xA000; state = "Mouse paused"; }
  else if (live) { bg = 0x0400; state = mouse ? "Mouse live" : "Live"; }
  else { bg = 0xC300; state = "No sensor"; }
  screen.fillRect(0, 0, W, 30, bg);
  screen.setFont(&fonts::FreeSansBold12pt7b);
  screen.setTextColor(TFT_WHITE);
  screen.setTextDatum(middle_left);
  screen.drawString(state, 8, 15);
  StatusPacket s;
  if (radio.status(s)) {
    String who = String(s.name);
    if (s.battery <= 100) who += " " + String(s.battery) + "%";
    screen.setFont(&fonts::FreeSans9pt7b);
    screen.setTextDatum(middle_right);
    screen.drawString(who, W - 6, 15);
  }

  // Left / right only: a bar, like the watch. 4 ways and PC mouse: a square with a dot, like the watch.
  const bool pad = mouse || !set.steerOnly;
  auto pctOf = [](int v) { return (int)lroundf(abs(v) * 100 / 127.0f); };
  static const char* HATS[] = {"up", "", "right", "", "down", "", "left", ""};
  if (!pad) {
    const int bx = 6, bw = W - 12, by = 38, bh = 30, cx = bx + bw / 2;
    screen.fillRoundRect(bx, by, bw, bh, 8, C_CARD);
    const int px = cx + (int)lroundf(outX / 127.0f * (bw / 2 - 4));
    const uint16_t barCol = abs(outX) >= 120 ? C_YELLOW : C_ACCENT;
    if (px > cx) screen.fillRoundRect(cx, by + 4, px - cx, bh - 8, 4, barCol);
    else if (px < cx) screen.fillRoundRect(px, by + 4, cx - px, bh - 8, 4, barCol);
    screen.fillRect(cx - 1, by - 3, 3, bh + 6, TFT_WHITE);
    String dir = outX < -2 ? "Left " + String(pctOf(outX)) + "%" : outX > 2 ? "Right " + String(pctOf(outX)) + "%" : String("Centre");
    if (outHat < 8 && HATS[outHat][0]) dir += String("  (d-pad)");
    screen.setFont(&fonts::FreeSansBold12pt7b);
    screen.setTextColor(TFT_WHITE);
    screen.setTextDatum(top_center);
    screen.drawString(dir, W / 2, 74);
    screen.setFont(&fonts::FreeSans9pt7b);
    screen.setTextColor(C_DIM);
    String line = "Sens " + String(GAINS[set.gainIdx]) + "%   " + OUT_NAMES[set.output] + "   left/right";
    if (set.invert) line += "   inverted";
    screen.drawString(line, W / 2, 98);
  } else {
    // the square: the dot is where the stick (or pointer) is being pushed
    const int s = 94, x0 = 6, y0 = 36, cx = x0 + s / 2, cy = y0 + s / 2;
    screen.fillRoundRect(x0, y0, s, s, 10, C_CARD);
    screen.drawFastHLine(x0 + 6, cy, s - 12, 0x4A69);
    screen.drawFastVLine(cx, y0 + 6, s - 12, 0x4A69);
    const int dx = cx + (int)lroundf(outX / 127.0f * (s / 2 - 10)), dy = cy + (int)lroundf(outY / 127.0f * (s / 2 - 10));
    const bool full = abs(outX) >= 120 || abs(outY) >= 120;
    const bool clicking = mouse && outButtons;
    screen.fillCircle(dx, dy, 8, clicking ? (uint16_t)TFT_GREEN : full ? C_YELLOW : C_ACCENT);
    if (mouse && dwellProgress > 0.05f) screen.fillArc(dx, dy, 13, 11, -90, -90 + 360 * dwellProgress, TFT_GREEN);  // dwell filling up
    // the words, to the right
    const int tx = 110;
    screen.setTextDatum(top_left);
    screen.setTextColor(TFT_WHITE);
    if (abs(outX) <= 2 && abs(outY) <= 2) {
      screen.setFont(&fonts::FreeSansBold12pt7b);
      screen.drawString("Centre", tx, 40);
    } else {
      screen.setFont(&fonts::FreeSansBold9pt7b);
      if (abs(outX) > 2) screen.drawString(String(outX < 0 ? "Left " : "Right ") + pctOf(outX) + "%", tx, 38);
      if (abs(outY) > 2) screen.drawString(String(outY < 0 ? "Up " : "Down ") + pctOf(outY) + "%", tx, abs(outX) > 2 ? 58 : 38);
    }
    screen.setFont(&fonts::FreeSans9pt7b);
    if (clicking) { screen.setTextColor(TFT_GREEN); screen.drawString((outButtons & MOUSE_RIGHT) ? "right click" : "click", tx, 78); }
    else if (mouse && clutching) { screen.setTextColor(C_YELLOW); screen.drawString("clutch", tx, 78); }
    else if (!mouse && outHat < 8 && HATS[outHat][0]) { screen.setTextColor(C_DIM); screen.drawString(String("d-pad ") + HATS[outHat], tx, 78); }
    screen.setTextColor(C_DIM);
    if (mouse) {
      screen.drawString(set.speedX == set.speedY ? String("Speed ") + MSPEEDS[set.speedX] + "%"
                                                 : String(MSPEEDS[set.speedX]) + "% / " + MSPEEDS[set.speedY] + "%", tx, 96);
      screen.drawString(String(set.follow ? "Follow" : set.four ? "Joy, 4 only" : "Joystick") + (set.dwellIdx ? ", dwell" : ""), tx, 113);
    } else {
      screen.drawString("Sens " + String(GAINS[set.gainIdx]) + "%", tx, 96);
      screen.drawString(String(set.output == OUT_STICK ? "Stick" : set.output == OUT_DPAD ? "D-pad" : "Both") + ", 4 ways", tx, 113);
    }
  }

  // Footer: the last key or a warning (across the bottom), else a hint
  String msg;
  uint16_t msgCol = C_YELLOW;
  if (now - lastKeyAt < 2000) msg = lastKey;
  else if (!mouse && ignoredYAt && now - ignoredYAt < 1500) msg = "Up/down ignored: S for 4 ways";
  else if (mouse && set.follow && live && !radio.sendsMouse()) msg = "Follow needs an XPlus sensor";
  if (msg.length()) {
    screen.fillRect(0, H - 20, W, 20, TFT_BLACK);
    screen.setFont(&fonts::FreeSansBold9pt7b);
    screen.setTextColor(msgCol);
    screen.setTextDatum(bottom_center);
    screen.drawString(msg, W / 2, H - 1);
  } else if (!pad) {
    screen.setFont(&fonts::FreeSans9pt7b);
    screen.setTextColor(0x632C);
    screen.setTextDatum(bottom_center);
    screen.drawString("H help    Enter settings", W / 2, H - 1);
  }
  screen.pushSprite(0, 0);
}

// ============================== setup / loop ==============================
void setup() {
  USB.usbPower(100);  // what the XAC's ports give without its supply
  Serial.begin(115200);
  // The core restarts into download mode on esptool's DTR/RTS pattern or a 1200-baud open. Opening
  // and closing the port from a PC did exactly that (tested 2 Dec 2026), leaving the receiver dead
  // until unplugged. So that's off; uploads send BOOTLOADER first (tools/xp.ps1 does).
  Serial.enableReboot(false);
  if (gamepad) gamepad->begin();
  if (mouse) mouse->begin();

  auto cfg = M5.config();
  cfg.internal_spk = false;  // power: no speaker, mic or IMU
  cfg.internal_mic = false;
  cfg.internal_imu = false;
  M5Cardputer.begin(cfg, true);
  prefs.begin("dongle", false);
  loadSettings();
  // Landscape, whichever way the panel is set up: pick the first rotation that is wider than tall.
  if (set.rotation > 3) {
    for (uint8_t r : {1, 3, 0, 2}) {
      M5Cardputer.Display.setRotation(r);
      if (M5Cardputer.Display.width() > M5Cardputer.Display.height()) { set.rotation = r; break; }
    }
    saveSettings();
  }
  M5Cardputer.Display.setBrightness(80);
  screen.setColorDepth(16);
  applyRotation();

  // Start the radio a moment after power-up, so a power problem shows on screen first.
  screen.fillScreen(TFT_BLACK);
  screen.setFont(&fonts::FreeSansBold12pt7b);
  screen.setTextColor(C_ACCENT);
  screen.setTextDatum(middle_center);
  screen.drawString(mouse ? "XPlus: PC mouse" : "XPlus: Xbox gamepad", screen.width() / 2, screen.height() / 2 - 12);
  screen.setFont(&fonts::FreeSans9pt7b);
  screen.setTextColor(C_DIM);
  screen.drawString("starting the radio...", screen.width() / 2, screen.height() / 2 + 16);
  screen.pushSprite(0, 0);
  delay(1000);
  radioOk = radio.begin(60);
  setupWatchdog();
  xTaskCreatePinnedToCore(reportTask, "report", 6144, nullptr, 5, nullptr, 0);
}

void loop() {
  esp_task_wdt_reset();
  M5Cardputer.update();
  handleKeys();
  handleSerial();
  drawScreen();
  delay(5);
}
