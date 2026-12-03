// XPlusLink - the wireless link every XPlus sensor and receiver shares.
//
// Every sensor and receiver uses these packets byte for byte, so any sensor works with any
// receiver. CHANGE NOTHING HERE without changing every device that uses them, and bump VERSION.
//
//   'G' game   sensor -> receiver   8 bytes  sticks and buttons, on change and every 100 ms
//   'P' pair   sensor -> everyone   8 bytes  broadcast while pairing
//   'A' answer receiver -> sensor   8 bytes  "you're mine now" (sent 3 times)
//   'S' status sensor -> receiver  16 bytes  XPlus only: name, battery, state (once a second).
//                                            An older receiver drops it (it takes 8 bytes only).
//   'M' mouse  sensor -> receiver   8 bytes  XPlus only: pointer movement for Follow style (when moving).
//                                            An older receiver drops it (it only takes 'G').
//
// ESP-NOW on Wi-Fi channel 1; no network is joined or made.
#pragma once
#include <Arduino.h>

namespace xlink {

constexpr uint8_t  CHANNEL      = 1;
constexpr uint8_t  VERSION      = 1;
constexpr uint32_t LOST_MS      = 500;   // receiver: nothing for this long = centre, buttons up
constexpr uint32_t KEEPALIVE_MS = 100;   // sensor: resend at least this often
constexpr uint32_t MIN_GAP_MS   = 10;    // sensor: no faster than this
constexpr uint32_t STATUS_MS    = 1000;  // sensor: status this often
constexpr uint32_t PAIR_SEND_MS = 15000; // sensor: broadcast 'P' this long
constexpr uint32_t PAIR_OPEN_MS = 30000; // receiver: accept a new sensor this long

enum : uint8_t { MAGIC_GAME = 'G', MAGIC_PAIR = 'P', MAGIC_ANSWER = 'A', MAGIC_STATUS = 'S', MAGIC_MOUSE = 'M' };

struct __attribute__((packed)) GamePacket {
  uint8_t magic;     // 'G', 'P' or 'A'
  uint8_t version;   // 1
  int8_t lx, ly, rx, ry;  // -127..127, left = negative x, up = negative y
  uint16_t buttons;  // bit 0 = button 1 ... bit 11 = button 12
};
static_assert(sizeof(GamePacket) == 8, "GamePacket must stay 8 bytes");

enum SensorKind : uint8_t { KIND_UNKNOWN = 0, KIND_STICKS3 = 1, KIND_WATCH = 2, KIND_DUALKEY = 3, KIND_ATOM = 4 };
enum StatusFlags : uint8_t {
  ST_PAUSED = 1,      // the sensor is paused (sending centre)
  ST_CALIBRATED = 2,  // it has a calibration
  ST_CHARGING = 4,
};

struct __attribute__((packed)) StatusPacket {
  uint8_t magic;      // 'S'
  uint8_t version;    // 1
  uint8_t kind;       // SensorKind
  uint8_t battery;    // 0-100, 255 = unknown
  uint8_t flags;      // StatusFlags
  char name[11];      // NUL-terminated, e.g. "Watch"
};
static_assert(sizeof(StatusPacket) == 16, "StatusPacket is 16 bytes");

// Pointer movement since the last one, in pixels at 100% speed (Follow style: the pointer moves as
// the sensor moves). The receiver adds them up and scales them by its speed setting.
struct __attribute__((packed)) MousePacket {
  uint8_t magic;      // 'M'
  uint8_t version;    // 1
  int16_t dx, dy;     // right / down positive
  uint8_t buttons;    // the same as the game packet's first 8 buttons
  uint8_t seq;        // counts up (to spot lost packets)
};
static_assert(sizeof(MousePacket) == 8, "MousePacket is 8 bytes");

inline GamePacket centred(uint8_t magic = MAGIC_GAME) { return GamePacket{magic, VERSION, 0, 0, 0, 0, 0}; }

inline int8_t clampAxis(float v) {  // -1..1 -> -127..127
  if (v > 1) v = 1;
  if (v < -1) v = -1;
  return (int8_t)lroundf(v * 127.0f);
}

}  // namespace xlink
