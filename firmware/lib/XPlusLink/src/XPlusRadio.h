// XPlusRadio - ESP-NOW for XPlus sensors (SensorLink) and receivers (ReceiverLink).
//
// Pairing: the sensor broadcasts 'P' for 15 s; a receiver that has no
// sensor, has its pairing window open, or already belongs to this sensor answers 'A' three
// times, and both remember the other's MAC (Preferences namespace "xlink"). A receiver then
// only takes packets from its own sensor.
#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_mac.h>
#include <Preferences.h>
#include "XPlusLink.h"

namespace xlink {

// Wi-Fi for ESP-NOW only: station mode, nothing stored in flash, fixed channel.
// txQuarterDbm: esp_wifi_set_max_tx_power units (0.25 dBm), e.g. 8 = 2 dBm (low power), 60 = 15 dBm.
inline bool startRadio(int8_t txQuarterDbm = 60) {
  esp_event_loop_create_default();  // already made is fine
  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  if (esp_wifi_init(&cfg) != ESP_OK) return false;
  esp_wifi_set_storage(WIFI_STORAGE_RAM);
  esp_wifi_set_mode(WIFI_MODE_STA);
  wifi_country_t country = {};
  memcpy(country.cc, "GB", 3);
  country.schan = 1;
  country.nchan = 13;
  country.max_tx_power = 20;
  country.policy = WIFI_COUNTRY_POLICY_MANUAL;
  esp_wifi_set_country(&country);
  if (esp_wifi_start() != ESP_OK) return false;
  esp_wifi_set_ps(WIFI_PS_NONE);  // lowest delay; these devices are on while in use
  esp_wifi_set_max_tx_power(txQuarterDbm);
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
  return esp_now_init() == ESP_OK;
}

inline void addPeer(const uint8_t* mac) {
  if (esp_now_is_peer_exist(mac)) return;
  esp_now_peer_info_t p = {};
  memcpy(p.peer_addr, mac, 6);
  p.channel = CHANNEL;
  p.ifidx = WIFI_IF_STA;
  esp_now_add_peer(&p);
}

inline String macText(const uint8_t* m) {
  char s[18];
  snprintf(s, sizeof(s), "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
  return String(s);
}

inline String ownMac() {
  uint8_t m[6] = {};
  esp_read_mac(m, ESP_MAC_WIFI_STA);
  return macText(m);
}

static const uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// ---------------------------------------------------------------------------------------------
// Sensor side: sends 'G' (on change, at most every 10 ms, at least every 100 ms) and 'S'.
class SensorLink {
public:
  bool begin(SensorKind kind, const char* name, int8_t txQuarterDbm = 60) {
    self = this;
    kind_ = kind;
    strncpy(status_.name, name, sizeof(status_.name) - 1);
    prefs_.begin("xlink", false);
    havePeer_ = prefs_.getBytes("peer", peer_, 6) == 6;
    radioOk_ = startRadio(txQuarterDbm);
    if (!radioOk_) return false;
    esp_now_register_recv_cb(onRecv);
    esp_now_register_send_cb(onSent);
    addPeer(BROADCAST);
    if (havePeer_) addPeer(peer_);
    return true;
  }

  // Call every loop with what the sensor wants to send now.
  void update(const GamePacket& want, uint8_t battery, uint8_t flags) {
    const uint32_t now = millis();
    if (answered_) {  // a receiver answered our pairing
      portENTER_CRITICAL(&lock_);
      uint8_t m[6];
      memcpy(m, answerMac_, 6);
      answered_ = false;
      portEXIT_CRITICAL(&lock_);
      if (havePeer_ && memcmp(m, peer_, 6)) esp_now_del_peer(peer_);
      memcpy(peer_, m, 6);
      havePeer_ = true;
      prefs_.putBytes("peer", peer_, 6);
      addPeer(peer_);
      pairUntil_ = 0;
    }
    if (pairUntil_) {
      if ((int32_t)(now - pairUntil_) >= 0) pairUntil_ = 0;
      else if (now - lastPair_ >= 200) {
        lastPair_ = now;
        GamePacket p = centred(MAGIC_PAIR);
        esp_now_send(BROADCAST, (const uint8_t*)&p, sizeof(p));
      }
    }
    if (!havePeer_ || !radioOk_) return;
    GamePacket p = want;
    p.magic = MAGIC_GAME;
    p.version = VERSION;
    const bool changed = memcmp(&p, &sent_, sizeof(p)) != 0;
    if ((changed && now - lastSend_ >= MIN_GAP_MS) || now - lastSend_ >= KEEPALIVE_MS) {
      if (esp_now_send(peer_, (const uint8_t*)&p, sizeof(p)) == ESP_OK) sent_ = p;
      lastSend_ = now;
      sends_++;
    }
    if (now - lastStatus_ >= STATUS_MS) {
      lastStatus_ = now;
      status_.magic = MAGIC_STATUS;
      status_.version = VERSION;
      status_.kind = kind_;
      status_.battery = battery;
      status_.flags = flags;
      esp_now_send(peer_, (const uint8_t*)&status_, sizeof(status_));
    }
  }

  void startPairing() { pairUntil_ = millis() + PAIR_SEND_MS; lastPair_ = 0; }
  // Follow-style pointer movement (call from the same task as update()).
  void sendMouse(int16_t dx, int16_t dy, uint8_t buttons) {
    if (!havePeer_ || !radioOk_) return;
    MousePacket m = {MAGIC_MOUSE, VERSION, dx, dy, buttons, mouseSeq_++};
    esp_now_send(peer_, (const uint8_t*)&m, sizeof(m));
  }
  bool pairing() const { return pairUntil_ != 0; }
  bool paired() const { return havePeer_; }
  bool radioOk() const { return radioOk_; }
  // A packet was delivered (the receiver's radio acknowledged it) in the last second.
  bool linkOk() const { return ackAt_ && millis() - ackAt_ < 1000; }
  String peerText() const { return havePeer_ ? macText(peer_) : String(""); }
  uint32_t sends() const { return sends_; }
  void forget() {
    if (havePeer_) esp_now_del_peer(peer_);
    havePeer_ = false;
    prefs_.remove("peer");
  }

private:
  static inline SensorLink* self = nullptr;
  static void onRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    if (!self || len != sizeof(GamePacket) || data[0] != MAGIC_ANSWER || data[1] != VERSION) return;
    if (!self->pairUntil_) return;  // only while we're asking
    portENTER_CRITICAL(&self->lock_);
    memcpy(self->answerMac_, info->src_addr, 6);
    self->answered_ = true;
    portEXIT_CRITICAL(&self->lock_);
  }
  static void onSent(const esp_now_send_info_t* info, esp_now_send_status_t st) {
    if (!self || st != ESP_NOW_SEND_SUCCESS || !info || !self->havePeer_) return;
    if (memcmp(info->des_addr, self->peer_, 6) == 0) self->ackAt_ = millis();
  }

  Preferences prefs_;
  SensorKind kind_ = KIND_UNKNOWN;
  StatusPacket status_ = {};
  bool radioOk_ = false;
  volatile bool havePeer_ = false;
  uint8_t peer_[6] = {};
  portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
  volatile bool answered_ = false;
  uint8_t answerMac_[6] = {};
  volatile uint32_t pairUntil_ = 0;
  uint32_t lastPair_ = 0, lastSend_ = 0, lastStatus_ = 0, sends_ = 0;
  uint8_t mouseSeq_ = 0;
  volatile uint32_t ackAt_ = 0;
  GamePacket sent_ = {0, 0, 0, 0, 0, 0, 0xFFFF};
};

// ---------------------------------------------------------------------------------------------
// Receiver side: remembers up to MAX_SENSORS sensors (a watch and a StickS3, say) and follows one
// at a time, keeping the newest 'G', 'M' and 'S' from it. It changes to another known sensor when
// the one it follows has gone quiet (LOST_MS), or at once when a known sensor asks to pair again
// (the sensor's own Pair, no need for P on the receiver). Pairing a new sensor adds it, and the
// oldest is dropped when the list is full.
class ReceiverLink {
public:
  static constexpr int MAX_SENSORS = 4;

  bool begin(int8_t txQuarterDbm = 60) {
    self = this;
    prefs_.begin("xlink", false);
    uint8_t buf[6 * MAX_SENSORS];
    const size_t n = prefs_.getBytes("sensors", buf, sizeof(buf));
    if (n >= 6 && n % 6 == 0) {
      count_s_ = n / 6;
      memcpy(list_, buf, n);
    } else if (prefs_.getBytes("sensor", buf, 6) == 6) {  // one sensor, from before 1.6
      memcpy(list_[0], buf, 6);
      count_s_ = 1;
    }
    active_ = 0;
    radioOk_ = startRadio(txQuarterDbm);
    if (!radioOk_) return false;
    esp_now_register_recv_cb(onRecv);
    for (int i = 0; i < count_s_; i++) addPeer(list_[i]);
    return true;
  }

  // Call every loop: answers pairing asks.
  void update() {
    const uint32_t now = millis();
    if (pairUntil_ && (int32_t)(now - pairUntil_) >= 0) pairUntil_ = 0;
    if (asked_) {
      uint8_t m[6];
      portENTER_CRITICAL(&lock_);
      memcpy(m, askMac_, 6);
      asked_ = false;
      portEXIT_CRITICAL(&lock_);
      if (pairing() || find(m) >= 0) pairWith(m);
    }
    // packets per second, over the last second
    if (now - rateAt_ >= 1000) {
      portENTER_CRITICAL(&lock_);
      const uint32_t c = count_;
      portEXIT_CRITICAL(&lock_);
      rate_ = c - rateCount_;
      rateCount_ = c;
      rateAt_ = now;
    }
  }

  // The newest game packet, or centred if the sensor has gone quiet. Returns true if live.
  bool latest(GamePacket& out) {
    portENTER_CRITICAL(&lock_);
    out = packet_;
    const uint32_t at = at_, c = count_;
    portEXIT_CRITICAL(&lock_);
    const bool live = c && millis() - at < LOST_MS;
    if (!live) out = centred();
    return live;
  }
  // The newest status (and whether one came in the last 3 s).
  bool status(StatusPacket& out) {
    portENTER_CRITICAL(&lock_);
    out = status_;
    const uint32_t at = statusAt_;
    portEXIT_CRITICAL(&lock_);
    return at && millis() - at < 3000;
  }

  void openPairing() { pairUntil_ = millis() + PAIR_OPEN_MS; }
  // Follow-style pointer movement received since the last call (pixels at 100%).
  void takeMouse(int32_t& dx, int32_t& dy) {
    portENTER_CRITICAL(&lock_);
    dx = mdx_; dy = mdy_; mdx_ = 0; mdy_ = 0;
    portEXIT_CRITICAL(&lock_);
  }
  // The sensor followed now has sent Follow movement (the XPlus watch and StickS3 do).
  bool sendsMouse() const { return mouseAt_ != 0; }
  bool pairing() const { return count_s_ == 0 || pairUntil_; }
  uint32_t pairingLeftMs() const { return pairUntil_ ? pairUntil_ - millis() : 0; }
  bool paired() const { return count_s_ > 0; }
  bool radioOk() const { return radioOk_; }
  uint32_t rate() const { return rate_; }
  uint32_t packets() const { return count_; }
  uint32_t asksHeard() const { return asks_; }
  int sensorCount() const { return count_s_; }
  // The sensor followed now, and all of them ("a, b").
  String sensorText() const { return count_s_ ? macText(list_[active_]) : String(""); }
  String sensorsText() const {
    String s;
    for (int i = 0; i < count_s_; i++) { if (i) s += ", "; s += macText(list_[i]); }
    return s;
  }
  void forget() {
    for (int i = 0; i < count_s_; i++) esp_now_del_peer(list_[i]);
    count_s_ = 0;
    active_ = 0;
    prefs_.remove("sensors");
    prefs_.remove("sensor");
  }

private:
  int find(const uint8_t* m) const {
    for (int i = 0; i < count_s_; i++) if (!memcmp(list_[i], m, 6)) return i;
    return -1;
  }
  void follow(int i) {  // (with lock_ held, or from the Wi-Fi task)
    if (i == active_) return;
    active_ = i;
    packet_ = centred();
    at_ = 0;
    mdx_ = mdy_ = 0;
    mouseAt_ = 0;
    statusAt_ = 0;
  }
  void pairWith(const uint8_t* m) {
    int i = find(m);
    if (i < 0) {  // a new sensor: add it, dropping the oldest if the list is full
      if (count_s_ == MAX_SENSORS) {
        esp_now_del_peer(list_[0]);
        memmove(list_[0], list_[1], 6 * (MAX_SENSORS - 1));
        count_s_--;
      }
      memcpy(list_[count_s_], m, 6);
      i = count_s_++;
      prefs_.putBytes("sensors", list_, 6 * count_s_);
      prefs_.remove("sensor");
      addPeer(m);
    }
    portENTER_CRITICAL(&lock_);
    follow(i);
    portEXIT_CRITICAL(&lock_);
    pairUntil_ = 0;
    GamePacket a = centred(MAGIC_ANSWER);
    for (int k = 0; k < 3; k++) { esp_now_send(m, (const uint8_t*)&a, sizeof(a)); delay(20); }
  }

  static inline ReceiverLink* self = nullptr;
  static void onRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    if (!self || len < 2 || data[1] != VERSION) return;
    if (len == sizeof(GamePacket) && data[0] == MAGIC_PAIR) {
      self->asks_++;
      if (!self->asked_) {
        memcpy(self->askMac_, info->src_addr, 6);
        self->asked_ = true;
      }
      return;
    }
    const int i = self->find(info->src_addr);
    if (i < 0) return;
    portENTER_CRITICAL(&self->lock_);
    if (i != self->active_) {  // another known sensor: follow it only if this one has gone quiet
      if (self->count_ && millis() - self->at_ < LOST_MS) { portEXIT_CRITICAL(&self->lock_); return; }
      self->follow(i);
    }
    if (len == sizeof(GamePacket) && data[0] == MAGIC_GAME) {
      memcpy(&self->packet_, data, sizeof(GamePacket));
      self->at_ = millis();
      self->count_++;
    } else if (len == sizeof(MousePacket) && data[0] == MAGIC_MOUSE) {
      MousePacket m;
      memcpy(&m, data, sizeof(m));
      self->mdx_ += m.dx;
      self->mdy_ += m.dy;
      self->mouseAt_ = millis();
    } else if (len == sizeof(StatusPacket) && data[0] == MAGIC_STATUS) {
      memcpy(&self->status_, data, sizeof(StatusPacket));
      self->status_.name[sizeof(self->status_.name) - 1] = 0;
      self->statusAt_ = millis();
    }
    portEXIT_CRITICAL(&self->lock_);
  }

  Preferences prefs_;
  bool radioOk_ = false;
  uint8_t list_[MAX_SENSORS][6] = {};
  volatile int count_s_ = 0, active_ = 0;
  uint32_t pairUntil_ = 0;
  portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
  GamePacket packet_ = centred();
  StatusPacket status_ = {};
  uint32_t at_ = 0, count_ = 0, statusAt_ = 0;
  int32_t mdx_ = 0, mdy_ = 0;
  uint32_t mouseAt_ = 0;
  uint32_t asks_ = 0;  // a rough count (written in the Wi-Fi task)
  volatile bool asked_ = false;
  uint8_t askMac_[6] = {};
  uint32_t rate_ = 0, rateCount_ = 0, rateAt_ = 0;
};

}  // namespace xlink
