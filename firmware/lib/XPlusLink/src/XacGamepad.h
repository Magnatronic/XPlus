// XacGamepad - a USB gamepad laid out the way the Xbox Adaptive Controller takes it.
// Tested on the XAC, 28 Oct 2026:
// no report ID, X Y Z Rz 0-255 (128 = middle), a hat, 12 buttons = 6 bytes, written flat (one
// collection, no output report) as the ESP32 core's report-map check needs.
// On the XAC: X/Y = left stick, Z/Rz = right stick, hat = d-pad, buttons = as mapped in the
// Xbox Accessories app.
//
// Needs Tools > USB Mode: USB-OTG (TinyUSB). Make the object a global: with USB CDC On Boot,
// USB starts before setup() and the core adds the HID device when the object is made.
#pragma once
#include <Arduino.h>
#include "USB.h"
#include "USBHID.h"

#if ARDUINO_USB_MODE != 0
#error "Set Tools > USB Mode: USB-OTG (TinyUSB) - the gamepad needs it"
#endif

namespace xlink {

static const uint8_t XAC_REPORT_DESC[] = {
  0x05, 0x01, 0x09, 0x04, 0xA1, 0x01,              // Generic Desktop, Joystick, Application
  0x15, 0x00, 0x26, 0xFF, 0x00, 0x35, 0x00, 0x46, 0xFF, 0x00,
  0x75, 0x08, 0x95, 0x04, 0x09, 0x30, 0x09, 0x31, 0x09, 0x32, 0x09, 0x35, 0x81, 0x02,  // X Y Z Rz
  0x25, 0x07, 0x46, 0x3B, 0x01, 0x65, 0x14, 0x75, 0x04, 0x95, 0x01, 0x09, 0x39, 0x81, 0x42,  // hat 0-7, null
  0x65, 0x00, 0x25, 0x01, 0x45, 0x01, 0x75, 0x01, 0x95, 0x0C,
  0x05, 0x09, 0x19, 0x01, 0x29, 0x0C, 0x81, 0x02,  // buttons 1-12
  0xC0
};

enum Hat : uint8_t { HAT_UP = 0, HAT_UP_RIGHT, HAT_RIGHT, HAT_DOWN_RIGHT, HAT_DOWN, HAT_DOWN_LEFT, HAT_LEFT,
                     HAT_UP_LEFT, HAT_CENTRE = 0x0F };

class XacGamepad : public USBHIDDevice {
  USBHID hid;
public:
  XacGamepad() { hid.addDevice(this, sizeof(XAC_REPORT_DESC)); }
  uint16_t _onGetDescriptor(uint8_t* dst) override {
    memcpy(dst, XAC_REPORT_DESC, sizeof(XAC_REPORT_DESC));
    return sizeof(XAC_REPORT_DESC);
  }
  void begin() { hid.begin(); }
  bool ready() { return hid.ready(); }
  // sticks -127..127; hat 0-7 or HAT_CENTRE; button bits 0-11
  bool send(int8_t lx, int8_t ly, int8_t rx, int8_t ry, uint8_t hat, uint16_t buttons) {
    uint8_t r[6] = {(uint8_t)(lx + 128), (uint8_t)(ly + 128), (uint8_t)(rx + 128), (uint8_t)(ry + 128),
                    (uint8_t)((hat & 0x0F) | ((buttons & 0x0F) << 4)), (uint8_t)((buttons >> 4) & 0xFF)};
    return hid.SendReport(0, r, sizeof(r));
  }
};

}  // namespace xlink
