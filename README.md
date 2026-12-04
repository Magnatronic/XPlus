# XPlus

Steering for Xbox racing games with a small movement, such as tipping a wrist, turning the head or pointing a hand.
A motion sensor steers through the Xbox Adaptive Controller (XAC); a helper can join through Copilot. The receiver
can also be a PC mouse.

**Practice page and help:** https://magnatronic.github.io/XPlus/ (Chrome or Edge).

```
 sensor (worn)              receiver (in the XAC's USB port)
 WatchSensor ─┐
 StickSensor ─┴ESP-NOW──▶ CardputerDongle ──USB gamepad──▶ XAC ──▶ Xbox
                                          └─USB mouse────▶ PC
```

Every sensor sends the same `XPlusLink` packets, so any sensor works with any receiver.

## Folders

| Folder | What |
| --- | --- |
| `firmware/lib/XPlusLink` | Shared by every sketch: the packets and pairing (`XPlusLink.h`, `XPlusRadio.h`), the XAC gamepad report (`XacGamepad.h`), motion steering for any movement (`MotionSteer.h`: gyro + accelerometer), its self-test (`MotionSimTest.h`) |
| `firmware/CardputerDongle` | Cardputer ADV receiver: an Xbox gamepad for the XAC, or a PC mouse (M); status screen, staff keys |
| `firmware/WatchSensor` | Waveshare ESP32-S3-Touch-AMOLED-2.06 watch as a steering sensor (also sends Follow mouse movement); SIMTEST = on-device motion self-test |
| `firmware/StickSensor` | M5Stack StickS3 as a steering sensor, like the watch with two buttons; a Unit Joystick2 or Unit ToF4M (distance) on Grove can steer, a Unit Key is a button |
| `hardware/fusion/XPlusHolders` | 3D-printed holders, a parametric Fusion 360 script (Scripts and Add-Ins → + → this folder → Run; then Change Parameters): StickS3 strap and headband plates, two hand grips for a unit (on top, or in line with the StickS3), a remote (StickS3 and Key end to end), a desk base, a big cap for the Key, a clip for a Buff or fabric headband, and a saddle for a Buff rolled into a band |
| `web/index.html` | Practice page: seven games, a steering check, CSV results. Open it in Chrome or Edge |
| `web/help.html` | Help for staff: start a session, something's wrong, a printable key card, then more detail and set-up (collapsed) |
| `tools/xp.ps1` | Set up, build, flash, monitor |
| `tools/cmd.ps1` | Send serial commands to a device: `.\tools\cmd.ps1 COM15 INFO` |
| `tools/joytest.ps1` | End-to-end check of a receiver through Windows' joystick API |
| `tools/xactest.ps1` | Watches the Xbox controllers on this PC (XInput) and reports what moved: for a receiver in the Adaptive Controller |
| `tools/mousetest.ps1` | End-to-end check of PC mouse mode (moves the pointer briefly), then back to gamepad |

## Building and flashing

Uses the arduino-cli inside the Arduino IDE 2.x and the ESP32 core 3.3.12 the IDE already has. XPlus keeps its own
libraries in `firmware/.arduino`, at pinned versions, so it never changes the libraries other projects build
with.

```powershell
.\tools\xp.ps1 setup                           # once: installs the pinned libraries
.\tools\xp.ps1 build                           # builds every sketch
.\tools\xp.ps1 ports                           # which COM port is which board
.\tools\xp.ps1 upload CardputerDongle COM7     # build and flash
.\tools\xp.ps1 monitor COM7                    # serial; type INFO
```

(If PowerShell refuses to run the script: `powershell -ExecutionPolicy Bypass -File .\tools\xp.ps1 build`.)

- **Cardputer:** USB mode is TinyUSB (it's a gamepad). Opening its serial port never resets it (that's switched
  off, so a laptop can't knock it out mid-session); `xp.ps1 upload` sends it `BOOTLOADER` first. If an upload
  still can't find it, hold **G0** while plugging it in, flash, then press reset.
- **Checking a receiver:** `.\tools\joytest.ps1 COM11` runs its test sweep and reads the gamepad through Windows'
  joystick API (as joy.cpl does): stick, d-pad, centring, and staying connected.
- **Watch:** built as *ESP32S3 Dev Module* with Waveshare's settings (16 MB flash, OPI PSRAM); `sketch.yaml` has them.
- Board settings live in each sketch's `sketch.yaml`. Library versions live in `tools/xp.ps1`; change one only on
  purpose and retest everything.

## Using it

The full guide is `web/help.html` (also linked from the practice page). In short:

**Pairing (once):** on the Cardputer press **P**; on the watch *Settings → page 2 → Pair* (or hold its side button 6 s);
on the StickS3 hold B for Settings, then the *Pair* row. The Cardputer remembers up to 4 sensors and follows whichever
is talking; if two are on it keeps the one it has until that goes quiet, and a known sensor's own Pair swaps to it at once.

**The StickS3:** A (front) press = pause/go, hold 2 s = calibrate; B (side) press = Centre, hold 1 s = Settings
(A change, B next, hold B done). The watch's settings, plus *Front button* (A as a gamepad button when held in the
hand) and *Unit button*. On its Grove port (plug in before switching on): a Unit Key is a gamepad button; a Unit
Joystick2 can steer (*Steer with: Joystick*); a Unit ToF4M steers by distance (*Steer with: Distance*; e.g. a knee
moving side to side, the sensor fixed beside it; calibrate: still, left and hold, right and hold). With either, a Key
goes on the Hat header (GND pin 1, 5V pin 15, key G5 pin 2, light G6 pin 6), not a Grove hub (the Key would block the
I2C). Serial `TOF` shows its readings. To flash it the first time (or if
an upload can't find it), hold its power button while plugging in USB, flash, then switch it off and on.

**Head camera (`web/head.html`, a test):** MediaPipe Face Landmarker tracks head turn or tilt through the device's
camera. *Connect stick* (Web Serial) sends `CAM <x>` about 30 times a second to a StickS3 (1.2.0+) on USB, which
steers with it instead of its own movement and sends it by radio like any sensor; it centres if nothing arrives
for 0.4 s, B prints `@CENTRE` (the page recentres), `CAM OFF` or a restart ends it. The page also broadcasts on
`BroadcastChannel("xplus-head")`, so the practice page steers with the head while it's tracking. *Keep on top*
(Document Picture-in-Picture) keeps tracking running when the page is hidden.
The Cardputer shows **Live** when packets arrive.

**The watch:** choose *Worn on* (wrist or arm, head, leg or foot, body, held in hand) and *Directions* (left/right or 4),
then *Calibrate*: keep still, then each direction as far as is comfortable and back. Any movement works (twist, tip,
point, turn): `MotionSteer` uses the gyro and accelerometer and learns it. Taps to use; the main screen locks after 20 s
untouched (hold 1 s to unlock). Held in hand, the screen is a gamepad button. At start-up it checks it's worn as at
the last calibration (tilted over 25 deg: *Worn differently: Calibrate?* until Calibrate or Centre).

**The Cardputer:** **M M** switches Xbox gamepad / PC mouse (it restarts). Gamepad: Space pause, -/= sensitivity,
I invert, O stick/d-pad/both, S left-right only / 4 ways, T test sweep. Mouse: F Follow/Joystick, D dwell time,
-/= both speeds, J/U up/down speed. **Enter** = settings screen (; . choose, , / change). P pair, R turn screen, H help (paged).
PC mouse helpers: hold to pause (2 s; a short press clicks on release), clutch,
freeze on click (0.3 s), double-click help, dwell time and area, separate left/right and up/down speeds, 4 only.

**Practice page:** plug the receiver (or the XAC) into a PC, open the page (link above, or `web/index.html`) in Chrome or Edge, press a key on it.
Seven games (Kart Road, Bat and Bricks, Fruit Catch, Target Practice, Maze, Menu Trainer, Bubble Pop), Check steering,
Results (CSV). `index.html?selftest` plays every game automatically; `?demo=<game>` leaves one on screen.

**Checks after changing firmware:** watch `.\tools\cmd.ps1 COM15 -Wait 3500 SIMTEST` (motion maths, 22 checks;
the StickS3 runs the same checks on its own port);
receiver `.\tools\joytest.ps1 COM11` (gamepad through Windows) and `.\tools\mousetest.ps1 COM11` (mouse and every click helper, through a made-up sensor; clicks land
only in its own test window);
through the Adaptive Controller `.\tools\xactest.ps1` (XInput) while pressing T on the Cardputer.

## Power

Without its own 5 V 2 A barrel supply, the XAC's USB ports give 100 mA. Starting Wi-Fi then resets an ESP32
receiver over and over (tested 28 Oct 2026). Use the XAC's barrel supply (centre-positive, a good
brand) or a USB Y cable (data to the XAC, power from a charger).

## Compatibility rule

Every device uses `XPlusLink.h` byte for byte. If a packet ever has to change, change every sensor and receiver
together and bump `VERSION`.
