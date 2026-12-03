// Types used by function signatures in WatchSensor.ino. They live in a header because the
// Arduino build puts generated prototypes above everything in the .ino, before its own types.
#pragma once
struct Rect {
  int x, y, w, h;
  bool in(int px, int py) const { return px >= x && px < x + w && py >= y && py < y + h; }
};
