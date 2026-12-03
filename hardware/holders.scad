// XPlus holders, for 3D printing (PLA or PETG, 0.2 mm layers, no supports needed).
// Render one part:  openscad -D 'part="strap"' -o strap.stl holders.scad
// Parts:
//   strap     StickS3 on a wrist, arm or leg: a 25 mm strap (hook and loop) goes under it
//   head      StickS3 on a headband: wider slots for a 40 mm elastic band, flatter underside
//   grip      a handle: Joystick2 or Unit Key on top (thumb), the StickS3 on its back
//   keybase   Unit Key on the desk as a switch, a wide base that doesn't tip
//   bigcap    a 30 mm round cap for the Unit Key (its switch takes standard keycaps)
// The StickS3 has a magnetic back: each StickS3 holder has a pocket for a 10 x 2 mm disc. Use a
// steel disc (always attracts), or a magnet the right way up (try it before gluing).
// Sizes from M5Stack: StickS3 48 x 24 x 15 mm; Unit Joystick2 40 x 24 x 23.9; Unit Key 40 x 24 x 24.3.
// Low lips hold the parts so the buttons, screen and ports stay clear. Print one and check the fit:
// `fit` adds clearance all round.

part = "strap";
fit = 0.4;            // clearance each side (mm); more if it's tight
$fn = 64;

STICK = [48, 24];     // StickS3 footprint (length, width)
UNIT = [40, 24];      // Joystick2 / Unit Key footprint
MAG = [10.4, 2.2];    // magnet or steel disc pocket (diameter, depth)

// ---------- helpers ----------
module rbox(s, r = 3) {  // a box with rounded vertical edges
  hull() for (x = [r, s[0] - r], y = [r, s[1] - r]) translate([x, y, 0]) cylinder(r = r, h = s[2]);
}
// A tray: floor `t`, lips `lip` high and `wall` thick round an inside of `in`; the two short ends
// open (`openEnds`), so cables and the ends' ports are clear.
module tray(in, t, lip, wall = 2, openEnds = true) {
  o = [in[0] + 2 * wall, in[1] + 2 * wall];
  difference() {
    rbox([o[0], o[1], t + lip], 3);
    translate([wall, wall, t]) cube([in[0], in[1], lip + 1]);
    if (openEnds) for (x = [-1, o[0] - wall - 1]) translate([x, wall + 3, t]) cube([wall + 2, in[1] - 6, lip + 1]);
  }
}

// ---------- StickS3 on a strap ----------
// strapW: strap width; slots go through either side of the tray; under: the hollow that sits on the arm.
module strapPlate(strapW = 26, strapT = 3.5, side = 9, under = 2) {
  in = [STICK[0] + 2 * fit, STICK[1] + 2 * fit];
  len = max(in[0] + 4, strapW + 8);
  w = in[1] + 4 + 2 * side;
  t = 4;
  difference() {
    union() {
      translate([0, 0, 0]) rbox([len, w, t], 4);
      translate([(len - in[0] - 4) / 2, side, 0]) tray(in, t, 3);
    }
    // strap slots, one each side
    for (y = [side / 2 - strapT / 2 - 0.5, w - side / 2 - strapT / 2 + 0.5])
      translate([(len - strapW) / 2, y, -1]) cube([strapW, strapT, t + 2]);
    // the hollow underneath (a short bridge when printing)
    translate([-1, side + 2, -0.01]) cube([len + 2, in[1], under]);
    // magnet pocket, from the top of the floor
    translate([len / 2, w / 2, t - MAG[1]]) cylinder(d = MAG[0], h = MAG[1] + 1);
  }
}

// ---------- the grip ----------
module grip(d = 32, h = 95) {
  uin = [UNIT[0] + 2 * fit, UNIT[1] + 2 * fit];
  sin = [STICK[0] + 2 * fit, STICK[1] + 2 * fit];
  top = [uin[0] + 4, uin[1] + 4];
  difference() {
    union() {
      // handle, with a flat back for the StickS3
      intersection() {
        cylinder(d = d, h = h);
        translate([-d, -d / 2 + 2, -1]) cube([2 * d, d, h + 2]);
      }
      // neck to the unit's tray
      hull() {
        translate([0, 0, h - 12]) cylinder(d = d, h = 1);
        translate([-top[0] / 2, -top[1] / 2, h]) rbox([top[0], top[1], 4], 3);
      }
      // unit tray on top: lips 7 mm, one short end open for the cable
      translate([-top[0] / 2, -top[1] / 2, h]) difference() {
        rbox([top[0], top[1], 4 + 7], 3);
        translate([2, 2, 4]) cube([uin[0], uin[1], 10]);
        translate([top[0] - 3, 5, 4]) cube([4, uin[1] - 6, 10]);  // cable end
      }
      // StickS3 tray on the flat back, screen outwards, lips 3 mm, USB end at the bottom
      translate([-sin[1] / 2 - 2, -d / 2 + 2, 12]) rotate([90, 0, 0]) rotate([0, 0, 90]) translate([0, -sin[1] - 4, 0])
        tray(sin, 0.01, 3);
    }
    // magnet pocket under the StickS3
    translate([0, -d / 2 + 2 + 0.01, 12 + sin[0] / 2 + 2]) rotate([-90, 0, 0]) cylinder(d = MAG[0], h = MAG[1]);
    // cable groove from the unit down the side
    translate([top[0] / 2 - 4, -3, h - 40]) cube([6, 6, 60]);
    // finger grooves on the front
    for (z = [22, 42, 62]) translate([0, d / 2 + 6, z]) rotate([0, 90, 0]) cylinder(r = 8, h = d + 2, center = true);
  }
}

// ---------- Unit Key on the desk ----------
module keybase() {
  uin = [UNIT[0] + 2 * fit, UNIT[1] + 2 * fit];
  b = [80, 64, 4];
  difference() {
    union() {
      rbox(b, 6);
      translate([(b[0] - uin[0] - 4) / 2, (b[1] - uin[1] - 4) / 2, 0]) difference() {
        rbox([uin[0] + 4, uin[1] + 4, b[2] + 8], 3);
        translate([2, 2, b[2]]) cube([uin[0], uin[1], 10]);
        translate([uin[0] + 1, 5, b[2]]) cube([4, uin[1] - 6, 10]);  // cable end
      }
    }
    // four 10 mm rubber feet
    for (x = [10, b[0] - 10], y = [10, b[1] - 10]) translate([x, y, -0.01]) cylinder(d = 10.5, h = 1);
    // cable channel to the edge
    translate([(b[0] + uin[0]) / 2 + 2, b[1] / 2 - 3, b[2] - 2]) cube([b[0], 6, 3]);
  }
}

// ---------- a big cap for the Unit Key (standard cross stem) ----------
module bigcap(d = 30, top = 3, riser = 6) {
  // printed upside down: the top face on the bed
  cylinder(d = d, h = top);
  translate([0, 0, top - 0.01]) difference() {
    cylinder(d = 5.6, h = riser + 4);
    translate([0, 0, riser]) {
      cube([4.2, 1.35, 9], center = true);
      cube([1.35, 4.2, 9], center = true);
    }
  }
}

if (part == "strap") strapPlate();
if (part == "head") strapPlate(strapW = 41, strapT = 3, side = 8, under = 1);
if (part == "grip") grip();
if (part == "keybase") keybase();
if (part == "bigcap") bigcap();
