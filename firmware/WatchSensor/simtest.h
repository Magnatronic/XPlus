// SIMTEST: checks MotionSteer with made-up sensor readings for known movements, on the real
// chip and compiler. Serial command SIMTEST prints one line per check and PASS/FAIL.
// It uses its own MotionSteer, so the live steering is untouched.
#pragma once
#include <MotionSteer.h>

namespace simtest {
using namespace xlink;

inline V3 rotv(Quat q, V3 v) {  // rotate v by q
  Quat p; p.w = 0; p.x = v.x; p.y = v.y; p.z = v.z;
  const Quat r = qmul(qmul(q, p), qconj(q));
  return v3m(r.x, r.y, r.z);
}
inline Quat axisAngle(V3 k, float deg) {
  const float n = len3(k), a = deg * 0.01745329f / 2;
  Quat q; q.w = cosf(a); q.x = k.x / n * sinf(a); q.y = k.y / n * sinf(a); q.z = k.z / n * sinf(a);
  return q;
}

// A simulated sensor: starts at orientation r0 (body -> world), rotates about body axis k.
struct Sim {
  MotionSteer* m;
  Quat r0;
  V3 k;
  float angle = 0;           // degrees about k
  float biasDps = 0;         // gyro error added to the axis
  float shakeG = 0, shakeHz = 5, t = 0;
  void step(float targetDeg, float dt) {  // move towards targetDeg at up to 90 deg/s
    const float maxStep = 90 * dt;
    const float d = constrain(targetDeg - angle, -maxStep, maxStep);
    angle += d;
    t += dt;
    const float rate = d / dt;
    const V3 kn = k * (1.0f / len3(k));
    const V3 gyro = kn * rate + v3m(biasDps, biasDps * 0.5f, 0);
    const Quat r = qmul(r0, axisAngle(k, angle));  // body -> world now
    V3 up = rotv(qconj(r), v3m(0, 0, 1));            // gravity "up" in the body frame
    if (shakeG > 0) up = up + v3m(shakeG * sinf(6.2832f * shakeHz * t), 0, 0);  // the arm being jiggled
    m->feed(gyro.x, gyro.y, gyro.z, up.x, up.y, up.z, dt);
  }
  void hold(float deg, float secs) { for (float s = 0; s < secs; s += 0.004f) step(deg, 0.004f); }
};

inline int fails = 0;
inline void check(bool ok, const char* what, float v) {
  Serial.printf("@SIM %s  %s  (%.3f)\n", ok ? "PASS" : "FAIL", what, v);
  if (!ok) fails++;
}

// Calibrate: rest, then left and right (and up/down for 4 directions, about axis k2).
inline void calibrate(Sim& s, float leftDeg, float rightDeg, bool four = false, Sim* s2 = nullptr) {
  s.m->startCal(four);
  s.hold(0, 2.5f);
  s.hold(leftDeg, 1.5f); s.hold(0, 1.5f);
  s.hold(rightDeg, 1.5f); s.hold(0, 1.5f);
  if (four && s2) { s2->angle = 0; s2->hold(-25, 1.5f); s2->hold(0, 1.5f); s2->hold(25, 1.5f); s2->hold(0, 1.5f); }
}

inline void run() {
  fails = 0;
  // 1. A forearm twist: the watch starts tipped 30 deg, twists about its own x axis.
  {
    MotionSteer m;
    m.set.dead = 0.10f; m.set.full = 0.70f; m.set.curve = 1.0f;
    Sim s{&m, axisAngle(v3m(0, 1, 0), 30), v3m(1, 0, 0)};
    s.hold(0, 1.0f);
    calibrate(s, -40, 35);
    check(m.step() == MotionSteer::DONE, "twist: calibration finished", m.step());
    m.ackDone();
    s.hold(0, 1.0f);   check(fabsf(m.outX()) < 0.01f, "twist: rest = centre", m.outX());
    check(MotionSteer::angleDeg(m.gravity(), m.restGravity()) < 3, "worn: at rest = as calibrated",
          MotionSteer::angleDeg(m.gravity(), m.restGravity()));
    s.hold(35, 1.0f);  check(m.outX() > 0.99f, "twist: full right", m.outX());
    check(MotionSteer::angleDeg(m.gravity(), m.restGravity()) > 25, "worn: turned 35 deg = more than 25",
          MotionSteer::angleDeg(m.gravity(), m.restGravity()));
    s.hold(-40, 1.0f); check(m.outX() < -0.99f, "twist: full left", m.outX());
    s.hold(12, 1.0f);  check(m.outX() > 0.2f && m.outX() < 0.5f, "twist: part right is part output", m.outX());
    // Follow (mouse): turning 20 deg towards a 35 deg calibrated right = 20/35 of a movement; back = the same back
    {
      float fx, fy;
      s.hold(0, 1.0f); m.takeFollow(fx, fy);
      s.hold(20, 1.0f); m.takeFollow(fx, fy);
      check(fabsf(fx - 20.0f / 37.5f) < 0.1f, "follow: 20 deg turn moves the pointer the right amount", fx);
      s.hold(0, 1.0f); m.takeFollow(fx, fy);
      check(fabsf(fx + 20.0f / 37.5f) < 0.1f, "follow: turning back moves it back", fx);
      s.hold(0, 2.0f); m.takeFollow(fx, fy);
      check(fabsf(fx) < 0.01f, "follow: still = no movement", fx);
      // tremor: a 0.4 deg, 8 Hz wobble while holding still moves the pointer (almost) nowhere
      float pos = 0, worstF = 0;  // how far the pointer wanders (1 = a whole learnt movement, ~950 px)
      for (int i = 0; i < 750; i++) { s.step(0.4f * sinf(i * 0.004f * 6.2832f * 8), 0.004f); m.takeFollow(fx, fy); pos += fx; worstF = max(worstF, fabsf(pos)); }
      check(worstF < 0.005f, "follow: a small tremor wanders under 5 px", worstF);
    }
    s.hold(0, 1.0f);
    // shaking (0.25 g at 5 Hz) while still: the output should stay in the middle
    s.shakeG = 0.25f;
    float worst = 0;
    for (int i = 0; i < 500; i++) { s.step(0, 0.004f); worst = max(worst, fabsf(m.outX())); }
    s.shakeG = 0;
    check(worst < 0.05f, "twist: shaking while still stays centred", worst);
  }
  // 2. Pointing: a turn about the vertical (gravity can't see it), held in the hand.
  {
    MotionSteer m;
    m.set.dead = 0.10f; m.set.full = 0.70f; m.set.curve = 1.0f;
    Sim s{&m, axisAngle(v3m(1, 0, 0), 10), v3m(0, 0, 1)};
    // the axis must be vertical in the world: rotate (0,0,1) back into the body frame
    s.k = rotv(qconj(s.r0), v3m(0, 0, 1));
    s.hold(0, 1.0f);
    calibrate(s, -30, 30);
    check(m.step() == MotionSteer::DONE, "point: calibration finished", m.step());
    m.ackDone();
    s.hold(30, 1.0f);  check(m.outX() > 0.99f, "point: full right", m.outX());
    s.hold(-30, 1.0f); check(m.outX() < -0.99f, "point: full left", m.outX());
    s.hold(10, 2.0f);
    const float a = m.outX();
    s.hold(10, 10.0f);
    check(fabsf(m.outX() - a) < 0.05f, "point: holding a turn for 10 s doesn't fade", m.outX() - a);
    // drift: a gyro error of 0.5 deg/s while resting for 30 s
    s.hold(0, 2.0f);
    s.biasDps = 0.5f;
    float worst = 0;
    for (int i = 0; i < 7500; i++) { s.step(0, 0.004f); if (i > 2500) worst = max(worst, fabsf(m.outX())); }
    s.biasDps = 0;
    check(worst < 0.05f, "point: gyro drift while resting stays centred", worst);
  }
  // 3. Four directions: twist for left/right, tip for up/down.
  {
    MotionSteer m;
    m.set.dead = 0.10f; m.set.full = 0.70f; m.set.curve = 1.0f; m.set.fourWay = true;
    Sim s{&m, axisAngle(v3m(0, 1, 0), 20), v3m(1, 0, 0)};
    Sim s2{&m, s.r0, v3m(0, 1, 0)};
    s.hold(0, 1.0f);
    calibrate(s, -35, 35, true, &s2);
    check(m.step() == MotionSteer::DONE && m.cal.fourWay, "4-way: calibration finished with up/down", m.cal.fourWay);
    m.ackDone();
    s2.hold(25, 1.0f); check(m.outY() > 0.99f && fabsf(m.outX()) < 0.1f, "4-way: full down, no left/right", m.outY());
    s2.hold(-25, 1.0f); check(m.outY() < -0.99f, "4-way: full up", m.outY());
    s2.hold(0, 1.0f);  check(fabsf(m.outY()) < 0.01f, "4-way: back to centre", m.outY());
    // Follow up/down: 20 deg down of a 25 deg calibrated down = 20/25 of a movement, as left/right does
    float fx, fy;
    m.takeFollow(fx, fy); s2.hold(20, 1.0f); m.takeFollow(fx, fy);
    check(fabsf(fy - 20.0f / 25.0f) < 0.1f, "follow: 20 deg down moves the pointer the right amount", fy);
    s2.hold(0, 1.0f);
  }
  Serial.printf("@SIM %s (%d failed)\n", fails ? "FAIL" : "ALL PASS", fails);
}

}  // namespace simtest
