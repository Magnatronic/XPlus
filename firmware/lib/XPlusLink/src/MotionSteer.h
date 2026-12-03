// MotionSteer - turns how a worn or held sensor moves into steering: x (left/right) and,
// optionally, y (up/down), each -1..1.
//
// It tracks the sensor's full orientation from the gyro and accelerometer (a Mahony filter):
// the gyro follows every movement smoothly, whatever the limb is doing, and gravity slowly
// corrects tilt so it never drifts. So any movement works and calibration just learns it:
// a wrist twist or tip, a hand pointing (a turn about the vertical), a knee swinging, a head
// tilt or turn. Left and right (and up and down) can even be different movements.
//
// Calibration: Rest (keep still; also measures the gyro's zero), then as far LEFT as is
// comfortable and back, RIGHT and back, and (with 4 directions) UP and back, DOWN and back.
// Each direction is stored as a rotation from rest. Position = how far along that rotation the
// sensor is; full output at `full` (70%) of the way.
//
// Drift: a turn about the vertical (pointing, a knee swing) can't be checked against gravity,
// so the gyro's zero is re-measured whenever the sensor is still, and while it rests inside the
// dead zone the middle slowly follows it (a few seconds).
#pragma once
#include <Arduino.h>
#include <math.h>

namespace xlink {

struct V3 {
  float x = 0, y = 0, z = 0;
};
inline V3 v3m(float x, float y, float z) { V3 v; v.x = x; v.y = y; v.z = z; return v; }
inline V3 operator+(V3 a, V3 b) { return v3m(a.x + b.x, a.y + b.y, a.z + b.z); }
inline V3 operator-(V3 a, V3 b) { return v3m(a.x - b.x, a.y - b.y, a.z - b.z); }
inline V3 operator*(V3 a, float s) { return v3m(a.x * s, a.y * s, a.z * s); }
inline float dot3(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross3(V3 a, V3 b) { return v3m(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
inline float len3(V3 a) { return sqrtf(dot3(a, a)); }

struct Quat {
  float w = 1, x = 0, y = 0, z = 0;
};
inline Quat qmul(Quat a, Quat b) {
  Quat r;
  r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
  r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
  r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
  r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
  return r;
}
inline Quat qconj(Quat q) { q.x = -q.x; q.y = -q.y; q.z = -q.z; return q; }
inline Quat qnorm(Quat q) {
  const float n = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (n < 1e-9f) return Quat();
  q.w /= n; q.x /= n; q.y /= n; q.z /= n;
  return q;
}
// Rotation vector (axis x angle, radians) of a unit quaternion, the short way round.
inline V3 qlog(Quat q) {
  if (q.w < 0) { q.w = -q.w; q.x = -q.x; q.y = -q.y; q.z = -q.z; }
  const float s = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z);
  if (s < 1e-7f) return v3m(q.x * 2, q.y * 2, q.z * 2);
  const float a = 2 * atan2f(s, q.w);
  return v3m(q.x / s * a, q.y / s * a, q.z / s * a);
}
// Spherical interpolation, small steps (normalised lerp is enough here).
inline Quat qnlerp(Quat a, Quat b, float t) {
  if (a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z < 0) { b.w = -b.w; b.x = -b.x; b.y = -b.y; b.z = -b.z; }
  Quat r;
  r.w = a.w + (b.w - a.w) * t; r.x = a.x + (b.x - a.x) * t; r.y = a.y + (b.y - a.y) * t; r.z = a.z + (b.z - a.z) * t;
  return qnorm(r);
}

// One Euro filter (Casiez, Roussel, Vogel 2012): smooth when slow, quick when fast.
class OneEuroF {
public:
  float filter(float v, float dt, float minCutoff, float beta, float dCutoff = 1.0f) {
    if (!init_ || dt <= 0) { x_ = v; dx_ = 0; init_ = true; return v; }
    const float rawDx = (v - x_) / dt;
    dx_ += alpha(dCutoff, dt) * (rawDx - dx_);
    x_ += alpha(minCutoff + beta * fabsf(dx_), dt) * (v - x_);
    return x_;
  }
  void reset() { init_ = false; }
private:
  static float alpha(float c, float dt) { const float tau = 1.0f / (6.2831853f * c); return 1.0f / (1.0f + tau / dt); }
  float x_ = 0, dx_ = 0;
  bool init_ = false;
};

struct MotionCal {        // saved by the sketch (Preferences putBytes)
  uint8_t version = 2;
  uint8_t valid = 0;
  uint8_t fourWay = 0;    // up and down learnt too
  uint8_t spare = 0;
  V3 left, right, up, down;  // rotation vectors from rest (radians), in the sensor's rest frame
};

struct MotionSettings {
  float dead = 0.10f;     // dead zone, fraction of full output
  float full = 0.70f;     // full output at this fraction of each direction's calibrated movement
  float curve = 1.5f;     // 1 straight, 1.5 gentle, 2.2 soft
  float minCutoffHz = 1.0f, beta = 0.8f;  // One Euro steadiness
  bool fourWay = false;   // output y as well
  float followSmoothS = 0.06f;    // Follow (mouse): smoothing of the turning speed
  float followSteadyDps = 2.0f;   // Follow: this much turning speed is taken off every movement
};

class MotionSteer {
public:
  enum Step : uint8_t { IDLE, REST, LEFT, RIGHT, UP, DOWN, DONE, FAILED };
  MotionCal cal;
  MotionSettings set;

  // Every reading: gyro in degrees/s, accelerometer in g, both in the sensor's own axes.
  void feed(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
    if (dt <= 0 || dt > 0.1f) dt = 0.004f;
    V3 g = v3m(gx, gy, gz) * 0.01745329f;  // rad/s
    const V3 a = v3m(ax, ay, az);
    const float amag = len3(a);
    if (!started_) {  // start level with gravity
      if (amag < 0.5f) return;
      q_ = fromGravity(a * (1.0f / amag));
      started_ = true;
      restQ_ = q_;
    }
    // Still? Judged by how steady the gyro and accelerometer are, not by how big the gyro reading
    // is: this watch's gyro reads about 5 deg/s when still (measured 2 Dec 2026), so a size test
    // never saw "still" and never learnt the zero.
    const float k = dt / (dt + 0.3f);
    gLP_ = gLP_ + (g - gLP_) * k;
    aLP_ = aLP_ + (a - aLP_) * k;
    const bool steady = len3(g - gLP_) * 57.29578f < 2.0f && len3(a - aLP_) < 0.03f && fabsf(amag - 1) < 0.08f &&
                        len3(g - bias_) * 57.29578f < 10.0f;
    stillFor_ = steady ? stillFor_ + dt : 0;
    if (stillFor_ > 0.5f) bias_ = bias_ + (gLP_ - bias_) * (dt / (dt + 2.0f));  // re-measure the zero
    if (step_ == REST) { restGyroSum_ = restGyroSum_ + g; restGyroN_++; }
    g = g - bias_;
    lastRate_ = len3(g) * 57.29578f;
    // Follow movement: this step's turn (the gyro, before the gravity nudge, so the slow
    // re-centring never moves the pointer) along the learnt left-right and up-down directions.
    // Follow: the turning speed is smoothed (followSmoothS), then a little
    // speed (followSteadyDps) is taken off every movement - a soft threshold, so tremor and gyro
    // noise vanish but there's no jump when a movement starts. (A hard threshold was jittery.)
    if (cal.valid) {
      const V3 u = (cal.right - cal.left) * 0.5f, v = (cal.down - cal.up) * 0.5f;
      const float uLen = len3(u), vLen = len3(v);
      const float k = set.followSmoothS > 0 ? dt / (set.followSmoothS + dt) : 1.0f;
      auto soft = [&](float r) { const float m = fabsf(r) - set.followSteadyDps; return m <= 0 ? 0.0f : (r < 0 ? -m : m); };
      if (uLen > 1e-4f) {
        rateX_ += (dot3(g, u) / uLen * 57.29578f - rateX_) * k;          // deg/s along left-right
        followX_ += soft(rateX_) * dt / (uLen * 57.29578f);              // in learnt movements
      }
      if (cal.fourWay && set.fourWay && vLen > 1e-4f) {
        rateY_ += (dot3(g, v) / vLen * 57.29578f - rateY_) * k;
        followY_ += soft(rateY_) * dt / (vLen * 57.29578f);
      }
    }
    // Mahony: nudge towards gravity, only when the accelerometer is mostly seeing gravity.
    if (amag > 0.85f && amag < 1.15f) {
      const V3 an = a * (1.0f / amag);
      const V3 v = v3m(2 * (q_.x * q_.z - q_.w * q_.y), 2 * (q_.w * q_.x + q_.y * q_.z),
                       q_.w * q_.w - q_.x * q_.x - q_.y * q_.y + q_.z * q_.z);  // gravity as the sensor expects it
      const V3 e = cross3(an, v);
      g = g + e * KP;
    }
    Quat dq;
    dq.w = 0; dq.x = g.x; dq.y = g.y; dq.z = g.z;
    const Quat qd = qmul(q_, dq);
    q_.w += 0.5f * qd.w * dt; q_.x += 0.5f * qd.x * dt; q_.y += 0.5f * qd.y * dt; q_.z += 0.5f * qd.z * dt;
    q_ = qnorm(q_);

    rel_ = qlog(qmul(qconj(restQ_), q_));
    if (cal.valid) {
      x_ = euroX_.filter(alongPair(rel_, cal.right, cal.left), dt, set.minCutoffHz, set.beta);
      y_ = cal.fourWay && set.fourWay ? euroY_.filter(alongPair(rel_, cal.down, cal.up), dt, set.minCutoffHz, set.beta) : 0;
      // Slow re-centring while resting inside the dead zone (handles the gyro's drift).
      if (stillFor_ > 1.0f && shape(x_) == 0 && shape(y_) == 0) restQ_ = qnlerp(restQ_, q_, dt / 4.0f);
    }
    calStep(dt);
  }

  float rawX() const { return x_; }   // -1..1 of the calibrated movement, before dead zone/curve
  // Which way is up, in the sensor's own axes (smoothed accelerometer, unit length): now, and at the
  // last calibration's rest. Comparing them at start-up tells whether it's worn differently.
  V3 gravity() const { const float n = len3(aLP_); return n > 0.1f ? aLP_ * (1.0f / n) : v3m(0, 0, 1); }
  V3 restGravity() const { return restG_; }
  void setRestGravity(V3 g) { restG_ = g; }  // (saved with the calibration by the sketch)
  static float angleDeg(V3 a, V3 b) {
    const float n = len3(a) * len3(b);
    if (n < 1e-6f) return 0;
    const float c = dot3(a, b) / n;
    return acosf(c > 1 ? 1 : c < -1 ? -1 : c) * 57.29578f;
  }
  // Follow movement since the last call, in calibrated movements (1 = rest to the learnt extent).
  void takeFollow(float& dx, float& dy) { dx = followX_; dy = followY_; followX_ = 0; followY_ = 0; }
  float rawY() const { return y_; }
  float outX() const { return shape(x_); }
  float outY() const { return shape(y_); }
  float shaped(float v) const { return shape(v); }  // dead zone, Full steering at and Response on any -1..1 input (e.g. a joystick)
  bool still() const { return stillFor_ > 0.3f; }
  float rateDps() const { return lastRate_; }
  float rangeDeg(Step s) const {
    const V3& v = s == LEFT ? cal.left : s == RIGHT ? cal.right : s == UP ? cal.up : cal.down;
    return cal.valid ? len3(v) * 57.29578f : 0;
  }

  // Where the sensor is now becomes the middle (keeps the learnt movements).
  void centre() { restQ_ = q_; euroX_.reset(); euroY_.reset(); }

  // --- calibration ---
  void startCal(bool fourWay) {
    calFour_ = fourWay; step_ = REST; t_ = 0; restRef_ = q_; restGyroSum_ = v3m(0, 0, 0); restGyroN_ = 0;
  }
  void cancelCal() { step_ = IDLE; }
  Step step() const { return step_; }
  bool calibrating() const { return step_ >= REST && step_ <= DOWN; }
  bool waitingForMiddle() const { return calibrating() && step_ != REST && waitRest_; }
  float stepProgress() const { const float d = step_ == REST ? REST_S : SIDE_S; return t_ / d > 1 ? 1 : t_ / d; }
  float sideNowDeg() const { return len3(rel_) * 57.29578f; }
  float sideMaxDeg() const { return sideMax_ * 57.29578f; }
  void ackDone() { if (step_ == DONE || step_ == FAILED) step_ = IDLE; }

private:
  static constexpr float KP = 0.8f;        // pull towards gravity (higher = less tilt drift, more twitch)
  static constexpr float REST_S = 2.0f, SIDE_S = 8.0f;
  static constexpr float STILL_DEG = 3.0f, MIN_SIDE = 4.0f * 0.01745329f, BACK = 0.4f;

  static Quat fromGravity(V3 a) {  // a quaternion whose "down" matches the measured gravity
    // rotate (0,0,1) onto a
    const V3 z = v3m(0, 0, 1);
    V3 axis = cross3(a, z);  // body->world: world z maps to body a
    const float s = len3(axis), c = dot3(a, z);
    Quat q;
    if (s < 1e-6f) { if (c < 0) { q.w = 0; q.x = 1; } return q; }
    axis = axis * (1.0f / s);
    const float ang = atan2f(s, c);
    q.w = cosf(ang / 2); q.x = axis.x * sinf(ang / 2); q.y = axis.y * sinf(ang / 2); q.z = axis.z * sinf(ang / 2);
    return qnorm(q);  // rotates body a onto world up: body -> world, as the filter uses
  }
  // Position along two opposite (or different) learnt movements: positive towards `pos`.
  static float alongPair(V3 r, V3 pos, V3 neg) {
    const float pp = dot3(pos, pos), nn = dot3(neg, neg);
    const float a = pp > 1e-8f ? dot3(r, pos) / pp : 0;
    const float b = nn > 1e-8f ? dot3(r, neg) / nn : 0;
    if (a <= 0 && b <= 0) return 0;
    return a >= b ? a : -b;
  }
  float shape(float v) const {
    const float s = v / set.full;
    float m = fabsf(s);
    if (m <= set.dead) return 0;
    m = (m - set.dead) / (1 - set.dead);
    if (m > 1) m = 1;
    m = powf(m, set.curve);
    return s < 0 ? -m : m;
  }

  void calStep(float dt) {
    if (!calibrating()) return;
    t_ += dt;
    if (step_ == REST) {
      const V3 moved = qlog(qmul(qconj(restRef_), q_));
      if (len3(moved) * 57.29578f > STILL_DEG) {  // moved: start again
        restRef_ = q_; t_ = 0; restGyroSum_ = v3m(0, 0, 0); restGyroN_ = 0;
        return;
      }
      if (t_ >= REST_S) {
        if (restGyroN_) bias_ = restGyroSum_ * (1.0f / restGyroN_);  // the gyro's zero, measured
        restQ_ = q_; newCal_ = MotionCal(); newCal_.fourWay = calFour_; newRestG_ = gravity(); begin(LEFT);
      }
      return;
    }
    const float a = len3(rel_);
    // Each direction starts once the sensor is back near the middle, so the return from the
    // previous direction isn't taken for this one.
    if (waitRest_) {
      if (a < MIN_SIDE) { waitRest_ = false; t_ = 0; }
      return;
    }
    if (a > sideMax_) { sideMax_ = a; sideVec_ = rel_; }
    const bool back = sideMax_ >= MIN_SIDE * 1.6f && a < sideMax_ * BACK;
    if (!back && t_ < SIDE_S) return;
    const bool seen = sideMax_ >= MIN_SIDE;
    V3& slot = step_ == LEFT ? newCal_.left : step_ == RIGHT ? newCal_.right : step_ == UP ? newCal_.up : newCal_.down;
    if (seen) slot = sideVec_;
    seen_[step_ - LEFT] = seen;
    if (step_ == LEFT) { begin(RIGHT); return; }
    if (step_ == RIGHT && calFour_) { begin(UP); return; }
    if (step_ == UP) { begin(DOWN); return; }
    // finished: a side not seen mirrors its opposite
    if (!seen_[0] && !seen_[1]) { step_ = FAILED; return; }
    if (!seen_[0]) newCal_.left = newCal_.right * -1;
    if (!seen_[1]) newCal_.right = newCal_.left * -1;
    if (calFour_) {
      if (!seen_[2] && !seen_[3]) newCal_.fourWay = 0;
      else {
        if (!seen_[2]) newCal_.up = newCal_.down * -1;
        if (!seen_[3]) newCal_.down = newCal_.up * -1;
      }
    }
    newCal_.valid = 1;
    cal = newCal_;
    restG_ = newRestG_;
    euroX_.reset(); euroY_.reset();
    step_ = DONE;
  }
  void begin(Step s) { step_ = s; t_ = 0; sideMax_ = 0; sideVec_ = v3m(0, 0, 0); waitRest_ = true; }

  Quat q_, restQ_, restRef_;
  V3 bias_, rel_, gLP_, aLP_, restGyroSum_, restG_ = v3m(0, 0, 1), newRestG_;
  uint32_t restGyroN_ = 0;
  bool waitRest_ = false;
  bool started_ = false;
  float stillFor_ = 0, lastRate_ = 0;
  float x_ = 0, y_ = 0;
  float followX_ = 0, followY_ = 0, rateX_ = 0, rateY_ = 0;
  OneEuroF euroX_, euroY_;
  Step step_ = IDLE;
  bool calFour_ = false;
  float t_ = 0, sideMax_ = 0;
  V3 sideVec_;
  bool seen_[4] = {false, false, false, false};
  MotionCal newCal_;
};

}  // namespace xlink
