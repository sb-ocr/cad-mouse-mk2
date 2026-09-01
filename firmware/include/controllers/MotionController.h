#pragma once

// Motion filter implementation select: 0 = hysteresis dead-zone + One Euro filter (default),
// 1 = legacy fixed dead-zone + fixed-tau lowpass. Kept for fallback/reference.
#define MOTION_USE_LEGACY_FILTER 0

class MotionController {
 public:
  void reset();
  void compute(const float raw[9], const float* baseline, float dt, float out[6]);
  bool hasMotionActivity() const;

 private:
  static float clampf(float v, float lo, float hi);
  static float hardZero(float v, float thr);
  static float lowpass(float prev, float x, float dt, float tau);
  static float axisBaseDead(int i);
  float oneEuroFilter(int i, float x, float dt, float mincutoff, float beta);
  bool updateHysteresisGate(int i, float x);

  float filt_[6] = {};
  bool motionActive_ = false;

  // One Euro filter state (new filter path).
  float oneEuroPrev_[6] = {};
  float oneEuroDPrev_[6] = {};
  bool oneEuroInitialized_[6] = {};

  // Hysteresis dead-zone gate state (new filter path).
  bool gateActive_[6] = {};
};
