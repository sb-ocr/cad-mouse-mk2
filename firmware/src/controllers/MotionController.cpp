#include "controllers/MotionController.h"

#include <Arduino.h>
#include <math.h>

#include "Config.h"

namespace {
enum RawIndex {
  RAW_MAG1_X = 0,
  RAW_MAG1_Y,
  RAW_MAG1_Z,
  RAW_MAG2_X,
  RAW_MAG2_Y,
  RAW_MAG2_Z,
  RAW_MAG3_X,
  RAW_MAG3_Y,
  RAW_MAG3_Z
};

enum AxisIndex {
  AXIS_TX = 0,
  AXIS_TY,
  AXIS_TZ,
  AXIS_RX,
  AXIS_RY,
  AXIS_RZ
};
}  // namespace

void MotionController::reset() {
  for (int i = 0; i < 6; i++) {
    filt_[i] = 0.0;
    oneEuroPrev_[i] = 0.0;
    oneEuroDPrev_[i] = 0.0;
    oneEuroInitialized_[i] = false;
    gateActive_[i] = false;
  }
  motionActive_ = false;
}

float MotionController::clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

float MotionController::hardZero(float v, float thr) {
  return (fabs(v) < thr) ? 0.0 : v;
}

float MotionController::lowpass(float prev, float x, float dt, float tau) {
  if (tau <= 0.0) return x;
  const float a = dt / (tau + dt);
  return prev + a * (x - prev);
}

float MotionController::axisBaseDead(int i) {
  return (i < 3) ? Config::DEAD_T : Config::DEAD_R;
}

// Schmitt-trigger dead-zone: engages above dead*ratio, releases below dead.
// Avoids the chatter a single hard threshold causes right at the boundary.
bool MotionController::updateHysteresisGate(int i, float x) {
  const float dead = axisBaseDead(i);
  if (gateActive_[i]) {
    gateActive_[i] = fabs(x) >= dead;
  } else {
    gateActive_[i] = fabs(x) >= dead * Config::DEAD_HYSTERESIS_RATIO;
  }
  return gateActive_[i];
}

// One Euro filter (Casiez et al.): cutoff adapts to signal speed, so it stays
// smooth near rest and low-lag during fast motion without a fixed tau tradeoff.
float MotionController::oneEuroFilter(int i, float x, float dt, float mincutoff,
                                       float beta) {
  if (!oneEuroInitialized_[i]) {
    oneEuroInitialized_[i] = true;
    oneEuroPrev_[i] = x;
    oneEuroDPrev_[i] = 0.0;
    return x;
  }

  const float dx = (dt > 0.0) ? (x - oneEuroPrev_[i]) / dt : 0.0;
  const float dTau = 1.0 / (2.0 * PI * Config::ONEEURO_DCUTOFF);
  const float edx = lowpass(oneEuroDPrev_[i], dx, dt, dTau);

  const float cutoff = mincutoff + beta * fabs(edx);
  const float cTau = 1.0 / (2.0 * PI * cutoff);
  const float filtered = lowpass(oneEuroPrev_[i], x, dt, cTau);

  oneEuroPrev_[i] = filtered;
  oneEuroDPrev_[i] = edx;
  return filtered;
}

void MotionController::compute(const float raw[9], const float* baseline, float dt,
                               float out[6]) {
  // Baseline subtraction converts magnetic deltas around the calibrated rest pose.
  const float mag1x = raw[RAW_MAG1_X] - baseline[RAW_MAG1_X];
  const float mag1y = raw[RAW_MAG1_Y] - baseline[RAW_MAG1_Y];
  const float mag1z = raw[RAW_MAG1_Z] - baseline[RAW_MAG1_Z];
  const float mag2x = raw[RAW_MAG2_X] - baseline[RAW_MAG2_X];
  const float mag2y = raw[RAW_MAG2_Y] - baseline[RAW_MAG2_Y];
  const float mag2z = raw[RAW_MAG2_Z] - baseline[RAW_MAG2_Z];
  const float mag3x = raw[RAW_MAG3_X] - baseline[RAW_MAG3_X];
  const float mag3y = raw[RAW_MAG3_Y] - baseline[RAW_MAG3_Y];
  const float mag3z = raw[RAW_MAG3_Z] - baseline[RAW_MAG3_Z];

  // Translation:
  //   Tx = (mag1x + mag2x + mag3x) / 3
  //   Ty = (mag1y + mag2y + mag3y) / 3
  //   Tz = (mag1z + mag2z + mag3z) / 3
  const float tx = (mag1x + mag2x + mag3x) / 3.0;
  const float ty = (mag1y + mag2y + mag3y) / 3.0;
  const float tz = (mag1z + mag2z + mag3z) / 3.0;

  // Physical PCB layout:
  // MAG2 = top left, MAG3 = top right, MAG1 = bottom.
  const float mag2PosX = -0.5;
  const float mag2PosY = sqrt(3.0) / 6.0;

  const float mag3PosX = 0.5;
  const float mag3PosY = sqrt(3.0) / 6.0;

  const float mag1PosX = 0.0;
  const float mag1PosY = -sqrt(3.0) / 3.0;

  // Rotation estimates:
  //   Ry = mag3z - mag2z
  //     right sensor minus left sensor
  //     -> side to side tilt across the top edge
  //
  //   Rx = sqrt(3) * (mag2z + mag3z - 2 * mag1z) / 3
  //     top pair minus bottom sensor
  //     -> front/back tilt of the triangle
  const float rx = (sqrt(3.0) * (mag2z + mag3z - 2.0 * mag1z)) / 3.0;
  const float ry = (mag3z - mag2z);

  //   Rz = sum_i (posXi * magYi - posYi * magXi)
  // Each sensor contributes according to its x/y position in the triangle.
  const float swirlNum =
      (mag2PosX * mag2y - mag2PosY * mag2x) +
      (mag3PosX * mag3y - mag3PosY * mag3x) +
      (mag1PosX * mag1y - mag1PosY * mag1x);
  const float rz = swirlNum;

  // Apply sign fixes and gains
  float y[6];
  y[AXIS_TX] = Config::SIGN_AXIS[AXIS_TX] * tx * Config::GAIN_T[AXIS_TX];
  y[AXIS_TY] = Config::SIGN_AXIS[AXIS_TY] * ty * Config::GAIN_T[AXIS_TY];
  y[AXIS_TZ] = Config::SIGN_AXIS[AXIS_TZ] * tz * Config::GAIN_T[AXIS_TZ];
  y[AXIS_RX] = Config::SIGN_AXIS[AXIS_RX] * rx * Config::GAIN_R[AXIS_RX - 3];
  y[AXIS_RY] = Config::SIGN_AXIS[AXIS_RY] * ry * Config::GAIN_R[AXIS_RY - 3];
  y[AXIS_RZ] = Config::SIGN_AXIS[AXIS_RZ] * rz * Config::GAIN_R[AXIS_RZ - 3];

  // Filter, clamp to range and dead zones.
  motionActive_ = false;
#if MOTION_USE_LEGACY_FILTER
  for (int i = 0; i < 6; i++) {
    const float dead = axisBaseDead(i);

    if (fabs(y[i]) < dead) {
      filt_[i] = 0.0;
    } else {
      filt_[i] = lowpass(filt_[i], y[i], dt, Config::SMOOTH_TAU_S);
    }

    const float limited =
        clampf(filt_[i], -Config::AXIS_LIMIT, Config::AXIS_LIMIT);
    out[i] = hardZero(limited, dead);
    if (out[i] != 0.0) {
      motionActive_ = true;
    }
  }
#else
  for (int i = 0; i < 6; i++) {
    const float dead = axisBaseDead(i);
    const float gated = updateHysteresisGate(i, y[i]) ? y[i] : 0.0;

    const float mincutoff =
        (i < 3) ? Config::ONEEURO_MINCUTOFF_T : Config::ONEEURO_MINCUTOFF_R;
    const float beta = (i < 3) ? Config::ONEEURO_BETA_T : Config::ONEEURO_BETA_R;
    filt_[i] = oneEuroFilter(i, gated, dt, mincutoff, beta);

    const float limited =
        clampf(filt_[i], -Config::AXIS_LIMIT, Config::AXIS_LIMIT);
    out[i] = hardZero(limited, dead);
    if (out[i] != 0.0) {
      motionActive_ = true;
    }
  }
#endif
}

bool MotionController::hasMotionActivity() const { return motionActive_; }
