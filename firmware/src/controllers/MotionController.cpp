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

// Precomputed geometric constants for the equilateral sensor triangle.
const float kOneThird = 1.0f / 3.0f;
const float kTwoOverSqrt3 = 1.15470054f;  // 2/sqrt(3)
const float kSqrt3Over6 = 0.28867513f;    // sqrt(3)/6
const float kSqrt3Over3 = 0.57735027f;    // sqrt(3)/3
const float kMag2PosX = -0.5f;
const float kMag2PosY = kSqrt3Over6;
const float kMag3PosX = 0.5f;
const float kMag3PosY = kSqrt3Over6;
const float kMag1PosX = 0.0f;
const float kMag1PosY = -kSqrt3Over3;
}  // namespace

void MotionController::reset() {
  for (int i = 0; i < 6; i++) {
    kalmanX_[i] = 0.0f;
    kalmanP_[i] = 1.0f;
  }
  motionActive_ = false;
}

float MotionController::clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

float MotionController::kalmanStep(int axis, float measurement, float dt) {
  // Predict step: uncertainty grows by process noise
  kalmanP_[axis] += Config::KALMAN_Q * dt;

  // Update step: compute Kalman gain
  const float K = kalmanP_[axis] / (kalmanP_[axis] + Config::KALMAN_R);

  // Correct estimate with measurement
  kalmanX_[axis] += K * (measurement - kalmanX_[axis]);

  // Update uncertainty
  kalmanP_[axis] *= (1.0f - K);

  // Keep Kalman estimate within the output range (anti-windup)
  if (kalmanX_[axis] > Config::AXIS_LIMIT ||
      kalmanX_[axis] < -Config::AXIS_LIMIT) {
    kalmanX_[axis] =
        clampf(kalmanX_[axis], -Config::AXIS_LIMIT, Config::AXIS_LIMIT);
  }

  return kalmanX_[axis];
}

float MotionController::axisBaseDead(int i) {
  return (i < 3) ? Config::DEAD_T : Config::DEAD_R;
}

float MotionController::sensitivityCurve(float value, float dead, float limit) {
  // Map the post-dead-zone range [dead, limit] onto [0, limit] with a power curve.
  // This gives fine control at small deflections and fast motion at large ones.
  const float sign = (value >= 0.0f) ? 1.0f : -1.0f;
  const float abs_val = fabsf(value);
  if (abs_val <= dead) return 0.0f;

  // Normalize to 0..1 within the active range
  const float range = limit - dead;
  if (range <= 0.0f) return 0.0f;
  const float normalized = clampf((abs_val - dead) / range, 0.0f, 1.0f);

  // Use faster math for the recommended sensitivity exponents.
  float shaped;
  if (Config::SENSITIVITY_EXP == 3.0f) {
    shaped = normalized * normalized * normalized;
  } else if (Config::SENSITIVITY_EXP == 1.0f) {
    shaped = normalized;
  } else {
    shaped = powf(normalized, Config::SENSITIVITY_EXP);
  }
  return sign * shaped * limit;
}

void MotionController::compute(const float raw[9], const float* baseline, float dt,
                               float out[6]) {
  float filterDt = dt;
  if (!(filterDt > 0.0f)) {
    filterDt = 0.01f;
  }
  filterDt = clampf(filterDt, 0.001f, 0.1f);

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

  // Translation: average of all three sensors.
  const float tx = (mag1x + mag2x + mag3x) * kOneThird;
  const float ty = (mag1y + mag2y + mag3y) * kOneThird;
  const float tz = (mag1z + mag2z + mag3z) * kOneThird;

  // Rotation estimates from sensor triangle geometry.
  //   Ry: side-to-side tilt (right sensor minus left)
  //   Rx: front/back tilt (top pair minus bottom)
  //   Rz: twist (cross-product per sensor position)
  const float rx = kTwoOverSqrt3 * (0.5f * (mag2z + mag3z) - mag1z);
  const float ry = (mag3z - mag2z);
  const float rz =
      (kMag2PosX * mag2y - kMag2PosY * mag2x) +
      (kMag3PosX * mag3y - kMag3PosY * mag3x) +
      (kMag1PosX * mag1y - kMag1PosY * mag1x);

  // Apply sign fixes and gains
  float y[6];
  y[AXIS_TX] = Config::SIGN_AXIS[AXIS_TX] * tx * (tx > 0 ? Config::GAIN_T_POS[AXIS_TX] : Config::GAIN_T_NEG[AXIS_TX]);
  y[AXIS_TY] = Config::SIGN_AXIS[AXIS_TY] * ty * (ty > 0 ? Config::GAIN_T_POS[AXIS_TY] : Config::GAIN_T_NEG[AXIS_TY]);
  y[AXIS_TZ] = Config::SIGN_AXIS[AXIS_TZ] * tz * (tz > 0 ? Config::GAIN_T_POS[AXIS_TZ] : Config::GAIN_T_NEG[AXIS_TZ]);
  y[AXIS_RX] = Config::SIGN_AXIS[AXIS_RX] * rx * (rx > 0 ? Config::GAIN_R_POS[AXIS_RX - 3] : Config::GAIN_R_NEG[AXIS_RX - 3]);
  y[AXIS_RY] = Config::SIGN_AXIS[AXIS_RY] * ry * (ry > 0 ? Config::GAIN_R_POS[AXIS_RY - 3] : Config::GAIN_R_NEG[AXIS_RY - 3]);
  y[AXIS_RZ] = Config::SIGN_AXIS[AXIS_RZ] * rz * (rz > 0 ? Config::GAIN_R_POS[AXIS_RZ - 3] : Config::GAIN_R_NEG[AXIS_RZ - 3]);

  // Kalman filter every measurement, then apply output shaping.
  motionActive_ = false;
  for (int i = 0; i < 6; i++) {
    const float dead = axisBaseDead(i);

    kalmanStep(i, y[i], filterDt);

    // Apply sensitivity curve to filtered output
    out[i] = sensitivityCurve(kalmanX_[i], dead, Config::AXIS_LIMIT);
    if (out[i] != 0.0f) {
      motionActive_ = true;
    }
  }

  // Ignore undesired translation component while roll is significant and directions disagree
  if (out[AXIS_RX] > 50 && out[AXIS_TY] < 0) {
    out[AXIS_TY] = 0;
  }
  else if (out[AXIS_RX] < -50 && out[AXIS_TY] > 0) {
    out[AXIS_TY] = 0;
  }

  if (out[AXIS_RY] > 50 && out[AXIS_TX] > 0) {
    out[AXIS_TX] = 0;
  }
  else if (out[AXIS_RY] < -50 && out[AXIS_TX] < 0) {
    out[AXIS_TX] = 0;
  }

  if (out[AXIS_RZ] < -30) {
    out[AXIS_TZ] = 0;
  }
}

bool MotionController::hasMotionActivity() const { return motionActive_; }
