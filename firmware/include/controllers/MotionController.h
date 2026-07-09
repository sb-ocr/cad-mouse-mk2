#pragma once

// UKF motion estimator.
//
// State is the physical knob pose relative to rest — translation in mm and
// rotation in radians — estimated from the 9 magnetic field components via an
// analytic point-dipole forward model of the three magnet stacks. The 1/r^3
// field nonlinearity and the inter-axis coupling live in the model, so no
// per-axis gain hacks or de-bleed heuristics are needed. HID saturation is
// applied only at the pose->output mapping and never fed back into the state.
class MotionController {
 public:
  void reset();
  void compute(const float raw[9], const float* baseline, float dt, float out[6]);
  bool hasMotionActivity() const;

 private:
  // Fits the per-stack dipole moments (sign + magnitude) and the per-channel
  // sensor bias from the calibration rest baseline.
  void initFromBaseline(const float* baseline);
  // Predicted measurement for a pose: dipole field plus rest-calibrated bias.
  void predictMeasurement(const float state[6], float out[9]) const;
  void resetStateAndCovariance();

  float x_[6] = {};      // Pose estimate: tx,ty,tz (mm), rx,ry,rz (rad)
  float P_[6][6] = {};   // Pose covariance
  float bias_[9] = {};   // Per-channel rest bias (mT)
  float moment_[3] = {}; // Signed dipole moment per stack (A·m^2)
  bool initialized_ = false;
  bool motionActive_ = false;
};
