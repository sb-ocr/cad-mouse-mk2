#pragma once

#include <Arduino.h>
#include <Wire.h>
#include "TLx493D_inc.hpp"

class SensorController {
 public:
  SensorController();

  void begin();
  void readRaw(float out[9]);

  // True if a sensor stopped answering. The library then keeps returning the last values and
  // still reports success, so this looks for values that never change.
  bool silent() const;
  // Power cycles the sensors if one is silent, at most once per SENSOR_RETRY_MS.
  // The baseline is kept.
  void revive();

  void beginCalibration();
  void updateCalibration();
  bool calibrationDone() const;

  const float* baseline() const;

 private:
  static void powerOff(int pin);
  static void powerOn(int pin);
  void listen(const float raw[9]);

  ifx::tlx493d::TLx493D_A2B6 mag1Sensor_;
  ifx::tlx493d::TLx493D_A2B6 mag2Sensor_;
  ifx::tlx493d::TLx493D_A2B6 mag3Sensor_;

  float last_[9] = {};
  int same_[3] = {};
  int fresh_[3] = {};
  bool silent_ = false;
  unsigned long lastReviveMs_ = 0;

  bool calibrationActive_ = false;
  bool calibrationDone_ = false;
  int calibrationSamples_ = 0;
  unsigned long lastCalibrationSampleMs_ = 0;
  float calibrationSum_[9] = {};
  float baseline_[9] = {};
};
