#pragma once

#include <Adafruit_NeoPixel.h>
#include <Arduino.h>

#include "Config.h"

// All animation and LED output runs on the RP2040's second core (task() is
// called from loop1() in main.cpp), so the LEDs refresh at a steady ~400 Hz
// no matter how long the sensor reads on the first core take. The public
// methods may be called from either core; a mutex serialises them.
class LEDController {
 public:
  LEDController();
  void begin();
  void setSolid(unsigned long color);
  void startSpinner(unsigned long color);

  // Ambient mode: an idle animation in the base colour (static, plasma or
  // breathing) with reactions to the input layered on top:
  //  - tilting / sliding lights up the side the knob is moved towards,
  //  - twisting runs a comet (or stripes) around the ring in the same
  //    direction, at a speed that follows how far the knob is twisted,
  //  - pushing / pulling tints or pulses the whole ring,
  //  - buttons flash the ring or their side of it.
  // Styles, colours and strengths come from the runtime settings.
  void startAmbient();
  // Hands the latest motion and button state to the animation.
  void submitInput(const float motion[6], uint16_t buttonBits);

  // Runs the animations and refreshes the LEDs; call continuously from core 1.
  void task();

  // Measured LED refresh rate in Hz (for diagnostics).
  float outputHz() const { return outputHz_; }

  // Lights a single LED (for finding the ring orientation), -1 = normal.
  void setTestLed(int index);

  void off();

 private:
  enum class Mode {
    Off,
    Solid,
    Spinner,
    Ambient,
  };

  struct Rgb {
    float r, g, b;
  };

  void setPower(bool enabled);
  void fillAll(unsigned long color);
  unsigned long toNeoColor(unsigned long color);
  float idleLevel(float angle) const;
  float directionalAlpha(float delta, float strength) const;
  float twistAlpha(float angle) const;
  void writePixel(int i, const Rgb& c);
  void refreshOutput(unsigned long nowUs);
  void stepSpinner();
  void renderAmbient(unsigned long nowUs);

  bool isPowered_ = false;
  Mode mode_ = Mode::Off;
  unsigned long color_ = 0;
  int spinnerIndex_ = 0;
  unsigned long lastSpinnerStepMs_ = 0;

  // Ambient state
  unsigned long lastFrameUs_ = 0;
  float phase_[5] = {};
  float breathePhase_ = 0.0;
  float dirHeat_[Config::LED_COUNT] = {};
  float buttonHeat_[Config::LED_COUNT] = {};
  float twistPos_ = 0.0;       // angle of the first comet, clockwise
  float twistEnv_ = 0.0;       // visibility of the twist animation
  float twistDirection_ = 1.0;  // +1 clockwise, -1 anticlockwise
  float pushEnv_ = 0.0;
  float pulsePhase_ = 0.0;
  // Latest input from submitInput().
  float input_[6] = {};
  uint16_t inputButtons_ = 0;

  // Filtered input, see renderAmbient().
  float inRight_ = 0.0;
  float inBack_ = 0.0;
  float inTwist_ = 0.0;
  float inPush_ = 0.0;

  // Output: the animation computes a target per channel (0..255 as float) at
  // 100 fps; refreshOutput() shows it at a much higher rate with temporal
  // dithering, so fractional levels do not flicker visibly.
  float target_[Config::LED_COUNT][3] = {};
  unsigned long lastShowUs_ = 0;
  uint8_t ditherPhase_ = 0;
  unsigned long showCount_ = 0;
  unsigned long statStartMs_ = 0;
  float outputHz_ = 0.0;
  uint16_t pressedButtons_ = 0;
  int testLed_ = -1;
  volatile bool ready_ = false;

  Adafruit_NeoPixel ring_;
};
