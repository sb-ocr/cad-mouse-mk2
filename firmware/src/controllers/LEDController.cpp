#include "controllers/LEDController.h"
#include "Config.h"

LEDController::LEDController()
    : ring_(Config::LED_COUNT, Config::PIN_LED_DATA,
            NEO_GRB + NEO_KHZ800) {}

void LEDController::fillAll(unsigned long color) {
  for (int i = 0; i < ring_.numPixels(); i++) {
    ring_.setPixelColor(i, color);
  }
}

unsigned long LEDController::toNeoColor(unsigned long color) {
  int r = (color >> 16) & 0xFF;
  int g = (color >> 8) & 0xFF;
  int b = color & 0xFF;
  return ring_.Color(r, g, b);
}

void LEDController::begin() {
  pinMode(Config::PIN_LED_LS, OUTPUT);
  digitalWrite(Config::PIN_LED_LS, LOW);

  ring_.begin();
  ring_.setBrightness(Config::LED_BRIGHTNESS);
  ring_.show();
}

void LEDController::setPower(bool enabled) {
  if (enabled == isPowered_) {
    return;
  }

  isPowered_ = enabled;
  digitalWrite(Config::PIN_LED_LS, enabled ? HIGH : LOW);
  delay(10);
  
}

void LEDController::setSolid(unsigned long color) {
  mode_ = Mode::Solid;
  color_ = toNeoColor(color);
  setPower(true);
  fillAll(color_);
  ring_.show();
}

void LEDController::startSpinner(unsigned long color) {
  mode_ = Mode::Spinner;
  color_ = toNeoColor(color);
  spinnerIndex_ = 0;
  lastSpinnerStepMs_ = 0;
  setPower(true);
}

void LEDController::updateSpinner() {
  if (mode_ != Mode::Spinner) {
    return;
  }

  const unsigned long now = millis();
  if (lastSpinnerStepMs_ != 0 && (now - lastSpinnerStepMs_) < 60) {
    return;
  }
  lastSpinnerStepMs_ = now;

  fillAll(0);
  int pixelCount = ring_.numPixels();
  ring_.setPixelColor(spinnerIndex_, color_);
  ring_.show();

  spinnerIndex_++;
  if (spinnerIndex_ >= pixelCount) {
    spinnerIndex_ = 0;
  }
}

void LEDController::off() {
  mode_ = Mode::Off;
  fillAll(0);
  ring_.show();
  setPower(false);
}

void LEDController::startBreathe(unsigned long startColor, unsigned long endColor) {
  mode_ = Mode::Breathe;
  breatheStartColor_ = toNeoColor(startColor);
  breatheEndColor_ = toNeoColor(endColor);
  lastBreatheStepMs_ = 0;
  setPower(true);
}

void LEDController::updateBreathe() {
  if (mode_ != Mode::Breathe) {
    return;
  }

  const unsigned long now = millis();
  if (lastBreatheStepMs_ != 0 && (now - lastBreatheStepMs_) < 60) {
    return;
  }
  lastBreatheStepMs_ = now;

  // Simple breathe effect: interpolate between start and end colors
  float t = (sin(now / 25000.0 * PI) + 1.0) / 2.0;
  unsigned long r = (unsigned long)((1 - t) * ((breatheStartColor_ >> 16) & 0xFF) + t * ((breatheEndColor_ >> 16) & 0xFF));
  unsigned long g = (unsigned long)((1 - t) * ((breatheStartColor_ >> 8) & 0xFF) + t * ((breatheEndColor_ >> 8) & 0xFF));
  unsigned long b = (unsigned long)((1 - t) * (breatheStartColor_ & 0xFF) + t * (breatheEndColor_ & 0xFF));
  unsigned long color = ring_.Color(r, g, b);

  fillAll(color);
  ring_.show();
}