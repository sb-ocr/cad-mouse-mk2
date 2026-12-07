#include "controllers/LEDController.h"

#include <math.h>
#include <pico/mutex.h>

#include "Config.h"
#include "Settings.h"

namespace {
const float kPi = 3.14159265f;
const float kTwoPi = 6.2831853f;
const float kDegToRad = kPi / 180.0f;
const unsigned long kFrameIntervalUs = 10000;  // 100 fps
const unsigned long kOutputIntervalUs = 2500;  // LED refresh, ~400 Hz

// Input below this fraction of the axis range is ignored and the reaction
// fades in smoothly above it, so values hovering around the motion dead zone
// do not make the colours jump.
const float kInputThreshold = 0.04f;
// Ordered temporal dither: four thresholds per cycle, so at ~400 Hz the
// slowest pattern is ~100 Hz and invisible.
const float kDither[4] = {0.125f, 0.625f, 0.375f, 0.875f};
const float kGamma = 2.2f;
const uint16_t kLeftButtonMask = 0x0001;
const uint16_t kRightButtonMask = 0x0002;

// Base angular rates (rad/s at speed 1.0) of the plasma components. They are
// deliberately unrelated so the pattern never visibly repeats.
const float kPhaseRate[5] = {0.90f, 0.61f, 0.31f, 1.27f, 0.17f};
const float kBreatheRate = 1.05f;  // ~6 s per breath at speed 1.0

float clamp01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }

// 0 below the input threshold, then rising linearly from 0.
float softAbove(float magnitude) {
  return fmaxf(magnitude - kInputThreshold, 0.0f) / (1.0f - kInputThreshold);
}
float lerpf(float a, float b, float t) { return a + (b - a) * t; }

// Wraps an angle to [-pi, pi).
float wrapPi(float a) {
  a = fmodf(a + kPi, kTwoPi);
  if (a < 0.0f) a += kTwoPi;
  return a - kPi;
}

// Wraps an angle to [0, 2pi).
float wrap2Pi(float a) {
  a = fmodf(a, kTwoPi);
  return a < 0.0f ? a + kTwoPi : a;
}

float dot6(const float k[6], const float m[6]) {
  float s = 0.0f;
  for (int i = 0; i < 6; i++) s += k[i] * m[i];
  return s;
}

// Moves value towards target: over riseS when rising, over fadeS when falling.
float follow(float value, float target, float dt, float riseS, float fadeS) {
  const float rate = (target > value) ? clamp01(dt / riseS) : clamp01(dt / fadeS);
  return value + (target - value) * rate;
}
// Serialises access from both cores. Recursive, so locked methods may call
// each other.
auto_init_recursive_mutex(ledMutex);

class Lock {
 public:
  Lock() { recursive_mutex_enter_blocking(&ledMutex); }
  ~Lock() { recursive_mutex_exit(&ledMutex); }
};
}  // namespace

LEDController::LEDController()
    : ring_(Config::LED_COUNT, Config::PIN_LED_DATA,
            NEO_GRB + NEO_KHZ800) {}

void LEDController::fillAll(unsigned long color) {
  for (int i = 0; i < ring_.numPixels(); i++) {
    ring_.setPixelColor(i, color);
  }
}

unsigned long LEDController::toNeoColor(unsigned long color) {
  // Brightness is applied here instead of with setBrightness(), so the
  // ambient effect can work with full precision and dithering.
  const uint32_t scale = settings.brightness;
  int r = (((color >> 16) & 0xFF) * scale) / 255;
  int g = (((color >> 8) & 0xFF) * scale) / 255;
  int b = ((color & 0xFF) * scale) / 255;
  return ring_.Color(r, g, b);
}

void LEDController::begin() {
  Lock lock;
  pinMode(Config::PIN_LED_LS, OUTPUT);
  digitalWrite(Config::PIN_LED_LS, LOW);

  ring_.begin();
  ring_.setBrightness(255);
  ring_.show();
  ready_ = true;
}

void LEDController::task() {
  if (!ready_) {
    return;
  }
  Lock lock;
  const unsigned long nowUs = micros();
  if (testLed_ >= 0 && mode_ != Mode::Off) {
    if (lastShowUs_ == 0 || nowUs - lastShowUs_ >= 20000) {
      fillAll(0);
      ring_.setPixelColor(testLed_ % ring_.numPixels(), ring_.Color(255, 255, 255));
      ring_.show();
      lastShowUs_ = nowUs;
    }
    return;
  }

  switch (mode_) {
    case Mode::Spinner:
      stepSpinner();
      break;
    case Mode::Ambient:
      renderAmbient(nowUs);
      break;
    default:
      break;
  }
}

void LEDController::submitInput(const float motion[6], uint16_t buttonBits) {
  Lock lock;
  for (int i = 0; i < 6; i++) {
    input_[i] = motion[i];
  }
  // Remember presses even if they are released before the next frame.
  pressedButtons_ |= buttonBits & ~inputButtons_;
  inputButtons_ = buttonBits;
}

void LEDController::setTestLed(int index) {
  Lock lock;
  testLed_ = index;
  lastShowUs_ = 0;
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
  Lock lock;
  mode_ = Mode::Solid;
  color_ = toNeoColor(color);
  setPower(true);
  fillAll(color_);
  ring_.show();
}

void LEDController::startSpinner(unsigned long color) {
  Lock lock;
  mode_ = Mode::Spinner;
  color_ = toNeoColor(color);
  spinnerIndex_ = 0;
  lastSpinnerStepMs_ = 0;
  setPower(true);
}

void LEDController::stepSpinner() {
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

void LEDController::startAmbient() {
  Lock lock;
  mode_ = Mode::Ambient;
  lastFrameUs_ = 0;
  for (int i = 0; i < Config::LED_COUNT; i++) {
    dirHeat_[i] = 0.0f;
    buttonHeat_[i] = 0.0f;
  }
  twistEnv_ = 0.0f;
  pushEnv_ = 0.0f;
  inRight_ = inBack_ = inTwist_ = inPush_ = 0.0f;
  lastShowUs_ = 0;
  setPower(true);
}

// Brightness (0..1) of the idle animation at a position on the ring. The
// plasma only uses integer harmonics of the angle, so it wraps seamlessly.
float LEDController::idleLevel(float angle) const {
  float v = 1.0f;

  if (settings.effect == 1) {
    const float a = angle + (settings.twistStyle == 3 ? twistPos_ : 0.0f);
    const float detail = settings.detail;
    v = 0.50f * sinf(a + phase_[0]) +
        0.32f * sinf(2.0f * a - phase_[1] + 1.6f * sinf(phase_[2])) +
        0.35f * detail * sinf(3.0f * a + phase_[3]) +
        0.18f * sinf(phase_[4]);
    v /= (0.50f + 0.32f + 0.35f * detail + 0.18f);
    v = 0.5f + 0.5f * v;
  } else if (settings.effect == 2) {
    v = 0.5f + 0.5f * sinf(breathePhase_);
  } else {
    return 1.0f;
  }

  v = v * v * (3.0f - 2.0f * v);  // smoothstep: rounder, lava-like blobs
  return (1.0f - settings.depth) + settings.depth * v;
}

// Tint (0..1) of an LED that is `delta` radians away from the direction the
// knob is moved to, for a movement of the given strength (0..1).
float LEDController::directionalAlpha(float delta, float strength) const {
  const float w = clamp01(settings.dirWidth);
  const float d = fabsf(delta);

  switch (settings.dirStyle) {
    case 1: {  // glow: soft, the whole ring warms up a little
      const float c = cosf(d);
      const float facing = c > 0.0f ? powf(c, lerpf(6.0f, 1.0f, w)) : 0.0f;
      return strength * (0.15f + 0.85f * facing);
    }
    case 2: {  // spot: a sharp beam towards the movement
      const float half = lerpf(30.0f, 110.0f, w) * kDegToRad;
      return strength * clamp01(1.0f - d / half);
    }
    case 3: {  // gauge: the lit arc grows with the strength
      const float spread = strength * lerpf(60.0f, 180.0f, w) * kDegToRad;
      const float edge = kPi / Config::LED_COUNT;
      return clamp01((spread - d) / edge + 0.5f) * clamp01(strength * 4.0f);
    }
    default:
      return 0.0f;
  }
}

// Visibility (0..1) of the twist animation at a position on the ring.
float LEDController::twistAlpha(float angle) const {
  if (twistEnv_ <= 0.001f) {
    return 0.0f;
  }
  const int count = settings.twistCount < 1 ? 1 : settings.twistCount;

  switch (settings.twistStyle) {
    case 1: {  // comets: bright head, fading tail behind it
      const float spacing = kTwoPi / Config::LED_COUNT;
      const float tail = fmaxf(settings.twistTail, 0.2f) * spacing;
      float best = 0.0f;
      for (int k = 0; k < count; k++) {
        const float head = twistPos_ + k * kTwoPi / count;
        const float behind = wrap2Pi((head - angle) * twistDirection_);
        const float ahead = kTwoPi - behind;
        // The head is anti-aliased between two LEDs so it moves smoothly.
        const float a = (ahead < spacing) ? 1.0f - ahead / spacing : expf(-behind / tail);
        best = fmaxf(best, a);
      }
      return best * twistEnv_;
    }
    case 2: {  // stripes turning around the ring
      const float c = 0.5f + 0.5f * cosf(count * (angle - twistPos_));
      return c * c * c * twistEnv_;
    }
    case 3:  // the idle pattern turns (see idleLevel), plus a light tint
      return 0.35f * twistEnv_;
    default:
      return 0.0f;
  }
}

// Stores a linear 0..1 colour for a pixel, gamma corrected and scaled to the
// brightness. It is shown by refreshOutput().
void LEDController::writePixel(int i, const Rgb& c) {
  const float scale = settings.brightness;
  target_[i][0] = powf(clamp01(c.r), kGamma) * scale;
  target_[i][1] = powf(clamp01(c.g), kGamma) * scale;
  target_[i][2] = powf(clamp01(c.b), kGamma) * scale;
}

void LEDController::refreshOutput(unsigned long nowUs) {
  if (lastShowUs_ != 0 && (nowUs - lastShowUs_) < kOutputIntervalUs) {
    return;
  }
  lastShowUs_ = nowUs;
  ditherPhase_++;

  const int n = ring_.numPixels();
  for (int i = 0; i < n; i++) {
    uint8_t out[3];
    for (int ch = 0; ch < 3; ch++) {
      // Each LED and channel uses a different phase of the pattern, so they
      // do not step in sync.
      const float threshold = kDither[(ditherPhase_ + i * 3 + ch) & 3];
      int q = static_cast<int>(target_[i][ch] + threshold);
      if (q < 0) q = 0;
      if (q > 255) q = 255;
      out[ch] = static_cast<uint8_t>(q);
    }
    ring_.setPixelColor(i, ring_.Color(out[0], out[1], out[2]));
  }
  ring_.show();

  showCount_++;
  const unsigned long nowMs = millis();
  if (statStartMs_ == 0) {
    statStartMs_ = nowMs;
  } else if (nowMs - statStartMs_ >= 1000) {
    outputHz_ = showCount_ * 1000.0f / (nowMs - statStartMs_);
    showCount_ = 0;
    statStartMs_ = nowMs;
  }
}

void LEDController::renderAmbient(unsigned long nowUs) {
  const float* motion = input_;
  if (lastFrameUs_ != 0 && (nowUs - lastFrameUs_) < kFrameIntervalUs) {
    refreshOutput(nowUs);
    return;
  }
  float dt = (lastFrameUs_ == 0) ? 0.016f : (nowUs - lastFrameUs_) / 1000000.0f;
  if (dt > 0.1f) dt = 0.1f;
  lastFrameUs_ = nowUs;

  const float fadeS = fmaxf(settings.fadeMs, 20.0f) / 1000.0f;
  const float riseS = fmaxf(settings.attackMs, 5.0f) / 1000.0f;
  // Input smoothing scales with the attack time, so a fast attack is not
  // held back by the filter; it is still enough to hide sensor noise.
  const float inputTauS = fminf(fmaxf(riseS * 0.5f, 0.008f), 0.05f);
  const float lim = Config::AXIS_LIMIT;

  // Idle animation. Each phase wraps on its own so float precision does not
  // degrade after hours of uptime.
  for (int k = 0; k < 5; k++) {
    phase_[k] = wrap2Pi(phase_[k] + kPhaseRate[k] * settings.speed * dt);
  }
  breathePhase_ = wrap2Pi(breathePhase_ + kBreatheRate * settings.speed * dt);

  // Input in physical terms.
  // Sliding reads as the opposite tilt (see Config.h), so following the
  // slide direction just flips the vector.
  const float followSign = settings.dirFollow ? -1.0f : 1.0f;
  // A light low-pass removes sensor noise and the step the motion dead zone
  // creates, before anything is derived from the input.
  const float k = clamp01(dt / (inputTauS + dt));
  inRight_ += (followSign * dot6(Config::MOTION_TO_RIGHT, motion) / lim - inRight_) * k;
  inBack_ += (followSign * dot6(Config::MOTION_TO_BACK, motion) / lim - inBack_) * k;
  inTwist_ += (dot6(Config::MOTION_TO_TWIST_CW, motion) / lim - inTwist_) * k;
  inPush_ += (dot6(Config::MOTION_TO_PUSH, motion) / lim - inPush_) * k;

  const float dirStrength = powf(
      clamp01(settings.dirGain * softAbove(sqrtf(inRight_ * inRight_ + inBack_ * inBack_))),
      0.7f);
  const float dirAngle = atan2f(inRight_, inBack_);  // clockwise from the back

  // Twist: the animation runs at a speed that follows how far the knob is
  // twisted and stops as soon as it is released; it then fades out. The
  // direction only changes on a clear twist the other way (hysteresis).
  const float twistMag = clamp01(settings.twistGain * softAbove(fabsf(inTwist_)));
  if (fabsf(inTwist_) > 2.0f * kInputThreshold) {
    twistDirection_ = (inTwist_ > 0.0f) ? 1.0f : -1.0f;
  }
  twistPos_ = wrap2Pi(twistPos_ + twistDirection_ * settings.twistSpeed * kTwoPi *
                                      twistMag * dt);
  twistEnv_ = follow(twistEnv_, powf(twistMag, 0.6f), dt, riseS, fadeS);

  // Push / pull.
  const float pushMag =
      powf(clamp01(settings.pushGain * softAbove(fabsf(inPush_))), 0.7f);
  pushEnv_ = follow(pushEnv_, pushMag, dt, riseS, fadeS);
  pulsePhase_ = wrap2Pi(pulsePhase_ + kTwoPi * (0.7f + 5.0f * pushMag) * dt);
  float pushAlpha = 0.0f;
  if (settings.pushStyle == 1) {
    pushAlpha = pushEnv_;
  } else if (settings.pushStyle == 2) {
    pushAlpha = pushEnv_ * (0.55f + 0.45f * sinf(pulsePhase_));
  }

  const uint16_t pressed = pressedButtons_;
  pressedButtons_ = 0;

  auto toRgb = [](uint32_t c) {
    return Rgb{((c >> 16) & 0xFF) / 255.0f, ((c >> 8) & 0xFF) / 255.0f,
               (c & 0xFF) / 255.0f};
  };
  auto mix = [](Rgb& c, const Rgb& to, float a) {
    a = clamp01(a);
    c.r += (to.r - c.r) * a;
    c.g += (to.g - c.g) * a;
    c.b += (to.b - c.b) * a;
  };
  const Rgb base = toRgb(settings.color);
  const Rgb dirColor = toRgb(settings.dirColor);
  const Rgb twistColor = toRgb(settings.twistColor);
  const Rgb pushColor = toRgb(settings.pushColor);
  const Rgb buttonColor = toRgb(settings.buttonColor);

  const int n = ring_.numPixels();
  for (int i = 0; i < n; i++) {
    const float angle =
        settings.ledAngle * kDegToRad + settings.ledDirection * kTwoPi * i / n;

    // Buttons: flash the ring, or only the side of the pressed button.
    if (pressed != 0 && settings.buttonStyle != 0) {
      float flash = 1.0f;
      if (settings.buttonStyle == 2) {
        const float side = sinf(angle);  // > 0 on the right
        flash = 0.0f;
        if (pressed & kLeftButtonMask) flash = fmaxf(flash, clamp01(-side * 1.5f));
        if (pressed & kRightButtonMask) flash = fmaxf(flash, clamp01(side * 1.5f));
      }
      buttonHeat_[i] = fmaxf(buttonHeat_[i], flash);
    }
    buttonHeat_[i] = follow(buttonHeat_[i], 0.0f, dt, riseS, fadeS * 0.7f);

    const float dirTarget =
        directionalAlpha(wrapPi(angle - dirAngle), dirStrength);
    dirHeat_[i] = follow(dirHeat_[i], dirTarget, dt, riseS, fadeS);

    const float level = idleLevel(angle);
    Rgb c{base.r * level, base.g * level, base.b * level};
    mix(c, dirColor, dirHeat_[i]);
    mix(c, pushColor, pushAlpha);
    mix(c, twistColor, twistAlpha(angle));
    mix(c, buttonColor, buttonHeat_[i]);
    writePixel(i, c);
  }
  refreshOutput(nowUs);
}

void LEDController::off() {
  Lock lock;
  mode_ = Mode::Off;
  fillAll(0);
  ring_.show();
  setPower(false);
}
