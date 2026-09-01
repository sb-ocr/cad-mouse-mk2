#pragma once

#include <Arduino.h>

namespace Config {

const bool ENABLE_TELEMETRY = true;

// Hardware pins (XIAO RP2040)
const int PIN_RIGHT_BTN = D0;
const int PIN_LEFT_BTN = D2;
const int PIN_LED_DATA = D3;
const int PIN_LED_LS = D1;
const int PIN_MAG1_LS = D10;
const int PIN_MAG2_LS = D9;
const int PIN_MAG3_LS = D8;

// Samples for calibration offset
const int ZERO_SAMPLES = 200;

// Time constant for slowly re-zeroing the baseline while idle, to cancel
// thermal/magnetic drift that no lowpass filter can distinguish from motion.
const float BASELINE_RELAX_TAU_S = 30.0;

// Gains and sign fixes
const float GAIN_T[3] = {28.0, 28.0, 24.0};
const float GAIN_R[3] = {18.0, 18.0, 20.0};
const int SIGN_AXIS[6] = {-1, +1, -1, +1, +1, +1};

// Dead zones
const float DEAD_T = 16.0;
const float DEAD_R = 20.0;

// Dead-zone hysteresis (new filter): engage above DEAD * ratio, release below DEAD.
const float DEAD_HYSTERESIS_RATIO = 1.3;

// Smoothing (legacy filter: fixed-tau lowpass)
const float SMOOTH_TAU_S = 0.08;

// One Euro filter tuning (new filter): higher beta = less lag on fast motion,
// higher mincutoff = less lag near-stationary at the cost of more jitter.
const float ONEEURO_MINCUTOFF_T = 1.0;
const float ONEEURO_BETA_T = 0.02;
const float ONEEURO_MINCUTOFF_R = 1.0;
const float ONEEURO_BETA_R = 0.02;
const float ONEEURO_DCUTOFF = 1.0;

// Final axis output range
const float AXIS_LIMIT = 350.0;

// RGB LEDs
const int LED_COUNT = 8;
const int LED_BRIGHTNESS = 32;
const unsigned long LED_IDLE_COLOR = 0x5CFFFF; // 0x00FF00;
const unsigned long LED_CALIBRATING_COLOR = 0x00CCCC; // 0x0000FF;
const unsigned long LED_SLEEP_COLOR = 0x004C4C;

// FSM timing
const long IDLE_SLEEP_TIMEOUT_MS = 2 * 60 * 1000;

}  // namespace Config
