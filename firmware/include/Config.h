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

// Magnet stack polarity relative to the orientation the gains and sign fixes
// were tuned for. The dipole field is linear in the magnetization, so a
// flipped stack negates all field components at every sensor; set -1 when the
// magnets are installed with the opposite pole facing the sensors.
const float MAGNET_POLARITY = -1.0;

// Gains and sign fixes
// Asymmetric gains compensate the magnet's unequal +/- field response.
const float GAIN_T_POS[3] = {50.0, 50.0, 50.0};  // Z == UP
const float GAIN_T_NEG[3] = {50.0, 50.0, 18.0};  // Z == DOWN
const float GAIN_R_POS[3] = {20.0, 20.0, 30.0};  // Z == CW
const float GAIN_R_NEG[3] = {30.0, 30.0, 30.0};  // Z == CCW
const int SIGN_AXIS[6] = {-1, +1, -1, +1, +1, +1};

// Dead zones
const float DEAD_T = 16.0;
const float DEAD_R = 20.0;

// Per-axis scalar Kalman filter tuning.
// Process noise: how much we expect the true value to change per second.
// Higher = more responsive but noisier.
const float KALMAN_Q = 50.0;
// Measurement noise: how noisy the sensor readings are.
// Higher = smoother but more latency.
const float KALMAN_R = 4.0;

// Sensitivity curve exponent.
// 1.0 = linear, 3.0 = cubic (fine control at small deflections, fast at large).
const float SENSITIVITY_EXP = 3.0;

// Final axis output range
const float AXIS_LIMIT = 350.0;

// Maximum time (ms) between HID reports while a non-zero axis is held.
// Acts as a keepalive so the host driver does not decay a steady deflection.
const int HID_MAX_REPORT_TIME = 50;

// RGB LEDs
const int LED_COUNT = 8;
const int LED_BRIGHTNESS = 40;
const unsigned long LED_IDLE_COLOR = 0x00FF00;
const unsigned long LED_CALIBRATING_COLOR = 0x0000FF;

// FSM timing
const long IDLE_SLEEP_TIMEOUT_MS = 2 * 60 * 1000;

}  // namespace Config
