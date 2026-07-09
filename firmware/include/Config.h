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

// ---------------- UKF motion estimator ----------------
// State is the physical knob pose relative to rest: translation (mm) and
// rotation (rad). Measurements are the 9 field components (mT) predicted by a
// point-dipole model of the three magnet stacks.

// CAD geometry (mm): sensor centres sit on a circle of this radius; the
// effective dipole centre of each 2x(6x3mm) stack is UKF_REST_HEIGHT above
// its sensor at rest. Rotations are modelled about (0, 0, UKF_PIVOT_Z);
// raise UKF_PIVOT_Z toward the knob's physical pivot if tilts bleed into
// translation.
const float UKF_SENSOR_RADIUS = 16.5;
const float UKF_REST_HEIGHT = 8.412;
const float UKF_PIVOT_Z = 8.412;

// Dipole moment seed (A·m^2) for one stack of 2x N52 6x3mm magnets. The sign
// and per-stack magnitude are refined from the rest baseline at calibration,
// so this only needs to be in the right ballpark.
const float UKF_MOMENT_SEED = 0.196;

// Process noise (per second): how fast the pose is allowed to move.
// Higher = more responsive but noisier.
const float UKF_Q_T = 4.0;   // mm^2/s
const float UKF_Q_R = 0.05;  // rad^2/s

// Initial pose uncertainty after calibration.
const float UKF_P0_T = 0.25;  // mm^2
const float UKF_P0_R = 0.01;  // rad^2

// Measurement noise (mT^2). Bz is ~2x noisier than Bx/By per the TLI493D
// datasheet; both are inflated above the datasheet rms to cover model error.
const float UKF_R_XY = 0.1;
const float UKF_R_Z = 0.3;

// Pose -> HID output mapping. Dead zones and scales are physical units. The
// shaped response saturates smoothly (tanh): the device has no mechanical
// stops, so the output curve must saturate on its own.
const float UKF_DEAD_T = 0.08;    // mm
const float UKF_DEAD_R = 0.008;   // rad (~0.5 deg)
const float UKF_SCALE_T = 1.2;    // mm of travel to reach ~76% output
const float UKF_SCALE_R = 0.06;   // rad (~3.4 deg) to reach ~76% output
// Vertical travel is mechanically asymmetric (the spring resists pulling the
// knob up more than pushing it down), so Tz gets per-direction scales.
// Smaller = more sensitive. UP = knob pulled away from the sensors.
const float UKF_SCALE_TZ_UP = 0.8;    // mm
const float UKF_SCALE_TZ_DOWN = 1.2;  // mm
// Curve exponent: 1.0 = linear, 3.0 = cubic (fine control near centre).
const float UKF_CURVE_EXP = 3.0;
// Maps physical pose signs to the HID conventions the previous pipeline
// established. Flip an individual entry if that axis feels mirrored.
const float UKF_SIGN_AXIS[6] = {+1, -1, -1, +1, -1, -1};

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
