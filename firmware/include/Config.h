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

// Gains and sign fixes
const float GAIN_T[3] = {28.0, 28.0, 24.0};
const float GAIN_R[3] = {18.0, 18.0, 20.0};
const int SIGN_AXIS[6] = {-1, +1, -1, +1, +1, +1};

// Dead zones
const float DEAD_T = 16.0;
const float DEAD_R = 20.0;

// Smoothing
const float SMOOTH_TAU_S = 0.08;

// Final axis output range
const float AXIS_LIMIT = 350.0;

// RGB LEDs
const int LED_COUNT = 8;
const int LED_BRIGHTNESS = 40;
const unsigned long LED_IDLE_COLOR = 0x00FF00;
const unsigned long LED_CALIBRATING_COLOR = 0x0000FF;

// Ambient LED effect defaults. These, and the gains, dead zones, smoothing,
// sleep timeout and telemetry switch, are only the factory defaults: they can
// be changed at runtime over the USB serial port and saved to flash
// (see Settings.h and tools/configurator).
const int LED_EFFECT = 1;              // 0 = static, 1 = plasma, 2 = breathe
const float LED_PLASMA_SPEED = 1.0;    // animation speed multiplier
const float LED_PLASMA_DEPTH = 0.75;   // 0 = flat, 1 = blobs fade to black
const float LED_PLASMA_DETAIL = 0.5;   // amount of finer structure

// Ring orientation: angle of LED 0 in degrees clockwise from the back of the
// device (seen from above), and whether the LED numbers run clockwise (+1).
// Measured on an MK2 (LED 0 at 11 o'clock, numbered anticlockwise); if a
// build differs, the configurator's "Find orientation" sets it in seconds.
const float LED_ANGLE = 330.0;
const int LED_DIRECTION = -1;

// Reactions to input. Styles: see Settings.h.
const unsigned long LED_REACTION_COLOR = 0xFF0000;
const int LED_DIR_STYLE = 1;           // tilt / slide: glow
const float LED_DIR_GAIN = 1.2;
const float LED_DIR_WIDTH = 0.5;
const int LED_DIR_FOLLOW = 0;          // 0 = tilt direction, 1 = slide direction
const int LED_TWIST_STYLE = 1;         // twist: comet
const float LED_TWIST_GAIN = 1.5;
const float LED_TWIST_SPEED = 1.5;     // revolutions per second at full twist
const float LED_TWIST_TAIL = 1.5;      // in LEDs
const int LED_TWIST_COUNT = 1;
const int LED_PUSH_STYLE = 1;          // push / pull: tint
const float LED_PUSH_GAIN = 1.0;
const int LED_BUTTON_STYLE = 2;        // buttons: flash the button's side
const float LED_ATTACK_MS = 25.0;       // how fast reactions appear
const float LED_FADE_MS = 600.0;        // how long they linger

// How the motion axes (X, Y, Z, Rx, Ry, Rz as sent over HID) map onto the
// physical directions the LED reactions use. Fitted (ridge regression) to
// recordings of tilting right / back, sliding right / back, twisting clockwise
// and pushing down on an MK2. Note that sliding the knob produces almost the
// opposite sensor signal of tilting it the same way, so the two cannot be told
// apart: these weights follow the tilt direction, the "dir_follow" setting
// switches to the slide direction.
const float MOTION_TO_RIGHT[6] = {-0.715f, 0.014f, 0.110f, -0.183f, -0.564f, 0.246f};
const float MOTION_TO_BACK[6] = {0.099f, 0.667f, -0.670f, -0.678f, -0.074f, -0.098f};
const float MOTION_TO_TWIST_CW[6] = {-0.157f, -0.102f, -0.204f, -0.117f, 0.024f, 0.794f};
const float MOTION_TO_PUSH[6] = {-0.155f, -0.232f, 0.681f, -0.004f, 0.274f, 0.070f};

// FSM timing
const long IDLE_SLEEP_TIMEOUT_MS = 2 * 60 * 1000;

}  // namespace Config
