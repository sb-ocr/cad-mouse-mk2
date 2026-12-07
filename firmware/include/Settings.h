#pragma once

#include <Arduino.h>

// Runtime settings. Defaults come from Config.h; the values can be changed
// over the USB serial port (see ConfigController) and persisted to flash.
struct Settings {
  // Idle animation
  uint8_t effect;      // 0 = static, 1 = plasma, 2 = breathe
  uint32_t color;      // base colour, 0xRRGGBB
  uint8_t brightness;  // 0..255
  float speed;         // animation speed multiplier
  float depth;         // 0..1, how far the brightness varies
  float detail;        // 0..1, finer plasma structure

  // Ring orientation, in degrees clockwise from the back of the device as
  // seen from above (12 o'clock = 0, 3 o'clock = 90).
  float ledAngle;        // position of LED 0
  int8_t ledDirection;   // +1 = LED numbers increase clockwise, -1 = anticlockwise

  // Reaction to tilting / sliding the knob
  uint8_t dirStyle;  // 0 = off, 1 = glow, 2 = spot, 3 = gauge
  uint32_t dirColor;
  float dirGain;
  float dirWidth;    // 0..1
  uint8_t dirFollow;  // 0 = light the side the knob is tilted to, 1 = slid to

  // Reaction to twisting the knob (Rz)
  uint8_t twistStyle;  // 0 = off, 1 = comet, 2 = stripes, 3 = turn the idle pattern
  uint32_t twistColor;
  float twistGain;
  float twistSpeed;    // revolutions per second at full twist
  float twistTail;     // comet tail length in LEDs
  uint8_t twistCount;  // number of comets / stripes

  // Reaction to pushing / pulling the knob (Z)
  uint8_t pushStyle;  // 0 = off, 1 = tint, 2 = pulse
  uint32_t pushColor;
  float pushGain;

  // Reaction to the buttons
  uint8_t buttonStyle;  // 0 = off, 1 = flash ring, 2 = flash the button's side
  uint32_t buttonColor;

  float fadeMs;  // how long reactions linger after the input stops

  // Motion
  float gainT[3];
  float gainR[3];
  float deadT;
  float deadR;
  float smoothTau;

  // System
  uint16_t sleepMinutes;  // 0 = never sleep
  uint8_t telemetry;      // 0 / 1

  // Fields added later. Only ever append here (see SettingsStore::load).
  float attackMs;  // how fast reactions appear
};

namespace SettingsStore {

void loadDefaults(Settings& s);
// Loads the saved settings, falls back to defaults if none are stored.
bool load(Settings& s);
bool save(const Settings& s);

}  // namespace SettingsStore

extern Settings settings;
