#include <Arduino.h>

#include "Config.h"
#include "Controllers.h"
#include "Settings.h"
#include "StateMachine.h"

InputController inputController;
LEDController ledController;
SensorController sensorController;
MotionController motionController;
HIDController hidController;
TelemetryController telemetryController;
ConfigController configController;

void setup() {
  // Initialize USB HID first
  hidController.begin();

  // The serial port is always opened: it carries telemetry (if enabled) and
  // the configuration protocol.
  Serial.begin(115200);
  delay(200);

  SettingsStore::load(settings);

  inputController.begin();
  ledController.begin();
  sensorController.begin();
  motionController.reset();
  telemetryController.begin();
  configController.begin();

  stateMachine.changeState(&StateMachine::calibratingState);
}

// Core 1: LED animation and output, independent of the sensor loop timing.
void loop1() {
  ledController.task();
  delayMicroseconds(200);
}

void loop() {
  hidController.task();
  configController.update();
  stateMachine.update();
}
