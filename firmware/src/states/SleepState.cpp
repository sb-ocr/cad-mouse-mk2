#include "states/SleepState.h"

#include <Arduino.h>

#include "Config.h"
#include "Controllers.h"
#include "StateMachine.h"

void SleepState::enter() {
  ledController.startBreathe(Config::LED_SLEEP_COLOR, 0);
}

void SleepState::update() {
  ledController.updateBreathe();
  inputController.update();

  if (inputController.takeActivity()) {
    stateMachine.changeState(&StateMachine::idleState);
    return;
  }
}

void SleepState::exit() {}
