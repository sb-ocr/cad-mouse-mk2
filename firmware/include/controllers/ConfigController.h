#pragma once

#include <Arduino.h>

// Line based configuration protocol on the USB serial port (115200 baud).
// Replies start with '@' so they can be told apart from telemetry ('>').
//
//   get                 -> @cfg {json with all settings}
//   set <key> <value>   -> @ok <key> <value>   (applied immediately)
//   save                -> @ok save            (persist to flash)
//   load                -> @cfg {...}          (re-read from flash)
//   defaults            -> @cfg {...}          (factory defaults, not saved)
//   cal                 -> @ok cal             (recalibrate the rest pose)
//   info                -> @info {...}          (firmware, LED count, LED refresh rate)
//   led_test <n>        -> @ok led_test <n>     (light only LED n, -1 = normal)
//   help                -> @help ...
//
// Errors are reported as "@err <message>". tools/configurator is a GUI for it.
class ConfigController {
 public:
  void begin();
  void update();

 private:
  void handleLine(char* line);
  void printConfig();
  bool setValue(const char* key, const char* value);

  char buffer_[96] = {};
  size_t length_ = 0;
  bool overflow_ = false;
};
