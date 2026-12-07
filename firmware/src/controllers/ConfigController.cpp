#include "controllers/ConfigController.h"

#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "Config.h"
#include "Controllers.h"
#include "Settings.h"

namespace {

const char* kFirmwareVersion = "mk2-ambient-2";

enum class Type { U8, I8, U16, F32, Color };

struct Param {
  const char* key;
  Type type;
  void* ptr;
  float min;
  float max;
};

// Every runtime setting that can be read and written over serial.
const Param kParams[] = {
    {"effect", Type::U8, &settings.effect, 0, 2},
    {"color", Type::Color, &settings.color, 0, 0},
    {"brightness", Type::U8, &settings.brightness, 0, 255},
    {"speed", Type::F32, &settings.speed, 0, 10},
    {"depth", Type::F32, &settings.depth, 0, 1},
    {"detail", Type::F32, &settings.detail, 0, 1},
    {"led_angle", Type::F32, &settings.ledAngle, 0, 360},
    {"led_dir", Type::I8, &settings.ledDirection, -1, 1},
    {"dir_style", Type::U8, &settings.dirStyle, 0, 3},
    {"dir_color", Type::Color, &settings.dirColor, 0, 0},
    {"dir_gain", Type::F32, &settings.dirGain, 0, 5},
    {"dir_width", Type::F32, &settings.dirWidth, 0, 1},
    {"dir_follow", Type::U8, &settings.dirFollow, 0, 1},
    {"twist_style", Type::U8, &settings.twistStyle, 0, 3},
    {"twist_color", Type::Color, &settings.twistColor, 0, 0},
    {"twist_gain", Type::F32, &settings.twistGain, 0, 5},
    {"twist_speed", Type::F32, &settings.twistSpeed, 0, 5},
    {"twist_tail", Type::F32, &settings.twistTail, 0.2f, 6},
    {"twist_count", Type::U8, &settings.twistCount, 1, 4},
    {"push_style", Type::U8, &settings.pushStyle, 0, 2},
    {"push_color", Type::Color, &settings.pushColor, 0, 0},
    {"push_gain", Type::F32, &settings.pushGain, 0, 5},
    {"button_style", Type::U8, &settings.buttonStyle, 0, 2},
    {"button_color", Type::Color, &settings.buttonColor, 0, 0},
    {"attack_ms", Type::F32, &settings.attackMs, 5, 500},
    {"fade_ms", Type::F32, &settings.fadeMs, 20, 5000},
    {"gain_tx", Type::F32, &settings.gainT[0], 0, 200},
    {"gain_ty", Type::F32, &settings.gainT[1], 0, 200},
    {"gain_tz", Type::F32, &settings.gainT[2], 0, 200},
    {"gain_rx", Type::F32, &settings.gainR[0], 0, 200},
    {"gain_ry", Type::F32, &settings.gainR[1], 0, 200},
    {"gain_rz", Type::F32, &settings.gainR[2], 0, 200},
    {"dead_t", Type::F32, &settings.deadT, 0, 200},
    {"dead_r", Type::F32, &settings.deadR, 0, 200},
    {"smooth", Type::F32, &settings.smoothTau, 0, 1},
    {"sleep_min", Type::U16, &settings.sleepMinutes, 0, 1440},
    {"telemetry", Type::U8, &settings.telemetry, 0, 1},
};

const Param* findParam(const char* key) {
  for (const Param& p : kParams) {
    if (strcmp(p.key, key) == 0) {
      return &p;
    }
  }
  return nullptr;
}

void printValue(const Param& p) {
  switch (p.type) {
    case Type::U8:
      Serial.print(*static_cast<uint8_t*>(p.ptr));
      break;
    case Type::I8:
      Serial.print(*static_cast<int8_t*>(p.ptr));
      break;
    case Type::U16:
      Serial.print(*static_cast<uint16_t*>(p.ptr));
      break;
    case Type::F32:
      Serial.print(*static_cast<float*>(p.ptr), 3);
      break;
    case Type::Color: {
      char hex[10];
      snprintf(hex, sizeof(hex), "\"%06lX\"",
               static_cast<unsigned long>(*static_cast<uint32_t*>(p.ptr) & 0xFFFFFF));
      Serial.print(hex);
      break;
    }
  }
}

}  // namespace

void ConfigController::begin() {
  length_ = 0;
  overflow_ = false;
}

void ConfigController::update() {
  while (Serial.available() > 0) {
    const int c = Serial.read();
    if (c < 0) {
      return;
    }
    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      buffer_[length_] = '\0';
      if (overflow_) {
        Serial.println("@err line too long");
      } else if (length_ > 0) {
        handleLine(buffer_);
      }
      length_ = 0;
      overflow_ = false;
      continue;
    }
    if (length_ < sizeof(buffer_) - 1) {
      buffer_[length_++] = static_cast<char>(c);
    } else {
      overflow_ = true;
    }
  }
}

void ConfigController::printConfig() {
  Serial.print("@cfg {");
  bool first = true;
  for (const Param& p : kParams) {
    if (!first) {
      Serial.print(',');
    }
    first = false;
    Serial.print('"');
    Serial.print(p.key);
    Serial.print("\":");
    printValue(p);
  }
  Serial.println('}');
}

bool ConfigController::setValue(const char* key, const char* value) {
  const Param* p = findParam(key);
  if (p == nullptr) {
    Serial.print("@err unknown key ");
    Serial.println(key);
    return false;
  }

  if (p->type == Type::Color) {
    const char* hex = value;
    if (hex[0] == '#') hex++;
    bool valid = strlen(hex) == 6;
    for (int i = 0; valid && i < 6; i++) {
      valid = isxdigit(static_cast<unsigned char>(hex[i])) != 0;
    }
    if (!valid) {
      Serial.println("@err color must be RRGGBB");
      return false;
    }
    *static_cast<uint32_t*>(p->ptr) = strtoul(hex, nullptr, 16);
  } else {
    char* end = nullptr;
    float v = strtof(value, &end);
    if (end == value || *end != '\0' || !isfinite(v)) {
      Serial.println("@err not a number");
      return false;
    }
    if (v < p->min) v = p->min;
    if (v > p->max) v = p->max;
    switch (p->type) {
      case Type::U8:
        *static_cast<uint8_t*>(p->ptr) = static_cast<uint8_t>(v + 0.5f);
        break;
      case Type::I8:
        *static_cast<int8_t*>(p->ptr) =
            static_cast<int8_t>(v < 0 ? v - 0.5f : v + 0.5f);
        break;
      case Type::U16:
        *static_cast<uint16_t*>(p->ptr) = static_cast<uint16_t>(v + 0.5f);
        break;
      case Type::F32:
        *static_cast<float*>(p->ptr) = v;
        break;
      case Type::Color:
        break;
    }
  }

  // The ring direction is a sign, never zero.
  if (settings.ledDirection == 0) {
    settings.ledDirection = 1;
  }

  Serial.print("@ok ");
  Serial.print(p->key);
  Serial.print(' ');
  printValue(*p);
  Serial.println();
  return true;
}

void ConfigController::handleLine(char* line) {
  char* cmd = strtok(line, " \t");
  if (cmd == nullptr) {
    return;
  }

  if (strcmp(cmd, "get") == 0) {
    printConfig();
  } else if (strcmp(cmd, "set") == 0) {
    char* key = strtok(nullptr, " \t");
    char* value = strtok(nullptr, " \t");
    if (key == nullptr || value == nullptr) {
      Serial.println("@err usage: set <key> <value>");
      return;
    }
    setValue(key, value);
  } else if (strcmp(cmd, "save") == 0) {
    Serial.println(SettingsStore::save(settings) ? "@ok save" : "@err save failed");
  } else if (strcmp(cmd, "load") == 0) {
    SettingsStore::load(settings);
    printConfig();
  } else if (strcmp(cmd, "defaults") == 0) {
    SettingsStore::loadDefaults(settings);
    printConfig();
  } else if (strcmp(cmd, "cal") == 0) {
    inputController.requestCalibration();
    Serial.println("@ok cal");
  } else if (strcmp(cmd, "led_test") == 0) {
    char* value = strtok(nullptr, " \t");
    const int index = (value != nullptr) ? atoi(value) : -1;
    ledController.setTestLed(index < Config::LED_COUNT ? index : -1);
    // Wake the device (and keep it awake) so the LED is actually visible.
    inputController.noteActivity();
    Serial.print("@ok led_test ");
    Serial.println(index < Config::LED_COUNT ? index : -1);
  } else if (strcmp(cmd, "info") == 0) {
    Serial.print("@info {\"fw\":\"");
    Serial.print(kFirmwareVersion);
    Serial.print("\",\"leds\":");
    Serial.print(Config::LED_COUNT);
    Serial.print(",\"led_hz\":");
    Serial.print(ledController.outputHz(), 0);
    Serial.println('}');
  } else if (strcmp(cmd, "help") == 0) {
    Serial.println("@help get | set <key> <value> | save | load | defaults | cal | info | led_test <n>");
  } else {
    Serial.print("@err unknown command ");
    Serial.println(cmd);
  }
}
