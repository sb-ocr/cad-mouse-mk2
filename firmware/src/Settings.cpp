#include "Settings.h"

#include <EEPROM.h>
#include <string.h>

#include "Config.h"

Settings settings;

namespace {

// Bump kVersion when existing fields of Settings change or move, so stale data
// in flash is ignored instead of being misread. Appending fields needs no bump.
const uint32_t kMagic = 0x434D4B32;  // "CMK2"
const uint16_t kVersion = 2;
const size_t kEepromSize = 256;

struct __attribute__((packed)) Header {
  uint32_t magic;
  uint16_t version;
  uint16_t size;
};

uint32_t checksum(const uint8_t* data, size_t len) {
  uint32_t h = 2166136261u;  // FNV-1a
  for (size_t i = 0; i < len; i++) {
    h ^= data[i];
    h *= 16777619u;
  }
  return h;
}

bool eepromReady = false;

void ensureEeprom() {
  if (!eepromReady) {
    EEPROM.begin(kEepromSize);
    eepromReady = true;
  }
}

}  // namespace

static_assert(sizeof(Header) + sizeof(Settings) + sizeof(uint32_t) <= kEepromSize,
              "Settings do not fit into the emulated EEPROM");

namespace SettingsStore {

void loadDefaults(Settings& s) {
  s.effect = Config::LED_EFFECT;
  s.color = Config::LED_IDLE_COLOR;
  s.brightness = Config::LED_BRIGHTNESS;
  s.speed = Config::LED_PLASMA_SPEED;
  s.depth = Config::LED_PLASMA_DEPTH;
  s.detail = Config::LED_PLASMA_DETAIL;

  s.ledAngle = Config::LED_ANGLE;
  s.ledDirection = Config::LED_DIRECTION;

  s.dirStyle = Config::LED_DIR_STYLE;
  s.dirColor = Config::LED_REACTION_COLOR;
  s.dirGain = Config::LED_DIR_GAIN;
  s.dirWidth = Config::LED_DIR_WIDTH;
  s.dirFollow = Config::LED_DIR_FOLLOW;

  s.twistStyle = Config::LED_TWIST_STYLE;
  s.twistColor = Config::LED_REACTION_COLOR;
  s.twistGain = Config::LED_TWIST_GAIN;
  s.twistSpeed = Config::LED_TWIST_SPEED;
  s.twistTail = Config::LED_TWIST_TAIL;
  s.twistCount = Config::LED_TWIST_COUNT;

  s.pushStyle = Config::LED_PUSH_STYLE;
  s.pushColor = Config::LED_REACTION_COLOR;
  s.pushGain = Config::LED_PUSH_GAIN;

  s.buttonStyle = Config::LED_BUTTON_STYLE;
  s.buttonColor = Config::LED_REACTION_COLOR;

  s.fadeMs = Config::LED_FADE_MS;

  for (int i = 0; i < 3; i++) {
    s.gainT[i] = Config::GAIN_T[i];
    s.gainR[i] = Config::GAIN_R[i];
  }
  s.deadT = Config::DEAD_T;
  s.deadR = Config::DEAD_R;
  s.smoothTau = Config::SMOOTH_TAU_S;

  s.sleepMinutes = Config::IDLE_SLEEP_TIMEOUT_MS / 60000L;
  s.telemetry = Config::ENABLE_TELEMETRY ? 1 : 0;

  s.attackMs = Config::LED_ATTACK_MS;
}

bool load(Settings& s) {
  ensureEeprom();

  loadDefaults(s);

  Header h{};
  EEPROM.get(0, h);
  // New fields are only ever appended to Settings, so data saved by an older
  // firmware (smaller size) is still valid: it is read as a prefix and the
  // newer fields keep their defaults.
  if (h.magic != kMagic || h.version != kVersion || h.size == 0 ||
      h.size > sizeof(Settings)) {
    return false;
  }

  uint8_t stored[sizeof(Settings)];
  for (uint16_t i = 0; i < h.size; i++) {
    stored[i] = EEPROM.read(sizeof(Header) + i);
  }
  uint32_t sum = 0;
  EEPROM.get(sizeof(Header) + h.size, sum);
  if (sum != checksum(stored, h.size)) {
    return false;
  }

  memcpy(&s, stored, h.size);
  return true;
}

bool save(const Settings& s) {
  ensureEeprom();

  const Header h{kMagic, kVersion, sizeof(Settings)};
  const uint32_t sum =
      checksum(reinterpret_cast<const uint8_t*>(&s), sizeof(Settings));
  EEPROM.put(0, h);
  EEPROM.put(sizeof(Header), s);
  EEPROM.put(sizeof(Header) + sizeof(Settings), sum);
  return EEPROM.commit();
}

}  // namespace SettingsStore
