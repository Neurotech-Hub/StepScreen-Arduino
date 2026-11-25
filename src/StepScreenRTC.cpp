#include "StepScreenRTC.h"

#include <RTClib.h>
#include <stdio.h>

namespace {

RTC_PCF8523 rtc;

// PCF8523 Control_1 (0x00): CAP_SEL is bit 7.
//   0 = 7 pF internal load (default; matches a 7 pF crystal, no external C)
//   1 = 12.5 pF
constexpr uint8_t kPcf8523Control1 = 0x00;
constexpr uint8_t kPcf8523CapSel = 0x80;

void printDateTime(const DateTime &dt) {
  char buf[] = "YYYY-MM-DD hh:mm:ss";
  dt.toString(buf);
  Serial.print(buf);
}

// RTClib has no CAP_SEL helper; write Control_1 over Wire after begin().
bool configureCrystalLoad7pF(TwoWire *wire) {
  if (wire == nullptr) {
    return false;
  }

  wire->beginTransmission(STEPSCREEN_RTC_I2C_ADDR);
  wire->write(kPcf8523Control1);
  if (wire->endTransmission(false) != 0) {
    return false;
  }
  if (wire->requestFrom((uint8_t)STEPSCREEN_RTC_I2C_ADDR, (uint8_t)1) != 1) {
    return false;
  }
  const uint8_t control1 = (uint8_t)wire->read();

  const uint8_t updated = (uint8_t)(control1 & ~kPcf8523CapSel);
  if (updated == control1) {
    return true; // already 7 pF
  }

  wire->beginTransmission(STEPSCREEN_RTC_I2C_ADDR);
  wire->write(kPcf8523Control1);
  wire->write(updated);
  return wire->endTransmission() == 0;
}

} // namespace

bool StepScreenRTC::begin(TwoWire *wire) {
  _ready = rtc.begin(wire);
  if (_ready) {
    // Explicitly select 7 pF so we do not rely on power-on default alone.
    (void)configureCrystalLoad7pF(wire);
  }
  return _ready;
}

bool StepScreenRTC::syncFromBuildTimeIfNeeded(const char *buildDate,
                                              const char *buildTimeStr) {
  if (!_ready || buildDate == nullptr || buildTimeStr == nullptr) {
    return false;
  }

  const DateTime buildTime(buildDate, buildTimeStr);
  const DateTime now = rtc.now();
  const bool needsSync = !rtc.initialized() || rtc.lostPower() ||
                         now.year() < 2020 ||
                         now.unixtime() < buildTime.unixtime();

  if (!needsSync) {
    return false;
  }

  rtc.adjust(buildTime);

  Serial.print(F("RTC synced to build time: "));
  printDateTime(buildTime);
  Serial.println();

  return true;
}

void StepScreenRTC::formatInfoBar(char *buf, size_t len) const {
  if (buf == nullptr || len == 0) {
    return;
  }

  if (!_ready) {
    snprintf(buf, len, "-- --:--");
    return;
  }

  const DateTime now = rtc.now();
  snprintf(buf, len, "%02u-%02u %02u:%02u", now.month(), now.day(),
           now.hour(), now.minute());
}

void StepScreenRTC::formatLogTimestamp(char *buf, size_t len) const {
  if (buf == nullptr || len == 0) {
    return;
  }

  if (!_ready) {
    buf[0] = '\0';
    return;
  }

  const DateTime now = rtc.now();
  snprintf(buf, len, "%04u-%02u-%02u %02u:%02u:%02u", now.year(), now.month(),
           now.day(), now.hour(), now.minute(), now.second());
}
