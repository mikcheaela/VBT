#include "calibration.h"
#include <EEPROM.h>
#include <stddef.h>
#include <string.h>

static uint8_t crc8(const uint8_t *data, size_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++)
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}

static uint8_t calChecksum(const Calibration &cal) {
  return crc8((const uint8_t *)&cal, offsetof(Calibration, checksum));
}

bool saveCalibration(Calibration &cal) {
  cal.magic = CAL_MAGIC;
  cal.version = CAL_VERSION;
  cal.checksum = calChecksum(cal);
  EEPROM.put(CAL_EEPROM_ADDR, cal);     // only rewrites bytes that changed

  Calibration check;
  EEPROM.get(CAL_EEPROM_ADDR, check);
  return memcmp(&check, &cal, sizeof(Calibration)) == 0;
}

CalStatus loadCalibration(Calibration &cal, const uint8_t currentFingerprint[IMU_FINGERPRINT_LEN]) {
  EEPROM.get(CAL_EEPROM_ADDR, cal);
  if (cal.magic != CAL_MAGIC)              return CAL_EMPTY;      // blank EEPROM reads 0xFF
  if (cal.version != CAL_VERSION)          return CAL_BAD_VERSION;
  if (cal.checksum != calChecksum(cal))    return CAL_BAD_CHECKSUM;
  if (memcmp(cal.fingerprint, currentFingerprint, IMU_FINGERPRINT_LEN) != 0) return CAL_SENSOR_CHANGED;
  return CAL_OK;
}

const __FlashStringHelper *calStatusText(CalStatus s) {
  switch (s) {
    case CAL_OK:             return F("OK");
    case CAL_EMPTY:          return F("no calibration stored");
    case CAL_BAD_VERSION:    return F("stored calibration is from an older format");
    case CAL_BAD_CHECKSUM:   return F("stored calibration is corrupted");
    case CAL_SENSOR_CHANGED: return F("sensor has changed since calibration");
  }
  return F("unknown");
}
