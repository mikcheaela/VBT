#pragma once
#include <Arduino.h>
#include "imu.h"

// Stored in the Nano's EEPROM by tools/mpu6050_calibrate, read by the firmware at startup.
struct Calibration {
  uint32_t magic;                            // CAL_MAGIC when written by the calibration tool
  uint8_t  version;                          // CAL_VERSION; bump it whenever this struct changes
  uint8_t  fingerprint[IMU_FINGERPRINT_LEN]; // sensor that was calibrated
  float    baseline;                         // raw az at rest with Z up, LSB
  float    ideal;                            // Z sensitivity, LSB per g
  float    R;                                // raw az variance at rest, LSB^2
  uint8_t  checksum;                         // CRC-8 of every byte above
};

const uint32_t CAL_MAGIC       = 0x56424331;  // "VBC1"
const uint8_t  CAL_VERSION     = 1;
const int      CAL_EEPROM_ADDR = 0;

enum CalStatus { CAL_OK, CAL_EMPTY, CAL_BAD_VERSION, CAL_BAD_CHECKSUM, CAL_SENSOR_CHANGED };

// Fills magic, version and checksum, writes to EEPROM, then reads back to verify.
bool saveCalibration(Calibration &cal);

// Reads EEPROM and validates it against the sensor that is attached now.
CalStatus loadCalibration(Calibration &cal, const uint8_t currentFingerprint[IMU_FINGERPRINT_LEN]);

const __FlashStringHelper *calStatusText(CalStatus s);
