#pragma once
#include <Arduino.h>

// Factory self-test registers 0x0D..0x10, used as a per-chip fingerprint
const uint8_t IMU_FINGERPRINT_LEN = 4;

// Starts I2C and the MPU-6050 (library defaults: +/-2 g, DLPF off). Returns false if it doesn't answer.
bool imuBegin();

// Reads one sample and timestamps it immediately after the read. Raw accelerometer LSB.
void imuReadAccel(int16_t &ax, int16_t &ay, int16_t &az, unsigned long &tMicros);

// Same read, returning only raw az in LSB.
int16_t imuReadAz(unsigned long &tMicros);

// Reads the 4 factory self-test bytes. Returns false on an I2C error.
bool imuReadFingerprint(uint8_t fp[IMU_FINGERPRINT_LEN]);
