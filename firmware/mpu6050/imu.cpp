#include "imu.h"
#include <Wire.h>
#include "MPU6050.h"

static MPU6050 mpu;
static const uint8_t MPU_ADDR = 0x68;
static const uint8_t REG_SELF_TEST_X = 0x0D;

bool imuBegin() {
  Wire.begin();
  mpu.initialize();
  return mpu.testConnection();
}

void imuReadAccel(int16_t &ax, int16_t &ay, int16_t &az, unsigned long &tMicros) {
  int16_t gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);   // same read as before, so timing is unchanged
  tMicros = micros();
}

int16_t imuReadAz(unsigned long &tMicros) {
  int16_t ax, ay, az;
  imuReadAccel(ax, ay, az, tMicros);
  return az;
}

bool imuReadFingerprint(uint8_t fp[IMU_FINGERPRINT_LEN]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_SELF_TEST_X);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, IMU_FINGERPRINT_LEN) != IMU_FINGERPRINT_LEN) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < IMU_FINGERPRINT_LEN; i++) fp[i] = Wire.read();
  return true;
}
