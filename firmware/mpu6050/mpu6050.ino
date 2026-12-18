#include "config.h"
#include <imu.h>
#include <calibration.h>
#include "kalman.h"
#include "integrator.h"
#include "output.h"

const float G = 9.8;       // m/s^2 per g
const float Q = 1000.0;    // temporary value until the Kalman redesign

Calibration cal;
Kalman kf;
VelocityIntegrator integ;

void halt(const __FlashStringHelper *msg) {
  Serial.println(msg);
  while (true);
}

void setup() {
  outputBegin();

  Serial.println(F("Initializing MPU..."));
  if (!imuBegin()) halt(F("MPU6050 connection failed"));

  uint8_t fp[IMU_FINGERPRINT_LEN];
  if (!imuReadFingerprint(fp)) halt(F("Could not read the sensor fingerprint"));

  CalStatus status = loadCalibration(cal, fp);
  if (status != CAL_OK) {
    Serial.print(F("Calibration: "));
    Serial.println(calStatusText(status));
    halt(F("Run tools/mpu6050_calibrate first."));
  }

  Serial.print(F("Calibration loaded: baseline="));
  Serial.print(cal.baseline, 1);
  Serial.print(F(" ideal="));
  Serial.print(cal.ideal, 1);
  Serial.print(F(" R="));
  Serial.println(cal.R, 1);

  kf.begin(cal.R, Q);
}

void loop() {
  // 1) acquire
  unsigned long t;
  int16_t ax, ay, az;
  imuReadAccel(ax, ay, az, t);

  // 2) filter, remove gravity, convert to m/s^2
  float a = (kf.update(az) - cal.baseline) / cal.ideal * G;

  // 3) integrate
  integ.add(a, t);

  // 4) report
#ifdef LOG_MODE
  float rawA = (az - cal.baseline) / cal.ideal * G;
#else
  float rawA = 0;
#endif
  outputSample(rawA, a, integ.velocity(), integ.lastDtUs(), t, ax, ay);
}