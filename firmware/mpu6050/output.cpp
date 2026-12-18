#include <Arduino.h>
#include "config.h"
#include "output.h"

void outputBegin() {
  Serial.begin(BAUD);
}

#ifdef LOG_MODE

// X and Y aren't calibrated, so they use the nominal scale: 9.8 m/s^2 per 16384 LSB
const float NOMINAL_MS2_PER_LSB = 9.8 / 16384.0;

void outputSample(float rawA, float a, float v, unsigned long dtUs, unsigned long tMicros,
                  int16_t ax, int16_t ay) {
  (void)tMicros;
  Serial.print(rawA, 3);
  Serial.print(',');
  Serial.print(a, 3);
  Serial.print(',');
  Serial.print(v, 4);
  Serial.print(',');
  Serial.print(dtUs / 1000.0, 3);
  Serial.print(',');
  Serial.print(ax * NOMINAL_MS2_PER_LSB, 3);
  Serial.print(',');
  Serial.println(ay * NOMINAL_MS2_PER_LSB, 3);
}

#else

// Loop timing stats for the current status window
static unsigned long dtSum = 0;
static unsigned long dtCount = 0;
static unsigned long dtMin = 0xFFFFFFFF;
static unsigned long dtMax = 0;
static unsigned long lastPrint = 0;

void outputSample(float rawA, float a, float v, unsigned long dtUs, unsigned long tMicros,
                  int16_t ax, int16_t ay) {
  (void)rawA;
  (void)ax;
  (void)ay;
  if (dtUs > 0) {
    dtSum += dtUs;
    dtCount++;
    if (dtUs < dtMin) dtMin = dtUs;
    if (dtUs > dtMax) dtMax = dtUs;
  }
  if (tMicros - lastPrint < PRINT_INTERVAL_US) return;
  lastPrint = tMicros;

  Serial.print(F("a="));
  Serial.print(a, 3);
  Serial.print(F(" v="));
  Serial.print(v, 4);
  if (dtCount > 0) {
    Serial.print(F(" dt="));
    Serial.print(dtSum / dtCount);
    Serial.print(F(" ("));
    Serial.print(dtMin);
    Serial.print(F("-"));
    Serial.print(dtMax);
    Serial.print(F(")"));
  }
  Serial.println();

  dtSum = 0;
  dtCount = 0;
  dtMin = 0xFFFFFFFF;
  dtMax = 0;
}

#endif