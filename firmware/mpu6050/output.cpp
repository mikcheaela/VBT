#include <Arduino.h>
#include "config.h"
#include "output.h"

void outputBegin() {
  Serial.begin(BAUD);
}

#ifdef LOG_MODE

void outputSample(float rawA, float a, float v, unsigned long dtUs, unsigned long tMicros) {
  (void)tMicros;
  Serial.print(rawA, 3);
  Serial.print(',');
  Serial.print(a, 3);
  Serial.print(',');
  Serial.print(v, 4);
  Serial.print(',');
  Serial.println(dtUs / 1000.0, 3);
}

#else

// Loop timing stats for the current status window
static unsigned long dtSum = 0;
static unsigned long dtCount = 0;
static unsigned long dtMin = 0xFFFFFFFF;
static unsigned long dtMax = 0;
static unsigned long lastPrint = 0;

void outputSample(float rawA, float a, float v, unsigned long dtUs, unsigned long tMicros) {
  (void)rawA;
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
