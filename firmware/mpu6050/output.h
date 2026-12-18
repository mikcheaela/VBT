#pragma once
#include <Arduino.h>

void outputBegin();   // starts Serial at the mode's baud rate

// Called once per sample. Status mode prints every PRINT_INTERVAL_US, log mode prints every sample.
// ax, ay are raw LSB; they are only printed in log mode (for tilt analysis).
void outputSample(float rawA, float a, float v, unsigned long dtUs, unsigned long tMicros,
                  int16_t ax, int16_t ay);