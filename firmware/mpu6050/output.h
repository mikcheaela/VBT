#pragma once

void outputBegin();   // starts Serial at the mode's baud rate

// Called once per sample. Status mode prints every PRINT_INTERVAL_US, log mode prints every sample.
void outputSample(float rawA, float a, float v, unsigned long dtUs, unsigned long tMicros);
