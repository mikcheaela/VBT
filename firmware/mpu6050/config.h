#pragma once

// Output mode. Uncomment LOG_MODE to stream every sample as CSV (Serial Plotter or PC):
//   raw_a, filt_a, v, dt_ms, ax, ay     (m/s^2, m/s^2, m/s, ms, m/s^2, m/s^2) at 500000 baud
//   ax, ay use the nominal 16384 LSB/g (X and Y aren't calibrated); they're for tilt analysis
// Leave it commented for one status line every 100 ms at 115200 baud.
// Lives in a header so every .cpp sees the same setting.
// #define LOG_MODE

#ifdef LOG_MODE
const long BAUD = 500000;
#else
const long BAUD = 115200;
#endif

const unsigned long PRINT_INTERVAL_US = 100000;   // status line period