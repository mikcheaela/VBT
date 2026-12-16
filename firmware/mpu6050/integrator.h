#pragma once

// Trapezoidal velocity integration, one sample at a time.
class VelocityIntegrator {
public:
  void add(float a, unsigned long tMicros);         // a in m/s^2
  float velocity() const { return v; }              // m/s
  unsigned long lastDtUs() const { return dtUs; }   // 0 until the second sample

private:
  float v = 0;
  float prevA = 0;
  unsigned long prevT = 0;
  unsigned long dtUs = 0;
  bool havePrev = false;
};
