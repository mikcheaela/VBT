#pragma once

// One-state Kalman filter (redesign planned). One sample per update() call.
class Kalman {
public:
  void begin(float r, float q);   // P starts equal to R
  float update(float z);          // returns the new estimate
  float gain() const { return K; }

private:
  const float H = 1.0;
  float R = 0;
  float Q = 0;
  float P = 0;
  float U_hat = 0;
  float K = 0;
  bool initialized = false;
};
