#include "kalman.h"

void Kalman::begin(float r, float q) {
  R = r;
  Q = q;
  P = r;
  initialized = false;
}

float Kalman::update(float z) {
  if (!initialized) {                      // first sample seeds the estimate
    U_hat = z;
    initialized = true;
    return U_hat;
  }
  K = (P * H) / (H * P * H + R);           // update kalman gain
  U_hat = U_hat + K * (z - H * U_hat);     // update estimation
  P = (1 - K * H) * P + Q;                 // update error covariance
  return U_hat;
}
