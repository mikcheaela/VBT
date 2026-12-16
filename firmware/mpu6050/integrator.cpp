#include "integrator.h"

void VelocityIntegrator::add(float a, unsigned long tMicros) {
  if (havePrev) {
    dtUs = tMicros - prevT;                 // unsigned subtraction survives micros() rollover
    float dt = dtUs / 1e6;
    v += 0.5 * (prevA + a) * dt;            // trapezoid
  }
  prevA = a;
  prevT = tMicros;
  havePrev = true;
}
