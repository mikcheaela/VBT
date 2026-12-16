/*
  VBT collar calibration
  Measures baseline, ideal (Z sensitivity) and R for the attached sensor and saves them,
  with the sensor's fingerprint, to the Nano's EEPROM. The firmware refuses to run without them.

  Procedure: Z up (flat, chip facing up) -> flip upside down (Z down) -> confirm save.
  Keep your hands off the collar while it measures.
  Serial Monitor: 115200 baud. When asked for a key, type any letter and press Enter.
*/

#include <imu.h>
#include <calibration.h>
#include <math.h>

const int   SAMPLES = 50;                // samples per batch
const int   BATCHES = 10;                // batches per run
const int   RUNS    = 5;                 // runs per orientation, combined with the median
const float BUMP_RATIO = 1.3;            // warn if a run's R is this far above the median
const float NOMINAL_LSB_PER_G = 16384.0;
const float MAX_SCALE_ERROR = 0.10;      // refuse to save if ideal is more than 10% off nominal

float readings[SAMPLES];
Calibration cal;

// Your calcMeanVariance, returning both values
void calcMeanVariance(float data[], float &mean, float &variance) {
  mean = 0;
  for (int i = 0; i < SAMPLES; i++) mean += data[i];
  mean /= SAMPLES;

  variance = 0;
  for (int i = 0; i < SAMPLES; i++) variance += (data[i] - mean) * (data[i] - mean);
  variance /= (SAMPLES - 1);  // sample variance, n-1 denominator
}

// Median of n values (n odd). Sorts a copy so the caller's array keeps its run order.
float median(const float v[], int n) {
  float s[RUNS];
  for (int i = 0; i < n; i++) s[i] = v[i];
  for (int i = 1; i < n; i++) {            // insertion sort
    float x = s[i];
    int j = i - 1;
    while (j >= 0 && s[j] > x) { s[j + 1] = s[j]; j--; }
    s[j + 1] = x;
  }
  return s[n / 2];
}

char waitForKey() {
  while (Serial.available()) Serial.read();
  while (!Serial.available()) {}
  char c = Serial.read();
  delay(20);
  while (Serial.available()) Serial.read();   // drop the line ending
  return c;
}

void halt(const __FlashStringHelper *msg) {
  Serial.println(msg);
  while (true);
}

// Measures RUNS runs at the current orientation, printing each run.
void measureRuns(float runMean[], float runR[]) {
  unsigned long t;
  for (int r = 0; r < RUNS; r++) {
    float sumMean = 0, sumVar = 0;
    for (int b = 0; b < BATCHES; b++) {
      for (int i = 0; i < SAMPLES; i++) readings[i] = imuReadAz(t);
      float mean, variance;
      calcMeanVariance(readings, mean, variance);
      sumMean += mean;
      sumVar += variance;
    }
    runMean[r] = sumMean / BATCHES;
    runR[r] = sumVar / BATCHES;

    Serial.print(F("  Run "));
    Serial.print(r + 1);
    Serial.print(F(": mean = "));
    Serial.print(runMean[r], 1);
    Serial.print(F(", R = "));
    Serial.println(runR[r], 1);
  }
}

// Prints a warning for every run whose R is well above the median. Returns how many.
int warnBumpedRuns(const float runR[], float medianR) {
  int bumped = 0;
  for (int r = 0; r < RUNS; r++) {
    if (runR[r] > BUMP_RATIO * medianR) {
      Serial.print(F("  WARNING: run "));
      Serial.print(r + 1);
      Serial.print(F(" R is "));
      Serial.print(runR[r] / medianR, 2);
      Serial.println(F("x the median. It was probably bumped."));
      bumped++;
    }
  }
  return bumped;
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("VBT collar calibration"));

  if (!imuBegin()) halt(F("MPU6050 connection failed"));

  uint8_t fp[IMU_FINGERPRINT_LEN];
  if (!imuReadFingerprint(fp)) halt(F("Could not read the sensor fingerprint"));
  bool fpEmpty = true;
  for (uint8_t i = 0; i < IMU_FINGERPRINT_LEN; i++) if (fp[i] != 0) fpEmpty = false;
  if (fpEmpty) Serial.println(F("WARNING: this chip has no factory self-test codes, so sensor-swap detection won't work."));

  float upMean[RUNS], upR[RUNS], downMean[RUNS], downR[RUNS];

  // ---- Step 1: Z up ----
  Serial.println(F("\nStep 1/2: place the collar flat with the chip facing up (Z up)."));
  Serial.println(F("Hands off, then send any key."));
  waitForKey();
  delay(500);
  measureRuns(upMean, upR);
  float R  = median(upR, RUNS);
  float up = median(upMean, RUNS);
  int bumped = warnBumpedRuns(upR, R);

  // ---- Step 2: Z down ----
  Serial.println(F("\nStep 2/2: flip it upside down (Z down)."));
  Serial.println(F("Hands off, then send any key."));
  waitForKey();
  delay(500);
  measureRuns(downMean, downR);
  float down = median(downMean, RUNS);
  bumped += warnBumpedRuns(downR, median(downR, RUNS));

  // ---- Compute and check ----
  float ideal  = (up - down) / 2.0;
  float offset = (up + down) / 2.0;

  if (up <= 0 || down >= 0 || fabs(ideal / NOMINAL_LSB_PER_G - 1.0) > MAX_SCALE_ERROR) {
    Serial.print(F("\nResults don't make sense: up = "));
    Serial.print(up, 1);
    Serial.print(F(", down = "));
    Serial.println(down, 1);
    halt(F("Was it flipped between steps? Nothing was saved. Reset the board to try again."));
  }

  Serial.println(F("\nResults"));
  Serial.print(F("  baseline = ")); Serial.print(up, 1);     Serial.println(F(" LSB (Z up)"));
  Serial.print(F("  ideal    = ")); Serial.print(ideal, 1);  Serial.println(F(" LSB/g"));
  Serial.print(F("  offset   = ")); Serial.print(offset, 1); Serial.println(F(" LSB (for reference, not stored)"));
  Serial.print(F("  R        = ")); Serial.print(R, 1);      Serial.println(F(" LSB^2"));
  Serial.print(F("  sensor   = "));
  for (uint8_t i = 0; i < IMU_FINGERPRINT_LEN; i++) {
    if (fp[i] < 0x10) Serial.print('0');
    Serial.print(fp[i], HEX);
    Serial.print(' ');
  }
  Serial.println();
  if (bumped > 0) Serial.println(F("  Some runs looked bumped. The median ignores them, but consider redoing it."));

  // ---- Save ----
  Serial.println(F("\nSend 'y' to save to EEPROM, anything else to discard."));
  char c = waitForKey();
  if (c != 'y' && c != 'Y') halt(F("Discarded. Nothing was saved."));

  for (uint8_t i = 0; i < IMU_FINGERPRINT_LEN; i++) cal.fingerprint[i] = fp[i];
  cal.baseline = up;
  cal.ideal = ideal;
  cal.R = R;

  if (saveCalibration(cal)) Serial.println(F("Saved and verified. You can upload the firmware now."));
  else                      Serial.println(F("EEPROM verify failed. Try again."));
}

void loop() {}
