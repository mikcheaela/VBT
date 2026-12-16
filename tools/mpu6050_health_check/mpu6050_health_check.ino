/*
  MPU-6050 Health Check
  Board:  GY-521 (MPU-6050) on an Arduino Nano
  Wiring: VCC->5V, GND->GND, SDA->A4, SCL->A5, AD0 unconnected

  Only uses Wire. Talks to the registers directly so no library can hide a
  failed read or quietly apply offsets.

  Tests
    1) I2C presence          wiring and power
    2) WHO_AM_I              genuine MPU-6050 die vs clone
    3) Register read-back    the bus can write and read back correctly
    4) Bus integrity         1000 reads: dropped reads, axes railed at 0x7FFF, frozen output
    5) Stationary stats      noise per axis, gyro bias, gravity magnitude, temperature
    6) Factory self-test     InvenSense's built-in actuation test (datasheet limit +/-14%)
    7) Six-position test     per-axis sensitivity and offset, gravity magnitude in every
                             orientation, axis alignment (orthogonality)

  Serial Monitor: 115200 baud. When asked for a key, type any letter and press Enter.
*/

#include <Wire.h>
#include <math.h>
#include <string.h>

// ---------------- Register map ----------------
const uint8_t REG_SELF_TEST_X  = 0x0D;   // 0x0D..0x10 hold the factory self-test codes
const uint8_t REG_SMPLRT_DIV   = 0x19;
const uint8_t REG_CONFIG       = 0x1A;
const uint8_t REG_GYRO_CONFIG  = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;
const uint8_t REG_PWR_MGMT_1   = 0x6B;
const uint8_t REG_WHO_AM_I     = 0x75;

const float LSB_PER_G   = 16384.0;   // +/-2 g range
const float LSB_PER_DPS = 131.0;     // +/-250 dps range

// ---------------- Globals ----------------
enum Result { PASS, WARN, FAIL };

uint8_t mpuAddr   = 0x68;
bool    isClone   = false;
bool    busClean  = true;
int     passCount = 0;
int     warnCount = 0;
int     failCount = 0;
float   flatAzMean = 0;
float   flatAzVar  = 0;

struct Sample { int16_t ax, ay, az, temp, gx, gy, gz; };

// Running mean and standard deviation (Welford), so no sample arrays are stored
struct Stat {
  long  n;
  float mean;
  float m2;
  void  reset()      { n = 0; mean = 0; m2 = 0; }
  void  add(float x) { n++; float d = x - mean; mean += d / n; m2 += d * (x - mean); }
  float var() const  { return (n > 1) ? m2 / (n - 1) : 0; }
  float sd()  const  { return sqrt(var()); }
};

const char *CH_NAME[6] = { "ax", "ay", "az", "gx", "gy", "gz" };
const char  AXIS_CHAR[3] = { 'X', 'Y', 'Z' };

// ---------------- I2C helpers ----------------
bool probe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t got = Wire.requestFrom(mpuAddr, n);
  if (got != n) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool readSample(Sample &s) {
  uint8_t b[14];
  if (!readRegs(REG_ACCEL_XOUT_H, b, 14)) return false;
  s.ax   = (int16_t)((b[0]  << 8) | b[1]);
  s.ay   = (int16_t)((b[2]  << 8) | b[3]);
  s.az   = (int16_t)((b[4]  << 8) | b[5]);
  s.temp = (int16_t)((b[6]  << 8) | b[7]);
  s.gx   = (int16_t)((b[8]  << 8) | b[9]);
  s.gy   = (int16_t)((b[10] << 8) | b[11]);
  s.gz   = (int16_t)((b[12] << 8) | b[13]);
  return true;
}

int16_t channel(const Sample &s, int i) {
  switch (i) {
    case 0: return s.ax;
    case 1: return s.ay;
    case 2: return s.az;
    case 3: return s.gx;
    case 4: return s.gy;
    default: return s.gz;
  }
}

// ---------------- Reporting helpers ----------------
void tag(Result r) {
  if (r == PASS)      { Serial.print(F("  [PASS] ")); passCount++; }
  else if (r == WARN) { Serial.print(F("  [WARN] ")); warnCount++; }
  else                { Serial.print(F("  [FAIL] ")); failCount++; }
}

// PASS if |value| <= passLimit, WARN if <= warnLimit, otherwise FAIL
Result grade(float value, float passLimit, float warnLimit) {
  value = fabs(value);
  if (value <= passLimit) return PASS;
  if (value <= warnLimit) return WARN;
  return FAIL;
}

char waitForKey() {
  while (Serial.available()) Serial.read();
  while (!Serial.available()) {}
  char c = Serial.read();
  delay(20);
  while (Serial.available()) Serial.read();   // drop the line ending
  return c;
}

void printHex(uint8_t v) {
  Serial.print(F("0x"));
  if (v < 0x10) Serial.print('0');
  Serial.print(v, HEX);
}

// ---------------- Sensor setup ----------------
bool configureSensor() {
  bool ok = true;
  ok &= writeReg(REG_PWR_MGMT_1, 0x80);    // device reset
  delay(100);
  ok &= writeReg(REG_PWR_MGMT_1, 0x01);    // wake up, clock = PLL with X gyro
  delay(50);
  ok &= writeReg(REG_SMPLRT_DIV, 0x00);
  ok &= writeReg(REG_CONFIG, 0x00);        // DLPF off (same as the library default)
  ok &= writeReg(REG_GYRO_CONFIG, 0x00);   // +/-250 dps
  ok &= writeReg(REG_ACCEL_CONFIG, 0x00);  // +/-2 g
  delay(100);
  return ok;
}

// ---------------- 1) Presence ----------------
void testPresence() {
  Serial.println(F("\n1) I2C presence"));
  if (probe(0x68)) {
    mpuAddr = 0x68;
    tag(PASS); Serial.println(F("Device answered at 0x68"));
  } else if (probe(0x69)) {
    mpuAddr = 0x69;
    tag(WARN); Serial.println(F("Device answered at 0x69, so AD0 is high or floating. Tie AD0 to GND."));
  } else {
    tag(FAIL); Serial.println(F("Nothing answered at 0x68 or 0x69"));
    Serial.println(F("         Check VCC->5V, GND->GND, SDA->A4, SCL->A5, and swap the jumper wires."));
    Serial.println(F("         Can't continue without the sensor. Halting."));
    while (true) {}
  }
}

// ---------------- 2) WHO_AM_I ----------------
void testWhoAmI() {
  Serial.println(F("\n2) WHO_AM_I identity"));
  uint8_t id;
  if (!readRegs(REG_WHO_AM_I, &id, 1)) {
    tag(FAIL); Serial.println(F("Could not read WHO_AM_I"));
    busClean = false;
    return;
  }
  if (id == 0x68) {
    tag(PASS); Serial.print(F("WHO_AM_I = ")); printHex(id); Serial.println(F(" (genuine MPU-6050 ID)"));
  } else if (id == 0x00 || id == 0xFF) {
    tag(FAIL); Serial.print(F("WHO_AM_I = ")); printHex(id); Serial.println(F(" (bus returning junk, or dead chip)"));
    busClean = false;
  } else {
    isClone = true;
    tag(WARN); Serial.print(F("WHO_AM_I = ")); printHex(id);
    Serial.println(F(" (not an MPU-6050 die; a clone or MPU-6500 family part)"));
    Serial.println(F("         It may still work, but datasheet limits and the factory self-test may not apply."));
  }
}

// ---------------- 3) Register read-back ----------------
void testRegisters() {
  Serial.println(F("\n3) Register write / read-back"));
  if (!configureSensor()) {
    tag(FAIL); Serial.println(F("A register write was not acknowledged"));
    busClean = false;
    return;
  }
  uint8_t pwr = 0xAA, acc = 0xAA, gyr = 0xAA;
  bool ok = readRegs(REG_PWR_MGMT_1, &pwr, 1) &&
            readRegs(REG_ACCEL_CONFIG, &acc, 1) &&
            readRegs(REG_GYRO_CONFIG, &gyr, 1);
  if (ok && pwr == 0x01 && acc == 0x00 && gyr == 0x00) {
    tag(PASS); Serial.println(F("Config read back correctly (awake, +/-2 g, +/-250 dps)"));
  } else {
    tag(FAIL); Serial.print(F("Read-back mismatch: PWR_MGMT_1="));
    printHex(pwr); Serial.print(F(" (want 0x01), ACCEL_CONFIG="));
    printHex(acc); Serial.print(F(" (want 0x00), GYRO_CONFIG="));
    printHex(gyr); Serial.println(F(" (want 0x00)"));
    busClean = false;
  }
}

// ---------------- 4) Bus integrity ----------------
bool isRailed(const Sample &s) {
  for (int i = 0; i < 6; i++) {
    int16_t v = channel(s, i);
    if (v == 32767 || v == -32768) return true;
  }
  return false;
}

void testBusIntegrity() {
  Serial.println(F("\n4) Bus integrity (1000 reads, board still)"));
  const int N = 1000;
  int failedReads = 0, railed = 0, allZero = 0, repeats = 0;
  int railedPerChannel[6] = { 0, 0, 0, 0, 0, 0 };
  Sample s, prev;
  bool havePrev = false;

  for (int i = 0; i < N; i++) {
    if (!readSample(s)) { failedReads++; delay(2); continue; }
    if (isRailed(s)) {
      railed++;
      for (int c = 0; c < 6; c++) {
        int16_t v = channel(s, c);
        if (v == 32767 || v == -32768) railedPerChannel[c]++;
      }
    }
    if (s.ax == 0 && s.ay == 0 && s.az == 0 && s.gx == 0 && s.gy == 0 && s.gz == 0) allZero++;
    if (havePrev && memcmp(&s, &prev, sizeof(Sample)) == 0) repeats++;
    prev = s;
    havePrev = true;
    delay(2);
  }

  Result r = (failedReads == 0) ? PASS : (failedReads <= N / 100 ? WARN : FAIL);
  tag(r); Serial.print(F("Failed reads: ")); Serial.print(failedReads); Serial.print(F(" / ")); Serial.println(N);
  if (failedReads > 0) {
    busClean = false;
    Serial.println(F("         Dropped reads point to wiring or power, not the chip. Fix this first."));
  }

  tag(railed == 0 ? PASS : FAIL);
  Serial.print(F("Samples with an axis stuck at 32767 / -32768: ")); Serial.println(railed);
  if (railed > 0) {
    Serial.print(F("         Affected channels:"));
    for (int c = 0; c < 6; c++) {
      if (railedPerChannel[c] > 0) {
        Serial.print(' '); Serial.print(CH_NAME[c]);
        Serial.print('('); Serial.print(railedPerChannel[c]); Serial.print(')');
      }
    }
    Serial.println();
    Serial.println(F("         A still sensor never reaches full scale. This is a failed-read or ADC fault."));
  }

  tag(allZero == 0 ? PASS : FAIL);
  Serial.print(F("All-zero samples (sensor asleep or dead): ")); Serial.println(allZero);

  tag(repeats <= N / 10 ? PASS : FAIL);
  Serial.print(F("Identical back-to-back samples (frozen output): ")); Serial.println(repeats);
}

// ---------------- 5) Stationary statistics ----------------
void testStationary() {
  Serial.println(F("\n5) Stationary noise, bias and gravity (board flat, chip up, still)"));
  Stat st[7];
  for (int i = 0; i < 7; i++) st[i].reset();

  const int N = 500;
  Sample s;
  for (int i = 0; i < N; i++) {
    if (readSample(s)) {
      for (int c = 0; c < 6; c++) st[c].add(channel(s, c));
      st[6].add(s.temp);
    }
    delay(2);
  }
  if (st[0].n < N / 2) {
    tag(FAIL); Serial.println(F("Too many failed reads to measure noise"));
    busClean = false;
    return;
  }

  Serial.println(F("         ch    mean(LSB)    sd(LSB)    mean"));
  for (int c = 0; c < 6; c++) {
    Serial.print(F("         ")); Serial.print(CH_NAME[c]);
    Serial.print(F("    ")); Serial.print(st[c].mean, 1);
    Serial.print(F("    ")); Serial.print(st[c].sd(), 1);
    Serial.print(F("    "));
    if (c < 3) { Serial.print(st[c].mean / LSB_PER_G, 4);   Serial.println(F(" g")); }
    else       { Serial.print(st[c].mean / LSB_PER_DPS, 2); Serial.println(F(" dps")); }
  }

  // Stuck axes: a live sensor always has some noise
  for (int c = 0; c < 6; c++) {
    if (st[c].sd() < 0.5) {
      tag(FAIL); Serial.print(CH_NAME[c]); Serial.println(F(" shows no variation at all (stuck axis)"));
    }
  }

  // Accelerometer noise. Your old chip's az variance was ~5600 (sd ~75 LSB).
  float worstAccSd = 0; int worstAcc = 0;
  for (int c = 0; c < 3; c++) if (st[c].sd() > worstAccSd) { worstAccSd = st[c].sd(); worstAcc = c; }
  tag(grade(worstAccSd, 250, 600));
  Serial.print(F("Accel noise: worst axis ")); Serial.print(CH_NAME[worstAcc]);
  Serial.print(F(" sd = ")); Serial.print(worstAccSd, 1); Serial.println(F(" LSB (limit 250)"));

  // Gyro noise
  float worstGyrSd = 0; int worstGyr = 3;
  for (int c = 3; c < 6; c++) if (st[c].sd() > worstGyrSd) { worstGyrSd = st[c].sd(); worstGyr = c; }
  tag(grade(worstGyrSd, 40, 130));
  Serial.print(F("Gyro noise: worst axis ")); Serial.print(CH_NAME[worstGyr]);
  Serial.print(F(" sd = ")); Serial.print(worstGyrSd, 1); Serial.println(F(" LSB (limit 40)"));

  // Gyro zero-rate bias, datasheet tolerance +/-20 dps
  float worstBias = 0; int worstBiasCh = 3;
  for (int c = 3; c < 6; c++) {
    float b = fabs(st[c].mean / LSB_PER_DPS);
    if (b > worstBias) { worstBias = b; worstBiasCh = c; }
  }
  tag(grade(worstBias, 20, 50));
  Serial.print(F("Gyro bias: worst axis ")); Serial.print(CH_NAME[worstBiasCh]);
  Serial.print(F(" = ")); Serial.print(worstBias, 2); Serial.println(F(" dps (spec +/-20)"));

  // Gravity magnitude
  float mag = sqrt(st[0].mean * st[0].mean + st[1].mean * st[1].mean + st[2].mean * st[2].mean) / LSB_PER_G;
  tag(grade(mag - 1.0, 0.08, 0.15));
  Serial.print(F("Gravity magnitude = ")); Serial.print(mag, 4); Serial.println(F(" g (want 0.92 to 1.08)"));

  // Gravity should sit on +Z with the board flat and the chip up
  bool onZ = st[2].mean > 0 && fabs(st[2].mean) > fabs(st[0].mean) && fabs(st[2].mean) > fabs(st[1].mean);
  tag(onZ ? PASS : WARN);
  if (onZ) Serial.println(F("Gravity is on +Z with the board flat"));
  else     Serial.println(F("Gravity is NOT mainly on +Z. Is the board flat and chip-up? If yes, an axis is bad."));

  // Die temperature (datasheet formula)
  float tC = st[6].mean / 340.0 + 36.53;
  tag(grade(tC - 30.0, 20, 40));
  Serial.print(F("Die temperature = ")); Serial.print(tC, 1); Serial.println(F(" C (want 10 to 50)"));

  flatAzMean = st[2].mean;
  flatAzVar  = st[2].var();
  Serial.print(F("         For your firmware: flat az baseline = ")); Serial.print(flatAzMean, 1);
  Serial.print(F(" (old chip 16140), az variance = ")); Serial.print(flatAzVar, 0);
  Serial.println(F(" (old R = 5600)"));
}

// ---------------- 6) Factory self-test ----------------
bool average6(int n, float out[6]) {
  long sum[6] = { 0, 0, 0, 0, 0, 0 };
  int got = 0;
  Sample s;
  for (int i = 0; i < n; i++) {
    if (readSample(s)) {
      for (int c = 0; c < 6; c++) sum[c] += channel(s, c);
      got++;
    }
    delay(2);
  }
  if (got < n / 2) return false;
  for (int c = 0; c < 6; c++) out[c] = (float)sum[c] / got;
  return true;
}

void testFactorySelfTest() {
  Serial.println(F("\n6) Factory self-test (keep the board still)"));
  float off[6], on[6];

  writeReg(REG_ACCEL_CONFIG, 0x10);   // +/-8 g, self-test off
  writeReg(REG_GYRO_CONFIG,  0x00);   // +/-250 dps, self-test off
  delay(250);
  bool ok = average6(200, off);

  writeReg(REG_ACCEL_CONFIG, 0xF0);   // +/-8 g, self-test on X/Y/Z
  writeReg(REG_GYRO_CONFIG,  0xE0);   // +/-250 dps, self-test on X/Y/Z
  delay(250);
  ok = ok && average6(200, on);

  writeReg(REG_ACCEL_CONFIG, 0x00);   // back to +/-2 g
  writeReg(REG_GYRO_CONFIG,  0x00);
  delay(250);

  uint8_t r[4];
  if (!ok || !readRegs(REG_SELF_TEST_X, r, 4)) {
    tag(FAIL); Serial.println(F("Could not complete the self-test reads"));
    busClean = false;
    return;
  }

  // Unpack the 5-bit factory codes (register map section 4.1)
  uint8_t code[6];
  code[0] = ((r[0] >> 3) & 0x1C) | ((r[3] >> 4) & 0x03);   // XA_TEST
  code[1] = ((r[1] >> 3) & 0x1C) | ((r[3] >> 2) & 0x03);   // YA_TEST
  code[2] = ((r[2] >> 3) & 0x1C) | ( r[3]       & 0x03);   // ZA_TEST
  code[3] = r[0] & 0x1F;                                   // XG_TEST
  code[4] = r[1] & 0x1F;                                   // YG_TEST
  code[5] = r[2] & 0x1F;                                   // ZG_TEST

  // Factory trim: the response the chip produced when it was tested at the factory
  float ft[6];
  for (int i = 0; i < 3; i++)
    ft[i] = code[i] ? 4096.0 * 0.34 * pow(0.92 / 0.34, (code[i] - 1.0) / 30.0) : 0;
  ft[3] = code[3] ?  25.0 * 131.0 * pow(1.046, code[3] - 1.0) : 0;
  ft[4] = code[4] ? -25.0 * 131.0 * pow(1.046, code[4] - 1.0) : 0;
  ft[5] = code[5] ?  25.0 * 131.0 * pow(1.046, code[5] - 1.0) : 0;

  Serial.println(F("         ch   code   expected   measured   change"));
  for (int c = 0; c < 6; c++) {
    float str = on[c] - off[c];   // self-test response, gravity cancels out
    Serial.print(F("         ")); Serial.print(CH_NAME[c]);
    Serial.print(F("   ")); Serial.print(code[c]);
    Serial.print(F("      ")); Serial.print(ft[c], 0);
    Serial.print(F("      ")); Serial.print(str, 0);
    Serial.print(F("      "));
    if (ft[c] == 0) { Serial.println(F("n/a")); continue; }
    Serial.print(100.0 * (str - ft[c]) / ft[c], 1); Serial.println(F(" %"));
  }

  for (int c = 0; c < 6; c++) {
    if (ft[c] == 0) {
      tag(WARN); Serial.print(CH_NAME[c]); Serial.println(F(": no factory code stored (common on clones)"));
      continue;
    }
    float str = on[c] - off[c];
    float dev = 100.0 * (str - ft[c]) / ft[c];
    // Datasheet limit is +/-14%. 14-25% is borderline, beyond 25% the axis is not moving correctly.
    Result res = grade(dev, 14, 25);
    if (isClone && res == FAIL) res = WARN;   // clone dies don't follow the InvenSense formula
    tag(res); Serial.print(CH_NAME[c]); Serial.print(F(" self-test change = "));
    Serial.print(dev, 1); Serial.println(F(" % (limit +/-14)"));
  }
}

// ---------------- 7) Six-position gravity test ----------------
struct Orientation { const char *name; uint8_t axis; int8_t sign; };
const Orientation ORIENTS[6] = {
  { "+Z up: flat, chip facing up",           2, +1 },
  { "-Z up: flat, upside down",              2, -1 },
  { "+X up: on its edge, X arrow pointing up",   0, +1 },
  { "-X up: on its edge, X arrow pointing down", 0, -1 },
  { "+Y up: on its edge, Y arrow pointing up",   1, +1 },
  { "-Y up: on its edge, Y arrow pointing down", 1, -1 },
};
const int POS_IDX[3] = { 2, 4, 0 };   // which ORIENTS entry has +X, +Y, +Z up
const int NEG_IDX[3] = { 3, 5, 1 };

void testSixPosition() {
  Serial.println(F("\n7) Six-position gravity test"));
  Serial.println(F("   Use the X/Y arrows printed on the GY-521. Brace the board against a box or book"));
  Serial.println(F("   so it sits square, then send a key. Keep your hands off while it measures."));

  float g6[6][3];
  for (int o = 0; o < 6; o++) {
    while (true) {
      Serial.print(F("\n   Position ")); Serial.print(o + 1); Serial.print(F("/6  "));
      Serial.println(ORIENTS[o].name);
      Serial.println(F("   Send any key when it's in place."));
      waitForKey();
      delay(500);

      Stat sa[3];
      for (int a = 0; a < 3; a++) sa[a].reset();
      Sample s;
      for (int i = 0; i < 300; i++) {
        if (readSample(s)) { sa[0].add(s.ax); sa[1].add(s.ay); sa[2].add(s.az); }
        delay(2);
      }
      if (sa[0].n < 150) { Serial.println(F("   Too many failed reads, redoing.")); continue; }

      float maxSd = 0;
      for (int a = 0; a < 3; a++) if (sa[a].sd() > maxSd) maxSd = sa[a].sd();
      if (maxSd > 400) { Serial.println(F("   It moved during the measurement, redoing.")); continue; }

      float m[3] = { sa[0].mean, sa[1].mean, sa[2].mean };
      int dom = 0;
      for (int a = 1; a < 3; a++) if (fabs(m[a]) > fabs(m[dom])) dom = a;
      int sign = (m[dom] > 0) ? 1 : -1;

      Serial.print(F("   Reading (g): X=")); Serial.print(m[0] / LSB_PER_G, 3);
      Serial.print(F("  Y=")); Serial.print(m[1] / LSB_PER_G, 3);
      Serial.print(F("  Z=")); Serial.println(m[2] / LSB_PER_G, 3);

      if (dom != ORIENTS[o].axis || sign != ORIENTS[o].sign) {
        Serial.print(F("   Gravity is mostly on ")); Serial.print(sign > 0 ? '+' : '-');
        Serial.print(AXIS_CHAR[dom]); Serial.println(F(", not the axis this position expects."));
        Serial.println(F("   Send 'r' to redo it, or any other key to keep it (if you're sure it's placed right)."));
        char c = waitForKey();
        if (c == 'r' || c == 'R') continue;
      }
      for (int a = 0; a < 3; a++) g6[o][a] = m[a];
      break;
    }
  }

  Serial.println(F("\n   Results"));

  // Per-axis sensitivity and zero-g offset from opposite positions
  float offset[3], scale[3];
  for (int a = 0; a < 3; a++) {
    float pos = g6[POS_IDX[a]][a];
    float neg = g6[NEG_IDX[a]][a];
    scale[a]  = (pos - neg) / 2.0;
    offset[a] = (pos + neg) / 2.0;

    float scaleErr = 100.0 * (scale[a] / LSB_PER_G - 1.0);
    tag(grade(scaleErr, 3, 6));
    Serial.print(AXIS_CHAR[a]); Serial.print(F(" sensitivity = ")); Serial.print(scale[a], 0);
    Serial.print(F(" LSB/g (")); Serial.print(scaleErr, 1); Serial.println(F(" % vs 16384, spec +/-3%)"));

    float offMg = offset[a] / (LSB_PER_G / 1000.0);
    float spec  = (a == 2) ? 80.0 : 50.0;
    tag(grade(offMg, spec, 2 * spec));
    Serial.print(AXIS_CHAR[a]); Serial.print(F(" zero-g offset = ")); Serial.print(offMg, 1);
    Serial.print(F(" mg (spec +/-")); Serial.print(spec, 0); Serial.println(F(")"));
  }

  // Gravity magnitude in every orientation (raw, no calibration applied)
  float worstMagErr = 0; int worstMagPos = 0;
  Serial.print(F("         |g| per position:"));
  for (int o = 0; o < 6; o++) {
    float mag = sqrt(g6[o][0] * g6[o][0] + g6[o][1] * g6[o][1] + g6[o][2] * g6[o][2]) / LSB_PER_G;
    Serial.print(' '); Serial.print(mag, 3);
    if (fabs(mag - 1.0) > worstMagErr) { worstMagErr = fabs(mag - 1.0); worstMagPos = o; }
  }
  Serial.println();
  tag(grade(worstMagErr, 0.08, 0.15));
  Serial.print(F("Worst gravity magnitude error = ")); Serial.print(worstMagErr, 3);
  Serial.print(F(" g at position ")); Serial.println(worstMagPos + 1);

  // Axis alignment: with offsets removed, how much gravity leaks onto the other two axes
  float worstAngle = 0; int worstAnglePos = 0;
  for (int o = 0; o < 6; o++) {
    int a = ORIENTS[o].axis;
    float onAxis = fabs(g6[o][a] - offset[a]);
    float leak2 = 0;
    for (int b = 0; b < 3; b++) {
      if (b == a) continue;
      float v = g6[o][b] - offset[b];
      leak2 += v * v;
    }
    float angle = (onAxis > 0) ? atan(sqrt(leak2) / onAxis) * 180.0 / M_PI : 90.0;
    if (angle > worstAngle) { worstAngle = angle; worstAnglePos = o; }
  }
  tag(grade(worstAngle, 6, 12));
  Serial.print(F("Worst axis misalignment = ")); Serial.print(worstAngle, 1);
  Serial.print(F(" deg at position ")); Serial.print(worstAnglePos + 1);
  Serial.println(F(" (includes how square it was placed)"));

  Serial.println(F("\n   Calibration for this chip:  a_cal = (raw - offset) / scale"));
  for (int a = 0; a < 3; a++) {
    Serial.print(F("     ")); Serial.print(AXIS_CHAR[a]);
    Serial.print(F(": offset = ")); Serial.print(offset[a], 1);
    Serial.print(F(" LSB, scale = ")); Serial.print(scale[a], 1); Serial.println(F(" LSB/g"));
  }
}

// ---------------- Summary ----------------
void printSummary() {
  Serial.println(F("\n================ SUMMARY ================"));
  Serial.print(F("PASS: ")); Serial.print(passCount);
  Serial.print(F("   WARN: ")); Serial.print(warnCount);
  Serial.print(F("   FAIL: ")); Serial.println(failCount);

  if (failCount == 0 && warnCount == 0) {
    Serial.println(F("VERDICT: Chip looks healthy."));
  } else if (failCount == 0) {
    Serial.println(F("VERDICT: Usable. Read the WARN lines above."));
  } else if (!busClean) {
    Serial.println(F("VERDICT: Failures, but the I2C bus also had errors. Fix wiring first"));
    Serial.println(F("         (fresh jumpers, solid 5V and GND), then rerun before blaming the chip."));
  } else {
    Serial.println(F("VERDICT: DEFECTIVE. The bus was clean, so the failures come from the chip itself."));
  }
}

// ---------------- Main ----------------
void setup() {
  Serial.begin(115200);
  while (!Serial) {}
  Wire.begin();
  Wire.setClock(100000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(25000, true);   // don't hang forever if the bus locks up
#endif

  Serial.println(F("MPU-6050 Health Check"));
  Serial.println(F("Put the board flat, chip facing up, on a still surface."));
  Serial.println(F("Don't touch it during tests 4 to 6."));
  Serial.println(F("Send any key to start."));
  waitForKey();

  testPresence();
  testWhoAmI();
  testRegisters();
  testBusIntegrity();
  testStationary();
  testFactorySelfTest();

  Serial.println(F("\nSend 's' to skip the six-position test, or any other key to run it."));
  char c = waitForKey();
  if (c != 's' && c != 'S') testSixPosition();

  printSummary();
}

void loop() {}
