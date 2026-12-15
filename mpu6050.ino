#include "I2Cdev.h"
#include "MPU6050.h"

MPU6050 mpu;
int16_t ax, ay, az;
int16_t gx, gy, gz;
const int max_readings = 50;
const float baseline = 16140.0;
const float ideal = 16384.0;
float readings[max_readings];
float accelerations[max_readings];
unsigned long times[max_readings];
float velocity;
enum State {
  RESTING,
  STATE
};
State state = RESTING;

class Kalman {

public:
    Kalman(float arr[]);
    void filter(float arr[]);
    float filtered[50];

private:
    const float H = 1.0;
    const float R = 5600;
    const float Q = 0.1;
    float P = 5600;
    float U_hat;
    float K = 0;
};

Kalman::Kalman(float arr[])
: U_hat(arr[0])
{
  filtered[0] = U_hat;
}

void Kalman::filter(float arr[]) {
  for (int i = 1; i < max_readings; ++i){
      double U = arr[i];
      K = (P*H)/(H*P*H+R); // update kalman gain
      U_hat = U_hat + K*(U-(H*U_hat)); //update estimation
      P = (1-(K*H))*P+Q; // update error covariance 
      filtered[i] = U_hat;
  }
}

void calcMeanVariance(float readings[]) {
  float mean = 0;
  for (int i = 0; i < max_readings; i++) mean += readings[i];
  mean /= max_readings;

  float variance = 0;
  for (int i = 0; i < max_readings; i++) variance += (readings[i] - mean) * (readings[i] - mean);
  variance /= (max_readings - 1);  // sample variance, n-1 denominator

  Serial.print("Mean: "); Serial.println(mean);
  Serial.print("Variance (R): "); Serial.println(variance);
}

void getAccelerations() {
  int count = 0;

  while (count < max_readings){
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    readings[count] = az;
    times[count] = micros();
    count++;
  }

  Kalman k(readings);
  k.filter(readings);

  for (int i = 0; i < max_readings; i++){
    accelerations[i] = (k.filtered[i] - baseline) / ideal;
  }
}

void integrateVelocity() {
  float az_0 = accelerations[0] * 9.8;

  for (int i = 1; i < max_readings; i++){
    float dt = (times[i] - times[i-1]) / 1e6;
    float az_1 = accelerations[i] * 9.8; // convert to m/s^2
    velocity += 0.5 * (az_0 + az_1) * dt; // trapezoidal sum
    az_0 = az_1;
  }
}

void setup() {
  // put your setup code here, to run once:
  #if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
    Wire.begin(); 
  #elif I2CDEV_IMPLEMENTATION == I2CDEV_BUILTIN_FASTWIRE
    Fastwire::setup(400, true);
  #endif

  Serial.begin(38400);

  Serial.println("Initializing MPU...");
  mpu.initialize();
  Serial.println("Testing MPU6050 connection...");
  if(mpu.testConnection() ==  false){
    Serial.println("MPU6050 connection failed");
    while(true);
  }
  else{
    Serial.println("MPU6050 connection successful");
  }

}

void loop() {

  //getAccelerations();
  //integrateVelocity();

  unsigned long t0 = millis();

  while (millis() - t0 <= 5000) {
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    Serial.println(az);  // 4 decimal places, one value per line
  }

  while (true);
}