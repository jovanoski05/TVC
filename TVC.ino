/*
  2 servos follow the roll and pitch of an MPU-9250 / MPU-6500
  (Kalman filter) on an ESP32-C3 Super Mini. No external libraries.
 
  Sensor:  VCC -> 3V3, GND -> GND, SDA -> GPIO8, SCL -> GPIO9,
           AD0 -> GND, NCS -> 3V3
  Servos:  roll signal -> GPIO3, pitch signal -> GPIO4,
           V+ -> external 5 V, supply GND -> servo GND and ESP32 GND
 
  Roll  servo (motor 1): -45 deg = 750, 0 deg = 900, +45 deg = 1400 us
  Pitch servo (motor 2): -45 deg = 710, 0 deg = 800, +45 deg = 1400 us
 
  Serial Monitor: 115200 baud. Send 'z' to set the current position as zero.
*/
 
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
 
const int SDA_PIN = 8;
const int SCL_PIN = 9;
 
const int ROLL_SERVO_PIN  = 3;
const int PITCH_SERVO_PIN = 4;
// Index 0 = roll servo (motor 1), index 1 = pitch servo (motor 2)
const int LEFT_US[2]   = {750, 710};
const int CENTER_US[2] = {900, 800};
const int RIGHT_US[2]  = {1400, 1400};
const float ANGLE_RANGE = 45.0f;  // tilt (+/- deg) that gives full travel
const int ROLL_DIR  = 1;          // set to -1 to reverse
const int PITCH_DIR = 1;          // set to -1 to reverse
const int SERVO_BITS = 14;
 
const float ACC_LSB  = 16384.0f; // +/-2 g
const float GYRO_LSB = 131.0f;   // +/-250 deg/s
 
// Kalman tuning
const float Q_ANGLE = 0.001f;  // process noise: angle
const float Q_BIAS  = 0.0003f; // process noise: gyro bias
const float R_ACC   = 0.3f;    // accelerometer noise: raise for a smoother output
 
const uint32_t LOOP_US  = 5000;  // 200 Hz
const uint32_t PRINT_MS = 50;    // 20 Hz
 
uint8_t mpuAddr = 0x68;
float gyroBias[3] = {0, 0, 0};
float roll = 0, pitch = 0;
 
// State is [angle, gyro bias]. The gyro predicts, the accelerometer corrects.
struct Kalman {
  float angle = 0, bias = 0;
  float P00 = 1, P01 = 0, P10 = 0, P11 = 1;  // error covariance
 
  void predict(float rate, float dt) {
    angle += (rate - bias) * dt;
    P00 += dt * (dt * P11 - P01 - P10 + Q_ANGLE);
    P01 -= dt * P11;
    P10 -= dt * P11;
    P11 += Q_BIAS * dt;
  }
 
  // error = accelerometer angle - predicted angle
  void correct(float error) {
    float S = P00 + R_ACC;
    float K0 = P00 / S;
    float K1 = P10 / S;
    angle += K0 * error;
    bias  += K1 * error;
    float p00 = P00, p01 = P01;
    P00 -= K0 * p00;
    P01 -= K0 * p01;
    P10 -= K1 * p00;
    P11 -= K1 * p01;
  }
} kfRoll, kfPitch;
// Measured level offsets in degrees, subtracted from the output
float rollZero = 1.13f, pitchZero = -2.00f;
uint32_t lastLoop = 0, lastPrint = 0, lastServo = 0;
 
struct ImuData { float ax, ay, az, gx, gy, gz; };
 
bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}
 
bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(mpuAddr, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}
 
bool findSensor() {
  for (uint8_t addr = 0x68; addr <= 0x69; addr++) {
    mpuAddr = addr;
    uint8_t id;
    if (readRegs(0x75, &id, 1)) {  // WHO_AM_I
      Serial.printf("Sensor at 0x%02X, WHO_AM_I = 0x%02X\n", addr, id);
      // 0x70 = 6500, 0x71 = 9250, 0x73 = 9255, 0x68 = 6050
      if (id == 0x70 || id == 0x71 || id == 0x73 || id == 0x68) return true;
    }
  }
  return false;
}
 
bool setupSensor() {
  if (!writeReg(0x6B, 0x80)) return false;  // reset
  delay(100);
  bool ok = writeReg(0x6B, 0x01);           // wake, use gyro clock
  delay(50);
  ok &= writeReg(0x1A, 0x04);               // gyro low-pass ~20 Hz
  ok &= writeReg(0x19, 0x04);               // 200 Hz sample rate
  ok &= writeReg(0x1B, 0x00);               // +/-250 deg/s
  ok &= writeReg(0x1C, 0x00);               // +/-2 g
  ok &= writeReg(0x1D, 0x04);               // accel low-pass ~20 Hz
  delay(100);
  return ok;
}
 
bool readImu(ImuData &d) {
  uint8_t b[14];
  if (!readRegs(0x3B, b, 14)) return false;
  auto word16 = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  d.ax = word16(0) / ACC_LSB;
  d.ay = word16(2) / ACC_LSB;
  d.az = word16(4) / ACC_LSB;
  // bytes 6-7 are temperature
  d.gx = word16(8)  / GYRO_LSB - gyroBias[0];
  d.gy = word16(10) / GYRO_LSB - gyroBias[1];
  d.gz = word16(12) / GYRO_LSB - gyroBias[2];
  return true;
}
 
void calibrateGyro() {
  const int N = 500;
  while (true) {
    Serial.println("Calibrating gyro, keep the sensor still...");
    float sum[3] = {0, 0, 0};
    float lo[3] = {1e6f, 1e6f, 1e6f};
    float hi[3] = {-1e6f, -1e6f, -1e6f};
    gyroBias[0] = gyroBias[1] = gyroBias[2] = 0;
 
    int count = 0;
    while (count < N) {
      ImuData d;
      if (readImu(d)) {
        float g[3] = {d.gx, d.gy, d.gz};
        for (int i = 0; i < 3; i++) {
          sum[i] += g[i];
          lo[i] = min(lo[i], g[i]);
          hi[i] = max(hi[i], g[i]);
        }
        count++;
      }
      delay(5);
    }
 
    bool still = true;
    for (int i = 0; i < 3; i++) {
      if (hi[i] - lo[i] > 5.0f) still = false;  // deg/s
    }
    if (still) {
      for (int i = 0; i < 3; i++) gyroBias[i] = sum[i] / N;
      Serial.println("Calibration done.");
      return;
    }
    Serial.println("Movement detected, retrying.");
  }
}
 
float wrap180(float a) {
  while (a > 180.0f)  a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}
 
void accelAngles(const ImuData &d, float &r, float &p) {
  r = atan2f(d.ay, d.az) * RAD_TO_DEG;
  p = atan2f(-d.ax, sqrtf(d.ay * d.ay + d.az * d.az)) * RAD_TO_DEG;
}
 
void writeServo(int pin, int channel, int us) {
  us = constrain(us, LEFT_US[channel], RIGHT_US[channel]);
  uint32_t duty = (uint32_t)us * (1UL << SERVO_BITS) / 20000UL;  // 50 Hz
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(channel, duty);
#endif
}
 
void attachServo(int pin, int channel) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcAttach(pin, 50, SERVO_BITS);
#else
  ledcSetup(channel, 50, SERVO_BITS);
  ledcAttachPin(pin, channel);
#endif
}
 
// Each side of center is scaled separately
int angleToUs(int i, float angle) {
  angle = constrain(angle, -ANGLE_RANGE, ANGLE_RANGE);
  int span = (angle < 0) ? CENTER_US[i] - LEFT_US[i] : RIGHT_US[i] - CENTER_US[i];
  return (int)lroundf(CENTER_US[i] + angle / ANGLE_RANGE * span);
}
 
void setup() {
  Serial.begin(115200);
  delay(2000);  // give USB serial time to connect
 
  // Center the servos before the gyro calibration
  attachServo(ROLL_SERVO_PIN, 0);
  attachServo(PITCH_SERVO_PIN, 1);
  writeServo(ROLL_SERVO_PIN, 0, angleToUs(0, 0));
  writeServo(PITCH_SERVO_PIN, 1, angleToUs(1, 0));
  delay(500);
 
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
 
  while (!findSensor() || !setupSensor()) {
    Serial.println("Sensor not found. Check wiring.");
    delay(1000);
  }
 
  calibrateGyro();
 
  ImuData d;
  while (!readImu(d)) delay(5);
  accelAngles(d, roll, pitch);  // start from the real angle, not zero
  kfRoll.angle = roll;
  kfPitch.angle = pitch;
  lastLoop = micros();
}
 
void loop() {
  uint32_t now = micros();
  if (now - lastLoop < LOOP_US) return;
  float dt = (now - lastLoop) * 1e-6f;
  lastLoop = now;
 
  ImuData d;
  if (!readImu(d)) {
    if (millis() - lastPrint > 500) {
      Serial.println("I2C read error");
      lastPrint = millis();
    }
    return;
  }
 
  // Predict from gyro (body rates converted to roll/pitch rates)
  float sr = sinf(roll * DEG_TO_RAD);
  float cr = cosf(roll * DEG_TO_RAD);
  float tp = tanf(constrain(pitch, -85.0f, 85.0f) * DEG_TO_RAD);
 
  float rollRate  = d.gx + sr * tp * d.gy + cr * tp * d.gz;
  float pitchRate = cr * d.gy - sr * d.gz;
 
  kfRoll.predict(rollRate, dt);
  kfPitch.predict(pitchRate, dt);
  kfRoll.angle = wrap180(kfRoll.angle);
 
  // Correct with the accelerometer, only when it mostly measures gravity
  float mag = sqrtf(d.ax * d.ax + d.ay * d.ay + d.az * d.az);
  if (mag > 0.85f && mag < 1.15f) {
    float accRoll, accPitch;
    accelAngles(d, accRoll, accPitch);
    kfRoll.correct(wrap180(accRoll - kfRoll.angle));
    kfPitch.correct(accPitch - kfPitch.angle);
    kfRoll.angle = wrap180(kfRoll.angle);
  }
 
  roll = kfRoll.angle;
  pitch = kfPitch.angle;
 
  if (Serial.available() && Serial.read() == 'z') {
    rollZero = roll;
    pitchZero = pitch;
  }
 
  float outRoll  = wrap180(roll - rollZero);
  float outPitch = pitch - pitchZero;
 
  if (millis() - lastServo >= 20) {
    lastServo = millis();
    writeServo(ROLL_SERVO_PIN, 0, angleToUs(0, ROLL_DIR * outRoll));
    writeServo(PITCH_SERVO_PIN, 1, angleToUs(1, PITCH_DIR * outPitch));
  }
 
  if (millis() - lastPrint >= PRINT_MS) {
    lastPrint = millis();
    Serial.printf("Roll:%.1f,Pitch:%.1f,Min:-45,Max:45\n",
                  outRoll, outPitch);
  }
}
 