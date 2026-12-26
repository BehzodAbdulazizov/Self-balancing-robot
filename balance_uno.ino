#include <Wire.h>

const uint8_t ENA = 5, IN1 = 7, IN2 = 8;
const uint8_t ENB = 6, IN3 = 2, IN4 = 3;
const uint8_t MPU_ADDR = 0x68;

const int GY_SIGN = -1;
const int MOTOR_SIGN = -1;

float Kp = 12.0;
float Ki = 0.0;
float Kd = 0.6;
float trim = 0.0;
int minPwm = 100;

const float ALPHA = 0.98;
const float GYRO_SCALE = 65.5;
const float FALL_ANGLE = 35.0;
const float ARM_ANGLE = 3.0;
const float ARM_TIME = 0.7;
const float I_LIMIT = 100.0;
const float DEADBAND = 2.0;
const unsigned long LOOP_US = 5000;
const unsigned long CALIB_MS = 3000;

enum State { CALIB, DISARMED, RUN };
State state = CALIB;

float angle = 0, angleOffset = 0;
float iTerm = 0, armTime = 0;
float gyBias = 0;
long gyBiasSum = 0;
double angSum = 0;
int calCount = 0;
int pwm = 0;
unsigned long lastUs = 0, lastPrint = 0, startMs = 0;

void setMotor(uint8_t a, uint8_t b, uint8_t en, int speed) {
  digitalWrite(a, speed > 0);
  digitalWrite(b, speed < 0);
  analogWrite(en, abs(speed));
}

void drive(int speed) {
  setMotor(IN1, IN2, ENA, speed);
  setMotor(IN3, IN4, ENB, speed);
}

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int16_t readWord() {
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

bool readMPU(int16_t &ax, int16_t &az, int16_t &gy) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14, 1) != 14) return false;
  int16_t d[7];
  for (int i = 0; i < 7; i++) d[i] = readWord();
  ax = d[0];
  az = d[2];
  gy = d[5];
  return true;
}

void printParams() {
  Serial.print("Kp="); Serial.print(Kp);
  Serial.print(" Ki="); Serial.print(Ki);
  Serial.print(" Kd="); Serial.print(Kd);
  Serial.print(" trim="); Serial.print(trim);
  Serial.print(" minPwm="); Serial.println(minPwm);
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'q': Kp += 1; break;
      case 'a': Kp -= 1; break;
      case 'w': Kd += 0.1; break;
      case 's': Kd -= 0.1; break;
      case 'e': Ki += 0.5; break;
      case 'd': Ki -= 0.5; break;
      case 'r': trim += 0.2; break;
      case 'f': trim -= 0.2; break;
      case 't': minPwm += 5; break;
      case 'g': minPwm -= 5; break;
      case 'p': break;
      default: continue;
    }
    Kp = max(Kp, 0.0f);
    Ki = max(Ki, 0.0f);
    Kd = max(Kd, 0.0f);
    minPwm = constrain(minPwm, 0, 200);
    printParams();
  }
}

void calibrate(float accAngle, int16_t gy, float dt) {
  if (calCount == 0) angle = accAngle;
  float rate = GY_SIGN * (gy / GYRO_SCALE);
  angle = ALPHA * (angle + rate * dt) + (1 - ALPHA) * accAngle;
  gyBiasSum += gy;
  angSum += angle;
  calCount++;
  drive(0);

  if (millis() - startMs > CALIB_MS) {
    gyBias = (float)gyBiasSum / calCount;
    angleOffset = angSum / calCount;
    state = DISARMED;
    Serial.print("Ready, zero = ");
    Serial.println(angleOffset);
  }
}

void stopMotors() {
  drive(0);
  iTerm = 0;
  pwm = 0;
}

void waitUpright(float err, float dt) {
  stopMotors();
  if (fabs(err) >= ARM_ANGLE) {
    armTime = 0;
    return;
  }
  armTime += dt;
  if (armTime > ARM_TIME) {
    armTime = 0;
    state = RUN;
  }
}

void balance(float err, float rate, float dt) {
  if (fabs(err) > FALL_ANGLE) {
    stopMotors();
    state = DISARMED;
    Serial.println("Fell");
    return;
  }

  iTerm = constrain(iTerm + Ki * err * dt, -I_LIMIT, I_LIMIT);
  float u = Kp * err + iTerm + Kd * rate;
  float mag = fabs(u);

  pwm = 0;
  if (mag > DEADBAND) {
    mag = min(mag, 255.0f);
    pwm = minPwm + (int)(mag * (255 - minPwm) / 255.0);
    if (u < 0) pwm = -pwm;
  }
  drive(MOTOR_SIGN * pwm);
}

void setup() {
  Serial.begin(115200);
  const uint8_t pins[] = {ENA, IN1, IN2, ENB, IN3, IN4};
  for (uint8_t p : pins) pinMode(p, OUTPUT);
  drive(0);

  Wire.begin();
  Wire.setClock(400000);
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println("MPU6050 not found");
    while (true) {}
  }
  mpuWrite(0x6B, 0x00);
  mpuWrite(0x1A, 0x03);
  mpuWrite(0x1B, 0x08);
  mpuWrite(0x1C, 0x00);

  Serial.println("Calibrating, hold upright");
  startMs = millis();
  lastUs = micros();
}

void loop() {
  handleSerial();

  unsigned long now = micros();
  if (now - lastUs < LOOP_US) return;
  float dt = (now - lastUs) * 1e-6;
  lastUs = now;

  int16_t ax, az, gy;
  if (!readMPU(ax, az, gy)) {
    drive(0);
    return;
  }

  float accAngle = atan2((float)ax, (float)az) * RAD_TO_DEG;
  if (state == CALIB) {
    calibrate(accAngle, gy, dt);
    return;
  }

  float rate = GY_SIGN * ((gy - gyBias) / GYRO_SCALE);
  angle = ALPHA * (angle + rate * dt) + (1 - ALPHA) * accAngle;
  float err = angle - (angleOffset + trim);

  if (state == DISARMED) waitUpright(err, dt);
  else balance(err, rate, dt);

  if (millis() - lastPrint > 100) {
    lastPrint = millis();
    Serial.print("angle:"); Serial.print(err);
    Serial.print(" rate:"); Serial.print(rate);
    Serial.print(" pwm:"); Serial.println(pwm);
  }
}
