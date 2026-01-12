// ==================== Eight 90.35° Turns Test ====================
// Tests the calibrated turn angle 8 times in a row
// Should return robot to starting orientation

#include <Arduino.h>
#include <Wire.h>

// ==================== MPU6050 Configuration ====================
const uint8_t MPU6050_ADDR = 0x68;
const uint8_t MPU6050_PWR_MGMT_1 = 0x6B;
const uint8_t MPU6050_GYRO_CONFIG = 0x1B;
const uint8_t MPU6050_GYRO_ZOUT_H = 0x47;
const uint8_t MPU6050_CONFIG = 0x1A;
const uint8_t MPU6050_SIGNAL_PATH_RESET = 0x68;

float gyroZBias = 0.0;
float gyroHeading = 0.0;
unsigned long lastGyroTime = 0;

// ==================== Motor Pins (TB6612FNG) ====================
const uint8_t STBY = 9;
const uint8_t PWMA = 11;
const uint8_t AIN1 = 10;
const uint8_t AIN2 = 12;
const uint8_t PWMB = 5;
const uint8_t BIN1 = 7;
const uint8_t BIN2 = 6;

// ==================== Button ====================
const uint8_t BTN_START = 8;
bool lastBtn = HIGH;
unsigned long lastDebounce = 0;

// ==================== Turn Parameters ====================
const float TURN_KP = 3.0f;
const float TURN_KI = 0.2f;
const float TURN_KD = 0.5f;
const int MIN_TURN_PWM = 40;
const int MAX_TURN_PWM = 110;
const float TURN_STOP_WINDOW_DEG = 0.5f;
const float TURN_SLOW_ZONE_DEG = 15.0f;

// ==================== Test State ====================
const float TARGET_ANGLE = 90.35f;  // Calibrated angle
int currentTurn = 0;
const int TOTAL_TURNS = 8;
bool testRunning = false;

// PID variables
float pidI = 0.0;
float pidPrevErr = 0.0;
float startHeading = 0.0;
unsigned long moveStartMs = 0;

// ==================== Gyro Functions ====================
void initGyro() {
  Serial.println(F("Init MPU6050..."));

  Wire.begin();
  delay(100);

  // Reset device
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_PWR_MGMT_1);
  Wire.write(0x80);
  Wire.endTransmission();
  delay(100);

  // Wake up MPU6050
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_PWR_MGMT_1);
  Wire.write(0x01);
  byte error = Wire.endTransmission();

  if (error != 0) {
    Serial.println(F("ERROR: MPU6050 not found!"));
    while(1);
  }

  delay(100);

  // Reset signal paths
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_SIGNAL_PATH_RESET);
  Wire.write(0x07);
  Wire.endTransmission();
  delay(100);

  // Configure gyro range (±250 deg/s)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_GYRO_CONFIG);
  Wire.write(0x00);
  Wire.endTransmission();

  // Configure DLPF for stability
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_CONFIG);
  Wire.write(0x03);
  Wire.endTransmission();

  delay(100);

  Serial.println(F("Calibrating..."));

  long sum = 0;
  for (int i = 0; i < 500; i++) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(MPU6050_GYRO_ZOUT_H);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU6050_ADDR, (uint8_t)2);

    if (Wire.available() >= 2) {
      int16_t raw = (Wire.read() << 8) | Wire.read();
      sum += raw;
    }
    if (i % 100 == 0) Serial.print(F("."));
    delay(5);
  }
  Serial.println();

  gyroZBias = (float)sum / 500.0;
  lastGyroTime = micros();
  Serial.println(F("Ready!"));
}

int16_t readGyroZ() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_GYRO_ZOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDR, (uint8_t)2);

  if (Wire.available() >= 2) {
    int16_t raw = (Wire.read() << 8) | Wire.read();
    return raw;
  }
  return 0;
}

void updateGyro() {
  unsigned long now = micros();
  float dt = (now - lastGyroTime) / 1000000.0f;

  if (dt > 0.0001f && dt < 0.5f) {
    int16_t raw = readGyroZ();
    float rate = ((float)raw - gyroZBias) / 131.0f;
    rate = -rate;  // Reversed

    // No noise threshold - integrate all readings for maximum accuracy
    gyroHeading += rate * dt;

    lastGyroTime = now;
  }
}

// ==================== Motor Functions ====================
void setMotorA(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
  }
  analogWrite(PWMA, abs(pwm));
}

void setMotorB(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
  }
  analogWrite(PWMB, abs(pwm));
}

void stopMotors() {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMA, 255);
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMB, 255);
}

// ==================== Button Reading ====================
bool readButton() {
  bool raw = digitalRead(BTN_START);
  unsigned long now = millis();

  if (raw != lastBtn && (now - lastDebounce) > 50) {
    lastBtn = raw;
    lastDebounce = now;
    return (raw == LOW);
  }
  return false;
}

// ==================== Turn Execution ====================
bool executeTurn() {
  updateGyro();

  float theta = gyroHeading - startHeading;
  float err = TARGET_ANGLE - theta;

  // Stop window
  if (abs(err) <= TURN_STOP_WINDOW_DEG) {
    stopMotors();

    // Wait for robot to settle and keep updating gyro
    unsigned long settleStart = millis();
    while (millis() - settleStart < 200) {
      updateGyro();
      delay(10);
    }

    // Read final angle after settling
    float actualAngle = gyroHeading - startHeading;
    float error = actualAngle - TARGET_ANGLE;

    Serial.print(F("Turn "));
    Serial.print(currentTurn);
    Serial.print(F("/"));
    Serial.print(TOTAL_TURNS);
    Serial.print(F(": Target="));
    Serial.print(TARGET_ANGLE, 2);
    Serial.print(F("° Actual="));
    Serial.print(actualAngle, 2);
    Serial.print(F("° Error="));
    if (error >= 0) Serial.print(F("+"));
    Serial.print(error, 2);
    Serial.println(F("°"));

    return true;
  }

  // PID
  pidI += err * 0.01;
  pidI = constrain(pidI, -50, 50);
  float d = (err - pidPrevErr) * 100;
  pidPrevErr = err;

  float output = TURN_KP * err + TURN_KI * pidI + TURN_KD * d;
  int pwm = constrain((int)output, -MAX_TURN_PWM, MAX_TURN_PWM);

  // Add deadband
  if (abs(pwm) < MIN_TURN_PWM && abs(pwm) > 0) {
    pwm = (pwm > 0) ? MIN_TURN_PWM : -MIN_TURN_PWM;
  }

  // Slow zone
  if (abs(err) <= TURN_SLOW_ZONE_DEG) {
    float scale = abs(err) / TURN_SLOW_ZONE_DEG;
    scale = constrain(scale, 0.3, 1.0);
    pwm = pwm * scale;
    if (abs(pwm) < MIN_TURN_PWM && abs(pwm) > 0) {
      pwm = (pwm > 0) ? MIN_TURN_PWM : -MIN_TURN_PWM;
    }
  }

  setMotorA(pwm);
  setMotorB(-pwm);

  delay(5);  // 200 Hz update rate for better accuracy
  return false;
}

// ==================== Setup ====================
void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println(F("\n=== 8 TURNS TEST ==="));
  Serial.print(F("Target angle: "));
  Serial.print(TARGET_ANGLE, 2);
  Serial.println(F("°"));

  // Setup motor pins
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);
  pinMode(PWMA, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  // Button
  pinMode(BTN_START, INPUT_PULLUP);

  // Initialize gyro
  initGyro();

  stopMotors();

  Serial.println(F("\nPress button to start"));
}

// ==================== Main Loop ====================
void loop() {
  updateGyro();

  if (!testRunning) {
    if (readButton()) {
      Serial.println(F("\n>>> STARTING TEST <<<\n"));
      testRunning = true;
      currentTurn = 1;

      // Reset for first turn
      startHeading = gyroHeading;
      pidI = 0.0;
      pidPrevErr = 0.0;
      moveStartMs = millis();
      lastGyroTime = micros();
    }
    return;
  }

  // Execute current turn
  if (currentTurn <= TOTAL_TURNS) {
    bool turnComplete = executeTurn();

    // Timeout check
    if (millis() - moveStartMs > 5000) {
      Serial.println(F("TIMEOUT!"));
      turnComplete = true;
    }

    if (turnComplete) {
      // Pause between turns while keeping gyro updated
      unsigned long delayStart = millis();
      while (millis() - delayStart < 500) {
        updateGyro();
        delay(10);
      }

      currentTurn++;
      if (currentTurn <= TOTAL_TURNS) {
        // Reset for next turn
        startHeading = gyroHeading;
        pidI = 0.0;
        pidPrevErr = 0.0;
        moveStartMs = millis();
      }
    }
  } else {
    // All turns complete
    Serial.println(F("\n=== TEST COMPLETE ==="));
    Serial.print(F("Total rotation: "));
    Serial.print(gyroHeading, 2);
    Serial.println(F("°"));
    Serial.print(F("Expected: "));
    Serial.print(TARGET_ANGLE * TOTAL_TURNS, 2);
    Serial.println(F("°"));
    Serial.print(F("Error: "));
    Serial.print(gyroHeading - (TARGET_ANGLE * TOTAL_TURNS), 2);
    Serial.println(F("°"));

    testRunning = false;
    while(1);  // Stop
  }
}
