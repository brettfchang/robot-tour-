// ==================== Sensor Diagnostics Test ====================
// This program tests encoders and gyro independently to verify accuracy
// Upload this to check if your sensors are working correctly

#include <Arduino.h>
#include <Wire.h>

// ---------- Robot Geometry ----------
const float COUNTS_PER_REV = 900.0;
const float WHEEL_DIAMETER_MM = 73.02;
const float WHEEL_BASE_MM = 172.3;
const int8_t DIR_A_SIGN = -1;
const int8_t DIR_B_SIGN = +1;

const float MM_PER_COUNT = (PI * WHEEL_DIAMETER_MM) / COUNTS_PER_REV;

// MPU6050
const uint8_t MPU6050_ADDR = 0x68;
const uint8_t MPU6050_PWR_MGMT_1 = 0x6B;
const uint8_t MPU6050_PWR_MGMT_2 = 0x6C;
const uint8_t MPU6050_GYRO_CONFIG = 0x1B;
const uint8_t MPU6050_GYRO_ZOUT_H = 0x47;
const uint8_t MPU6050_CONFIG = 0x1A;
const uint8_t MPU6050_SIGNAL_PATH_RESET = 0x68;

float gyroZBias = 0.0;
unsigned long lastGyroTime = 0;
bool gyroReady = false;
float heading = 0.0;

// Motor Driver
const uint8_t STBY = 9;
const uint8_t PWMA = 11, AIN1 = 10, AIN2 = 12;
const uint8_t PWMB = 5, BIN1 = 7, BIN2 = 6;

// Encoders
const uint8_t ENC_A1 = A3, ENC_A2 = A2;
const uint8_t ENC_B1 = A1, ENC_B2 = A0;

volatile long encCountA = 0, encCountB = 0;
volatile uint8_t prevA = 0, prevB = 0;

// Button
const uint8_t BTN_START = 8;

// Test mode
enum TestMode {
  TEST_IDLE,
  TEST_STRAIGHT,      // Drive straight, check if encoders match
  TEST_ROTATE_LEFT,   // Rotate left, check gyro vs encoders
  TEST_ROTATE_RIGHT,  // Rotate right, check gyro vs encoders
  TEST_DONE           // All tests complete
};

TestMode currentTest = TEST_IDLE;
TestMode nextTest = TEST_STRAIGHT;  // Which test to run next
unsigned long testStartMs = 0;

// Quadrature decoding
inline int8_t quadStep(uint8_t prev, uint8_t curr) {
  static const int8_t table[16] = {
    0, +1, -1, 0, -1, 0, 0, +1,
    +1, 0, 0, -1, 0, -1, +1, 0
  };
  return table[(prev << 2) | curr];
}

ISR(PCINT1_vect) {
  uint8_t pinc = PINC;
  uint8_t currA = (((pinc >> 3) & 1) << 1) | ((pinc >> 2) & 1);
  uint8_t currB = (((pinc >> 1) & 1) << 1) | ((pinc >> 0) & 1);
  int8_t da = quadStep(prevA, currA);
  int8_t db = quadStep(prevB, currB);
  if (da) encCountA += da;
  if (db) encCountB += db;
  prevA = currA;
  prevB = currB;
}

void setMotorA(int pwm) {
  pwm = constrain(pwm, -255, 255);
  digitalWrite(AIN1, pwm >= 0 ? HIGH : LOW);
  digitalWrite(AIN2, pwm >= 0 ? LOW : HIGH);
  analogWrite(PWMA, abs(pwm));
}

void setMotorB(int pwm) {
  pwm = constrain(pwm, -255, 255);
  digitalWrite(BIN1, pwm >= 0 ? HIGH : LOW);
  digitalWrite(BIN2, pwm >= 0 ? LOW : HIGH);
  analogWrite(PWMB, abs(pwm));
}

void motors_brake() {
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH); analogWrite(PWMA, 255);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, HIGH); analogWrite(PWMB, 255);
}

void initGyro() {
  Serial.println(F("Init MPU6050..."));
  Wire.begin();
  delay(100);

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_PWR_MGMT_1);
  Wire.write(0x80);
  Wire.endTransmission();
  delay(100);

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_PWR_MGMT_1);
  Wire.write(0x01);
  if (Wire.endTransmission() != 0) {
    Serial.println(F("ERROR: MPU6050 not found!"));
    while (1);
  }
  delay(100);

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_SIGNAL_PATH_RESET);
  Wire.write(0x07);
  Wire.endTransmission();
  delay(100);

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_GYRO_CONFIG);
  Wire.write(0x00);
  Wire.endTransmission();

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_CONFIG);
  Wire.write(0x02);
  Wire.endTransmission();

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_PWR_MGMT_2);
  Wire.write(0x00);
  Wire.endTransmission();
  delay(100);

  Serial.println(F("Calibrating gyro (keep robot still)..."));
  long sum = 0;
  for (int i = 0; i < 500; i++) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(MPU6050_GYRO_ZOUT_H);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU6050_ADDR, (uint8_t)2);
    if (Wire.available() >= 2) {
      sum += (Wire.read() << 8) | Wire.read();
    }
    if (i % 100 == 0) Serial.print(F("."));
    delay(5);
  }
  Serial.println();
  gyroZBias = (float)sum / 500.0;
  Serial.print(F("Gyro bias: "));
  Serial.println(gyroZBias);

  lastGyroTime = micros();
  gyroReady = true;
  Serial.println(F("Gyro ready!"));
}

void updateGyro() {
  if (!gyroReady) return;

  unsigned long now = micros();
  float dt = (now - lastGyroTime) / 1000000.0f;

  if (dt > 0.0001f && dt < 0.5f) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(MPU6050_GYRO_ZOUT_H);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU6050_ADDR, (uint8_t)2);

    if (Wire.available() >= 2) {
      int16_t raw = (Wire.read() << 8) | Wire.read();
      float rate = -((float)raw - gyroZBias) / 131.0f;
      heading += rate * dt;

      while (heading >= 360.0f) heading -= 360.0f;
      while (heading < 0.0f) heading += 360.0f;
    }
    lastGyroTime = now;
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("=== Sensor Diagnostics ==="));
  Serial.println();
  Serial.println(F("This program runs 3 tests:"));
  Serial.println(F("1. Drive straight - check if encoders are balanced"));
  Serial.println(F("2. Rotate left - check if gyro matches encoder rotation"));
  Serial.println(F("3. Rotate right - check if gyro matches encoder rotation"));
  Serial.println();
  Serial.println(F("Press button to start each test"));
  Serial.println();

  initGyro();

  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);
  pinMode(PWMA, OUTPUT); pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);

  pinMode(ENC_A1, INPUT_PULLUP); pinMode(ENC_A2, INPUT_PULLUP);
  pinMode(ENC_B1, INPUT_PULLUP); pinMode(ENC_B2, INPUT_PULLUP);

  PCICR |= (1 << PCIE1);
  PCMSK1 |= (1 << PCINT11) | (1 << PCINT10) | (1 << PCINT9) | (1 << PCINT8);

  uint8_t pinc = PINC;
  prevA = (((pinc >> 3) & 1) << 1) | ((pinc >> 2) & 1);
  prevB = (((pinc >> 1) & 1) << 1) | ((pinc >> 0) & 1);

  pinMode(BTN_START, INPUT_PULLUP);

  motors_brake();

  Serial.println(F("=== TEST 1: DRIVE STRAIGHT ==="));
  Serial.println(F("Press button to drive straight for 3 seconds"));
  Serial.println(F("Both encoders should count nearly the same"));
  Serial.println();
}

bool readButton() {
  static bool lastBtn = HIGH;
  static unsigned long lastChange = 0;

  bool btn = digitalRead(BTN_START);
  if (btn != lastBtn && (millis() - lastChange) > 30) {
    lastBtn = btn;
    lastChange = millis();
    if (btn == LOW) return true;
  }
  return false;
}

void loop() {
  updateGyro();

  if (currentTest == TEST_IDLE) {
    if (readButton()) {
      // Reset counters
      noInterrupts();
      encCountA = 0;
      encCountB = 0;
      interrupts();
      heading = 0;

      testStartMs = millis();
      currentTest = nextTest;

      if (currentTest == TEST_STRAIGHT) {
        Serial.println(F(">>> STARTING STRAIGHT TEST <<<"));
        setMotorA(140);
        setMotorB(140);
      } else if (currentTest == TEST_ROTATE_LEFT) {
        Serial.println(F(">>> STARTING ROTATE LEFT TEST <<<"));
        setMotorA(-140);
        setMotorB(140);
      } else if (currentTest == TEST_ROTATE_RIGHT) {
        Serial.println(F(">>> STARTING ROTATE RIGHT TEST <<<"));
        setMotorA(140);
        setMotorB(-140);
      }
    }
    return;
  }

  unsigned long elapsed = millis() - testStartMs;

  // Run test for 3 seconds
  if (elapsed >= 3000) {
    motors_brake();

    long countA, countB;
    noInterrupts();
    countA = encCountA;
    countB = encCountB;
    interrupts();

    float distA = (float)(DIR_A_SIGN * countA) * MM_PER_COUNT;
    float distB = (float)(DIR_B_SIGN * countB) * MM_PER_COUNT;
    float avgDist = (distA + distB) * 0.5f;

    // Calculate expected rotation from encoders
    float diffDist = distA - distB;
    float encoderRotation = (diffDist / WHEEL_BASE_MM) * RAD_TO_DEG;

    Serial.println();
    Serial.println(F("=== TEST RESULTS ==="));

    if (currentTest == TEST_STRAIGHT) {
      Serial.print(F("Encoder A: ")); Serial.print(countA);
      Serial.print(F(" counts = ")); Serial.print(distA, 1); Serial.println(F("mm"));

      Serial.print(F("Encoder B: ")); Serial.print(countB);
      Serial.print(F(" counts = ")); Serial.print(distB, 1); Serial.println(F("mm"));

      Serial.print(F("Difference: ")); Serial.print(abs(distA - distB), 1); Serial.println(F("mm"));
      Serial.print(F("Percent diff: ")); Serial.print(100.0 * abs(distA - distB) / avgDist, 1); Serial.println(F("%"));

      Serial.print(F("Gyro heading: ")); Serial.print(heading, 2); Serial.println(F("°"));
      Serial.print(F("Expected (from encoders): ")); Serial.print(encoderRotation, 2); Serial.println(F("°"));

      Serial.println();
      if (abs(distA - distB) < avgDist * 0.05) {
        Serial.println(F("✓ PASS: Encoders are well balanced (<5% diff)"));
      } else {
        Serial.println(F("✗ FAIL: Encoders differ by >5% - check wiring or calibration"));
      }

      if (abs(heading) < 5.0) {
        Serial.println(F("✓ PASS: Gyro shows minimal drift (<5°)"));
      } else {
        Serial.println(F("✗ FAIL: Gyro drifted >5° - check calibration or vibration"));
      }

      Serial.println();
      Serial.println(F("=== TEST 2: ROTATE LEFT (CCW) ==="));
      Serial.println(F("Press button to rotate left for 3 seconds"));
      Serial.println(F("Gyro should match encoder-calculated rotation"));
      Serial.println();

      currentTest = TEST_IDLE;  // Wait for button press
      nextTest = TEST_ROTATE_LEFT;

    } else if (currentTest == TEST_ROTATE_LEFT) {
      Serial.print(F("Encoder A: ")); Serial.print(countA);
      Serial.print(F(" counts = ")); Serial.print(distA, 1); Serial.println(F("mm"));

      Serial.print(F("Encoder B: ")); Serial.print(countB);
      Serial.print(F(" counts = ")); Serial.print(distB, 1); Serial.println(F("mm"));

      Serial.print(F("Gyro rotation: ")); Serial.print(heading, 2); Serial.println(F("°"));
      Serial.print(F("Encoder rotation: ")); Serial.print(encoderRotation, 2); Serial.println(F("°"));
      Serial.print(F("Difference: ")); Serial.print(abs(heading - encoderRotation), 2); Serial.println(F("°"));

      Serial.println();
      if (abs(heading - encoderRotation) < 10.0) {
        Serial.println(F("✓ PASS: Gyro matches encoders (<10° diff)"));
      } else {
        Serial.println(F("✗ FAIL: Gyro differs from encoders by >10°"));
      }

      Serial.println();
      Serial.println(F("=== TEST 3: ROTATE RIGHT (CW) ==="));
      Serial.println(F("Press button to rotate right for 3 seconds"));
      Serial.println();

      currentTest = TEST_IDLE;  // Wait for button press
      nextTest = TEST_ROTATE_RIGHT;

    } else if (currentTest == TEST_ROTATE_RIGHT) {
      Serial.print(F("Encoder A: ")); Serial.print(countA);
      Serial.print(F(" counts = ")); Serial.print(distA, 1); Serial.println(F("mm"));

      Serial.print(F("Encoder B: ")); Serial.print(countB);
      Serial.print(F(" counts = ")); Serial.print(distB, 1); Serial.println(F("mm"));

      // For right rotation, heading will be negative, normalize it
      float normalizedHeading = heading;
      if (normalizedHeading > 180.0f) normalizedHeading -= 360.0f;

      Serial.print(F("Gyro rotation: ")); Serial.print(normalizedHeading, 2); Serial.println(F("°"));
      Serial.print(F("Encoder rotation: ")); Serial.print(encoderRotation, 2); Serial.println(F("°"));
      Serial.print(F("Difference: ")); Serial.print(abs(normalizedHeading - encoderRotation), 2); Serial.println(F("°"));

      Serial.println();
      if (abs(normalizedHeading - encoderRotation) < 10.0) {
        Serial.println(F("✓ PASS: Gyro matches encoders (<10° diff)"));
      } else {
        Serial.println(F("✗ FAIL: Gyro differs from encoders by >10°"));
      }

      Serial.println();
      Serial.println(F("=== ALL TESTS COMPLETE ==="));
      Serial.println(F("If all tests passed, your sensors are accurate!"));
      Serial.println(F("If tests failed, check:"));
      Serial.println(F("  - Encoder wiring and direction signs"));
      Serial.println(F("  - Gyro calibration (keep robot still during startup)"));
      Serial.println(F("  - Motor vibration affecting gyro"));
      Serial.println(F("  - Wheel diameters in code match actual wheels"));
      Serial.println();

      currentTest = TEST_DONE;
      return;
    }

    return;
  }

  if (currentTest == TEST_DONE) {
    // All tests complete, do nothing
    return;
  }

  // Log progress every 500ms
  static unsigned long lastLog = 0;
  if (millis() - lastLog >= 500) {
    Serial.print(F("t=")); Serial.print(elapsed / 1000.0, 1); Serial.print(F("s"));

    long countA, countB;
    noInterrupts();
    countA = encCountA;
    countB = encCountB;
    interrupts();

    Serial.print(F(" | Enc: ")); Serial.print(countA);
    Serial.print(F(",")); Serial.print(countB);
    Serial.print(F(" | Hdg: ")); Serial.println(heading, 1);

    lastLog = millis();
  }
}
