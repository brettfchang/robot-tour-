// ==================== Simple Gyro Turn Calibration ====================
// Memory-optimized version for Arduino Uno
// Finds the optimal target angle for 90-degree turns
// Runs 40 trials after finding the right angle (3x validation)

#include <Arduino.h>
#include <Wire.h>

// ==================== MPU6050 Configuration ====================
const uint8_t MPU6050_ADDR = 0x68;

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

// ==================== Encoders ====================
const uint8_t ENC_A1 = A3;
const uint8_t ENC_A2 = A2;
const uint8_t ENC_B1 = A1;
const uint8_t ENC_B2 = A0;

volatile long encCountA = 0;
volatile long encCountB = 0;
volatile uint8_t prevA = 0;
volatile uint8_t prevB = 0;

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
const float ERROR_THRESHOLD = 0.08;  // Error threshold for "found it"

// ==================== Calibration State ====================
float targetAngle = 90.0;
float bestTarget = 90.0;
float bestError = 999.0;
int testCount = 0;
bool calibrating = false;

// New variables for 3x validation and 40 trials
int consecutiveGoodTurns = 0;
bool foundOptimalAngle = false;
float confirmedBestAngle = 90.0;

// PID variables
float pidI = 0.0;
float pidPrevErr = 0.0;
float startHeading = 0.0;
unsigned long moveStartMs = 0;

// ==================== Simple Functions ====================
void initGyro() {
  Wire.begin();
  delay(100);
  
  // Wake up MPU6050
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B);  // PWR_MGMT_1
  Wire.write(0x01);  // Use PLL with X axis gyroscope
  if (Wire.endTransmission() != 0) {
    Serial.println(F("MPU6050 not found!"));
    while(1);
  }
  delay(100);
  
  // Configure gyro (±250 deg/s)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1B);  // GYRO_CONFIG
  Wire.write(0x00);
  Wire.endTransmission();
  
  // Calibrate
  Serial.print(F("Calibrating"));
  long sum = 0;
  for (int i = 0; i < 200; i++) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x47);  // GYRO_ZOUT_H
    Wire.endTransmission(false);
    Wire.requestFrom(MPU6050_ADDR, (uint8_t)2);
    if (Wire.available() >= 2) {
      int16_t raw = (Wire.read() << 8) | Wire.read();
      sum += raw;
    }
    if (i % 20 == 0) Serial.print(F("."));
    delay(10);
  }
  gyroZBias = (float)sum / 200.0;
  Serial.println(F(" Done!"));
  
  lastGyroTime = micros();
}

void updateGyro() {
  unsigned long now = micros();
  float dt = (now - lastGyroTime) / 1000000.0f;
  
  if (dt > 0.001f && dt < 0.5f) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x47);  // GYRO_ZOUT_H
    Wire.endTransmission(false);
    Wire.requestFrom(MPU6050_ADDR, (uint8_t)2);
    
    if (Wire.available() >= 2) {
      int16_t raw = (Wire.read() << 8) | Wire.read();
      float rate = ((float)raw - gyroZBias) / 131.0f;
      rate = -rate;  // Reversed as in original
      
      // No noise threshold - integrate all readings for maximum accuracy
      gyroHeading += rate * dt;
    }
    lastGyroTime = now;
  }
}

void setMotors(int pwmA, int pwmB) {
  // Motor A
  if (pwmA >= 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
    pwmA = -pwmA;
  }
  analogWrite(PWMA, constrain(pwmA, 0, 255));
  
  // Motor B
  if (pwmB >= 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
    pwmB = -pwmB;
  }
  analogWrite(PWMB, constrain(pwmB, 0, 255));
}

void stopMotors() {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMA, 255);
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMB, 255);
}

// Simple quadrature ISR
ISR(PCINT1_vect) {
  uint8_t pinc = PINC;
  uint8_t currA = (((pinc >> 3) & 1) << 1) | ((pinc >> 2) & 1);
  uint8_t currB = (((pinc >> 1) & 1) << 1) | ((pinc >> 0) & 1);
  
  // Simplified counting - just track changes
  if (currA != prevA) encCountA++;
  if (currB != prevB) encCountB++;
  
  prevA = currA;
  prevB = currB;
}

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

// Execute a turn and return actual angle
float executeTurn(float target, bool isRightTurn) {
  Serial.print(isRightTurn ? F("RIGHT ") : F("LEFT "));
  Serial.print(F("Target: "));
  Serial.print(abs(target), 1);
  Serial.print(F(" -> "));
  
  // Adjust target for direction
  float actualTarget = isRightTurn ? abs(target) : -abs(target);
  
  // Reset for this turn
  gyroHeading = 0.0;
  startHeading = 0.0;
  pidI = 0.0;
  pidPrevErr = 0.0;
  moveStartMs = millis();
  lastGyroTime = micros();
  
  // Track if we've been close to target
  bool wasCloseToTarget = false;
  int closeCount = 0;
  
  // Run turn
  while (millis() - moveStartMs < 3000) {  // 3 second timeout
    updateGyro();
    
    float current = gyroHeading - startHeading;
    float error = actualTarget - current;
    
    // Stop if close enough
    if (abs(error) < 0.5) {
      closeCount++;
      if (closeCount > 0) {  // Must be close for 5 cycles
        stopMotors();
        delay(100);
        break;
      }
      wasCloseToTarget = true;
    } else {
      closeCount = 0;
    }
    
    // PREVENT REVERSAL: If we were close and now error changed sign, stop
    if (wasCloseToTarget && abs(error) > 2.0) {
      // We've overshot and are moving away - just stop
      stopMotors();
      delay(100);
      break;
    }
    
    // Simple PID
    pidI += error * 0.01;
    pidI = constrain(pidI, -50, 50);
    float d = (error - pidPrevErr) * 100;
    pidPrevErr = error;
    
    float output = TURN_KP * error + TURN_KI * pidI + TURN_KD * d;
    int pwm = constrain((int)output, -MAX_TURN_PWM, MAX_TURN_PWM);
    
    // Add deadband
    if (abs(pwm) < MIN_TURN_PWM && abs(pwm) > 0) {
      pwm = (pwm > 0) ? MIN_TURN_PWM : -MIN_TURN_PWM;
    }
    
    // Slow down near target - but maintain minimum PWM
    if (abs(error) < 15.0) {
      float scale = abs(error) / 15.0;
      scale = constrain(scale, 0.3, 1.0);  // Don't go below 30% to help maintain MIN_TURN_PWM
      pwm = pwm * scale;
      if (abs(pwm) < MIN_TURN_PWM && abs(pwm) > 0) {
        pwm = (pwm > 0) ? MIN_TURN_PWM : -MIN_TURN_PWM;
      }
    }
    
    setMotors(pwm, -pwm);
    delay(5);  // 200 Hz update rate for better accuracy
  }
  
  stopMotors();

  // Wait for robot to settle and keep updating gyro to capture final angle
  unsigned long settleStart = millis();
  while (millis() - settleStart < 200) {
    updateGyro();
    delay(10);
  }

  float actual = gyroHeading - startHeading;

  Serial.print(F("Actual: "));
  Serial.print(abs(actual), 1);
  Serial.print(F(" (Err: "));
  float err = abs(actual) - 90.0;
  if (err >= 0) Serial.print(F("+"));
  Serial.print(err, 1);
  Serial.println(F(")"));

  return abs(actual);  // Return absolute value for comparison
}

// Run 40 trials with the confirmed best angle
void run40Trials(float angle) {
  Serial.println(F("\n=== RUNNING 40 TRIALS ==="));
  Serial.print(F("Using angle: "));
  Serial.println(angle, 2);
  Serial.println(F("100ms delay between turns\n"));
  
  float sum = 0;
  float sumRight = 0;
  float sumLeft = 0;
  float minError = 999.0;
  float maxError = -999.0;
  int withinThreshold = 0;
  int rightCount = 0;
  int leftCount = 0;
  
  // Arrays to store results for standard deviation calculation
  float rightTurns[20];
  float leftTurns[20];
  
  for (int i = 0; i < 40; i++) {
    Serial.print(F("\n--- Trial "));
    Serial.print(i + 1);
    Serial.println(F("/40 ---"));
    
    // Alternate between right and left turns
    bool isRightTurn = (i % 2 == 0);
    
    float actual = executeTurn(angle, isRightTurn);
    float error = actual - 90.0;
    
    sum += actual;
    
    // Store results by direction
    if (isRightTurn) {
      rightTurns[rightCount] = actual;
      sumRight += actual;
      rightCount++;
    } else {
      leftTurns[leftCount] = actual;
      sumLeft += actual;
      leftCount++;
    }
    
    if (error < minError) minError = error;
    if (error > maxError) maxError = error;
    if (abs(error) <= ERROR_THRESHOLD) withinThreshold++;
    
    // 100ms delay between turns
    delay(100);
  }
  
  // Calculate averages
  float avgOverall = sum / 40.0;
  float avgRight = sumRight / (float)rightCount;
  float avgLeft = sumLeft / (float)leftCount;
  
  // Calculate standard deviations
  float varRight = 0;
  float varLeft = 0;
  float varOverall = 0;
  
  // Right turns variance
  for (int i = 0; i < rightCount; i++) {
    float diff = rightTurns[i] - avgRight;
    varRight += diff * diff;
    float diffOverall = rightTurns[i] - avgOverall;
    varOverall += diffOverall * diffOverall;
  }
  
  // Left turns variance
  for (int i = 0; i < leftCount; i++) {
    float diff = leftTurns[i] - avgLeft;
    varLeft += diff * diff;
    float diffOverall = leftTurns[i] - avgOverall;
    varOverall += diffOverall * diffOverall;
  }
  
  float stdDevRight = sqrt(varRight / (float)rightCount);
  float stdDevLeft = sqrt(varLeft / (float)leftCount);
  float stdDevOverall = sqrt(varOverall / 40.0);
  
  // Display final statistics
  Serial.println(F("\n=== FINAL RESULTS ==="));
  Serial.println(F("\n--- Overall Statistics ---"));
  Serial.print(F("Average angle: "));
  Serial.println(avgOverall, 2);
  Serial.print(F("Std deviation: "));
  Serial.println(stdDevOverall, 2);
  Serial.print(F("Min error: "));
  Serial.println(minError, 2);
  Serial.print(F("Max error: "));
  Serial.println(maxError, 2);
  
  Serial.println(F("\n--- Right Turns ---"));
  Serial.print(F("Count: "));
  Serial.println(rightCount);
  Serial.print(F("Average: "));
  Serial.println(avgRight, 2);
  Serial.print(F("Std deviation: "));
  Serial.println(stdDevRight, 2);
  
  Serial.println(F("\n--- Left Turns ---"));
  Serial.print(F("Count: "));
  Serial.println(leftCount);
  Serial.print(F("Average: "));
  Serial.println(avgLeft, 2);
  Serial.print(F("Std deviation: "));
  Serial.println(stdDevLeft, 2);
  
  Serial.println(F("\n--- Success Rate ---"));
  Serial.print(F("Within ±"));
  Serial.print(ERROR_THRESHOLD, 2);
  Serial.print(F("°: "));
  Serial.print(withinThreshold);
  Serial.println(F("/40"));
  Serial.print(F("Success rate: "));
  Serial.print((withinThreshold * 100.0) / 40.0, 2);
  Serial.println(F("%"));
  
  Serial.println(F("\n=== COMPLETE ==="));
}

// ==================== Setup ====================
void setup() {
  Serial.begin(115200);
  
  // Wait a moment for serial
  delay(500);
  
  Serial.println(F("\n=== GYRO CALIBRATION ==="));
  Serial.println(F("Finds optimal angle for 90 deg turns"));
  Serial.println(F("Must be within error 3x in a row"));
  Serial.println(F("Then runs 40 trials"));
  
  // Setup motor pins
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);
  pinMode(PWMA, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  
  // Setup encoders
  pinMode(ENC_A1, INPUT_PULLUP);
  pinMode(ENC_A2, INPUT_PULLUP);
  pinMode(ENC_B1, INPUT_PULLUP);
  pinMode(ENC_B2, INPUT_PULLUP);
  
  // Enable interrupts for encoders
  PCICR |= (1 << PCIE1);
  PCMSK1 |= 0x0F;  // A0-A3
  
  uint8_t pinc = PINC;
  prevA = (((pinc >> 3) & 1) << 1) | ((pinc >> 2) & 1);
  prevB = (((pinc >> 1) & 1) << 1) | ((pinc >> 0) & 1);
  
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
  
  if (!calibrating) {
    if (readButton()) {
      Serial.println(F("\n=== STARTING CALIBRATION ===\n"));
      Serial.println(F("Will alternate RIGHT and LEFT turns"));
      calibrating = true;
      targetAngle = 90.0;
      bestTarget = 90.0;
      bestError = 999.0;
      testCount = 0;
      consecutiveGoodTurns = 0;
      foundOptimalAngle = false;

      // Keep gyro updated during initial delay
      unsigned long delayStart = millis();
      while (millis() - delayStart < 1000) {
        updateGyro();
        delay(10);
      }
    }
    return;
  }
  
  // If we've found the optimal angle, run the 40 trials
  if (foundOptimalAngle) {
    run40Trials(confirmedBestAngle);
    calibrating = false;
    while(1);  // Done
  }
  
  // Alternate between right and left turns
  bool isRightTurn = (testCount % 2 == 0);
  
  // Perform test
  float actual = executeTurn(targetAngle, isRightTurn);
  float error = abs(actual - 90.0);
  testCount++;
  
  // Check if this turn was within threshold
  if (error <= ERROR_THRESHOLD) {
    consecutiveGoodTurns++;
    Serial.print(F(">>> Good turn! ("));
    Serial.print(consecutiveGoodTurns);
    Serial.println(F("/3 consecutive) <<<"));
    
    // Check if we've had 3 consecutive good turns
    if (consecutiveGoodTurns >= 3) {
      Serial.println(F("\n=== FOUND OPTIMAL ANGLE! ==="));
      Serial.print(F("Angle: "));
      Serial.println(targetAngle, 2);
      confirmedBestAngle = targetAngle;
      foundOptimalAngle = true;
      delay(2000);
      return;  // Will run 40 trials on next loop iteration
    }
  } else {
    // Reset counter if turn was not within threshold
    consecutiveGoodTurns = 0;
    Serial.println(F("(Counter reset)"));
  }
  
  // Update best if better
  if (error < bestError) {
    bestError = error;
    bestTarget = targetAngle;
    Serial.print(F(">>> NEW BEST: "));
    Serial.print(bestTarget, 1);
    Serial.print(F(" (error: "));
    Serial.print(bestError, 1);
    Serial.println(F(") <<<"));
  }

  // Continue searching
  if (testCount < 50) {  // Increased max search attempts
    // Pause between tests while keeping gyro updated
    unsigned long delayStart = millis();
    while (millis() - delayStart < 1000) {
      updateGyro();
      delay(10);
    }

    // SIMPLE DIRECT ADJUSTMENT: Compensate for the error
    // If we turned 91° but wanted 90°, reduce target by 1°
    // If we turned 89° but wanted 90°, increase target by 1°
    float errorFromGoal = actual - 90.0;  // Positive = overshot, Negative = undershot
    targetAngle = targetAngle - errorFromGoal;

    // Keep in bounds
    targetAngle = constrain(targetAngle, 85.0, 95.0);

    Serial.print(F("\nNext: "));
    Serial.print(targetAngle, 2);
    Serial.print(F(" (adjusted by "));
    if (errorFromGoal >= 0) Serial.print(F("-"));
    else Serial.print(F("+"));
    Serial.print(abs(errorFromGoal), 2);
    Serial.println(F("°)\n"));

    // Short pause
    delayStart = millis();
    while (millis() - delayStart < 500) {
      updateGyro();
      delay(10);
    }
  } else {
    // Max tests reached without finding 3 consecutive good turns
    Serial.println(F("\n=== MAX TESTS REACHED ==="));
    Serial.print(F("Using best found: "));
    Serial.print(bestTarget, 1);
    Serial.print(F(" (error: "));
    Serial.print(bestError, 1);
    Serial.println(F(")"));
    
    // Use the best we found
    confirmedBestAngle = bestTarget;
    foundOptimalAngle = true;
    delay(2000);
  }
}