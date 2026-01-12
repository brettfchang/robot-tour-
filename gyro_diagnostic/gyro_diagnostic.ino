// ==================== MPU6050 Gyro Diagnostic Tool ====================
// Tests for: tilt, drift, noise, and rotation accuracy
// Upload this sketch to diagnose gyro issues

#include <Arduino.h>
#include <Wire.h>

// ==================== MPU6050 Constants ====================
const uint8_t MPU6050_ADDR = 0x68;
const uint8_t MPU6050_PWR_MGMT_1 = 0x6B;
const uint8_t MPU6050_GYRO_CONFIG = 0x1B;
const uint8_t MPU6050_CONFIG = 0x1A;
const uint8_t MPU6050_ACCEL_CONFIG = 0x1C;
const uint8_t MPU6050_GYRO_ZOUT_H = 0x47;
const uint8_t MPU6050_ACCEL_XOUT_H = 0x3B;

float gyroZBias = 0.0;
float gyroHeading = 0.0;
unsigned long lastGyroTime = 0;

// Button on D8
const uint8_t BTN_START = 8;

// ==================== MPU6050 Functions ====================
void initMPU6050() {
  Wire.begin();
  delay(100);

  Serial.println(F("\n=== Initializing MPU6050 ==="));

  // Wake up MPU6050
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_PWR_MGMT_1);
  Wire.write(0x01);  // PLL with X axis gyroscope reference
  byte error = Wire.endTransmission();

  if (error != 0) {
    Serial.println(F("ERROR: MPU6050 not found!"));
    Serial.println(F("Check I2C connections (SDA=A4, SCL=A5)"));
    while(1);
  }

  delay(100);

  // Configure gyro (±250 deg/s)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_GYRO_CONFIG);
  Wire.write(0x00);
  Wire.endTransmission();

  // Configure accelerometer (±2g)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_ACCEL_CONFIG);
  Wire.write(0x00);
  Wire.endTransmission();

  // Configure DLPF
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_CONFIG);
  Wire.write(0x03);  // 44Hz bandwidth
  Wire.endTransmission();

  Serial.println(F("MPU6050 initialized successfully!"));
}

// Read raw gyro Z
int16_t readGyroZ() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_GYRO_ZOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDR, (uint8_t)2);

  if (Wire.available() >= 2) {
    return (Wire.read() << 8) | Wire.read();
  }
  return 0;
}

// Read raw accelerometer values
void readAccel(int16_t &ax, int16_t &ay, int16_t &az) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_ACCEL_XOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDR, (uint8_t)6);

  if (Wire.available() >= 6) {
    ax = (Wire.read() << 8) | Wire.read();
    ay = (Wire.read() << 8) | Wire.read();
    az = (Wire.read() << 8) | Wire.read();
  }
}

// Update gyro heading
void updateGyro() {
  unsigned long now = micros();
  float dt = (now - lastGyroTime) / 1000000.0f;

  if (dt > 0.0001f && dt < 0.5f) {
    int16_t raw = readGyroZ();
    float rate = ((float)raw - gyroZBias) / 131.0f;  // 131 LSB/(deg/s) for ±250 range
    rate = -rate;  // Reversed as in your main code

    gyroHeading += rate * dt;
    lastGyroTime = now;
  }
}

// ==================== Test 1: Check if Gyro is Level ====================
void testLevel() {
  Serial.println(F("\n========================================"));
  Serial.println(F("TEST 1: LEVEL CHECK"));
  Serial.println(F("========================================"));
  Serial.println(F("Checking if gyro Z-axis is vertical..."));
  Serial.println(F("Robot must be stationary on flat surface!"));
  delay(2000);

  // Read accelerometer multiple times and average
  long axSum = 0, aySum = 0, azSum = 0;
  int samples = 100;

  for (int i = 0; i < samples; i++) {
    int16_t ax, ay, az;
    readAccel(ax, ay, az);
    axSum += ax;
    aySum += ay;
    azSum += az;
    delay(10);
  }

  float ax = axSum / (float)samples;
  float ay = aySum / (float)samples;
  float az = azSum / (float)samples;

  // Convert to g's (16384 LSB/g for ±2g range)
  float axG = ax / 16384.0f;
  float ayG = ay / 16384.0f;
  float azG = az / 16384.0f;

  Serial.println(F("\nAccelerometer readings (in g's):"));
  Serial.print(F("  X: ")); Serial.println(axG, 3);
  Serial.print(F("  Y: ")); Serial.println(ayG, 3);
  Serial.print(F("  Z: ")); Serial.println(azG, 3);

  // Calculate tilt angles
  // When level, Z should read ~1g, X and Y should read ~0g
  float tiltX = atan2(axG, sqrt(ayG*ayG + azG*azG)) * 180.0 / PI;
  float tiltY = atan2(ayG, sqrt(axG*axG + azG*azG)) * 180.0 / PI;
  float totalTilt = sqrt(tiltX*tiltX + tiltY*tiltY);

  Serial.println(F("\nTilt from vertical:"));
  Serial.print(F("  X-axis tilt: ")); Serial.print(tiltX, 1); Serial.println(F("°"));
  Serial.print(F("  Y-axis tilt: ")); Serial.print(tiltY, 1); Serial.println(F("°"));
  Serial.print(F("  Total tilt: ")); Serial.print(totalTilt, 1); Serial.println(F("°"));

  Serial.println(F("\n--- DIAGNOSIS ---"));
  if (totalTilt < 2.0) {
    Serial.println(F("✓ EXCELLENT: Gyro is level!"));
    Serial.println(F("  Tilt error < 2° - negligible impact"));
  } else if (totalTilt < 5.0) {
    Serial.println(F("✓ GOOD: Minor tilt detected"));
    Serial.print(F("  Error: ~")); Serial.print(100 * (1 - cos(totalTilt * PI / 180.0)), 1); Serial.println(F("%"));
    Serial.println(F("  Should still work well"));
  } else if (totalTilt < 15.0) {
    Serial.println(F("⚠ WARNING: Moderate tilt detected"));
    Serial.print(F("  Error: ~")); Serial.print(100 * (1 - cos(totalTilt * PI / 180.0)), 1); Serial.println(F("%"));
    Serial.println(F("  May cause systematic turn errors"));
    Serial.println(F("  Recommend re-mounting gyro more level"));
  } else {
    Serial.println(F("✗ PROBLEM: Severe tilt detected!"));
    Serial.print(F("  Error: ~")); Serial.print(100 * (1 - cos(totalTilt * PI / 180.0)), 1); Serial.println(F("%"));
    Serial.println(F("  MUST re-mount gyro to be level!"));
  }
}

// ==================== Test 2: Drift Test ====================
void testDrift() {
  Serial.println(F("\n========================================"));
  Serial.println(F("TEST 2: DRIFT TEST"));
  Serial.println(F("========================================"));
  Serial.println(F("Measuring gyro drift over 30 seconds..."));
  Serial.println(F("Robot must remain COMPLETELY STILL!"));
  delay(3000);

  // Quick calibration
  Serial.print(F("Calibrating"));
  long sum = 0;
  for (int i = 0; i < 200; i++) {
    sum += readGyroZ();
    if (i % 40 == 0) Serial.print(F("."));
    delay(10);
  }
  gyroZBias = (float)sum / 200.0;
  Serial.println(F(" Done!"));

  Serial.println(F("\nStarting 30-second drift test..."));
  gyroHeading = 0.0;
  lastGyroTime = micros();

  unsigned long startTime = millis();
  float maxDrift = 0.0;
  int samples = 0;

  while (millis() - startTime < 30000) {
    updateGyro();

    // Report every 5 seconds
    if (samples % 1000 == 0) {
      unsigned long elapsed = (millis() - startTime) / 1000;
      Serial.print(F("  ")); Serial.print(elapsed); Serial.print(F("s: "));
      Serial.print(gyroHeading, 2); Serial.println(F("°"));

      if (abs(gyroHeading) > abs(maxDrift)) {
        maxDrift = gyroHeading;
      }
    }

    samples++;
    delay(5);  // 200 Hz update rate
  }

  Serial.println(F("\n--- RESULTS ---"));
  Serial.print(F("Final drift: ")); Serial.print(gyroHeading, 2); Serial.println(F("°"));
  Serial.print(F("Drift rate: ")); Serial.print(gyroHeading / 30.0, 3); Serial.println(F("°/sec"));

  Serial.println(F("\n--- DIAGNOSIS ---"));
  float driftRate = abs(gyroHeading) / 30.0;
  if (driftRate < 0.1) {
    Serial.println(F("✓ EXCELLENT: Very low drift"));
    Serial.println(F("  < 0.1°/sec - gyro bias well calibrated"));
  } else if (driftRate < 0.5) {
    Serial.println(F("✓ GOOD: Acceptable drift"));
    Serial.println(F("  Minor drift, shouldn't affect short runs"));
  } else if (driftRate < 2.0) {
    Serial.println(F("⚠ WARNING: Moderate drift"));
    Serial.println(F("  May accumulate error over time"));
    Serial.println(F("  Consider recalibrating or checking temperature"));
  } else {
    Serial.println(F("✗ PROBLEM: High drift!"));
    Serial.println(F("  Sensor may be faulty or still warming up"));
    Serial.println(F("  Try: 1) Wait 5 min for warmup, 2) Recalibrate"));
  }
}

// ==================== Test 3: Noise Test ====================
void testNoise() {
  Serial.println(F("\n========================================"));
  Serial.println(F("TEST 3: NOISE TEST"));
  Serial.println(F("========================================"));
  Serial.println(F("Measuring sensor noise..."));
  Serial.println(F("Robot must remain COMPLETELY STILL!"));
  delay(2000);

  // Collect raw samples
  const int numSamples = 500;
  float rates[100];  // Store subset for statistics
  float sum = 0;
  float minRate = 999.0;
  float maxRate = -999.0;

  for (int i = 0; i < numSamples; i++) {
    int16_t raw = readGyroZ();
    float rate = ((float)raw - gyroZBias) / 131.0f;
    rate = -rate;

    sum += rate;
    if (rate < minRate) minRate = rate;
    if (rate > maxRate) maxRate = rate;

    // Store every 5th sample for detailed stats
    if (i % 5 == 0 && (i/5) < 100) {
      rates[i/5] = rate;
    }

    delay(5);
  }

  float avgRate = sum / numSamples;
  float peakToPeak = maxRate - minRate;

  // Calculate standard deviation
  float variance = 0;
  for (int i = 0; i < 100; i++) {
    float diff = rates[i] - avgRate;
    variance += diff * diff;
  }
  float stdDev = sqrt(variance / 100.0);

  Serial.println(F("\n--- RESULTS ---"));
  Serial.print(F("Average rate: ")); Serial.print(avgRate, 3); Serial.println(F("°/s"));
  Serial.print(F("Std deviation: ")); Serial.print(stdDev, 3); Serial.println(F("°/s"));
  Serial.print(F("Peak-to-peak: ")); Serial.print(peakToPeak, 3); Serial.println(F("°/s"));

  Serial.println(F("\n--- DIAGNOSIS ---"));
  if (stdDev < 0.05) {
    Serial.println(F("✓ EXCELLENT: Very low noise"));
    Serial.println(F("  Sensor is performing optimally"));
  } else if (stdDev < 0.2) {
    Serial.println(F("✓ GOOD: Acceptable noise level"));
    Serial.println(F("  Normal for MPU6050"));
  } else if (stdDev < 0.5) {
    Serial.println(F("⚠ WARNING: Elevated noise"));
    Serial.println(F("  May be vibration or electrical interference"));
    Serial.println(F("  Check mounting and wiring"));
  } else {
    Serial.println(F("✗ PROBLEM: High noise!"));
    Serial.println(F("  Check: 1) Vibration, 2) Loose connections"));
    Serial.println(F("         3) Power supply noise"));
  }
}

// ==================== Test 4: Rotation Accuracy ====================
void testRotationAccuracy() {
  Serial.println(F("\n========================================"));
  Serial.println(F("TEST 4: ROTATION ACCURACY TEST"));
  Serial.println(F("========================================"));
  Serial.println(F("This tests 360° rotation accuracy"));
  Serial.println(F("\nInstructions:"));
  Serial.println(F("1. Press button to start"));
  Serial.println(F("2. SLOWLY rotate robot 360° clockwise"));
  Serial.println(F("3. Return to EXACT starting position"));
  Serial.println(F("4. Press button when complete"));
  Serial.println(F("\nPress button to begin..."));

  // Wait for button press
  while (digitalRead(BTN_START) == HIGH) {
    delay(10);
  }
  delay(500);  // Debounce

  Serial.println(F("\n>>> ROTATE NOW <<<"));
  gyroHeading = 0.0;
  lastGyroTime = micros();

  unsigned long startTime = millis();
  bool rotating = true;

  while (rotating) {
    updateGyro();

    // Check button
    if (digitalRead(BTN_START) == LOW) {
      delay(50);  // Debounce
      if (digitalRead(BTN_START) == LOW) {
        rotating = false;
      }
    }

    // Report angle every second
    static unsigned long lastReport = 0;
    if (millis() - lastReport > 1000) {
      Serial.print(F("Current: ")); Serial.print(gyroHeading, 1); Serial.println(F("°"));
      lastReport = millis();
    }

    delay(5);
  }

  float finalAngle = gyroHeading;
  Serial.println(F("\n>>> STOPPED <<<"));

  Serial.println(F("\n--- RESULTS ---"));
  Serial.print(F("Measured angle: ")); Serial.print(finalAngle, 2); Serial.println(F("°"));
  Serial.print(F("Expected: 360.00°"));
  Serial.print(F("\nError: "));
  float error = finalAngle - 360.0;
  if (error >= 0) Serial.print(F("+"));
  Serial.print(error, 2); Serial.println(F("°"));
  Serial.print(F("Error %: ")); Serial.print((error / 360.0) * 100.0, 2); Serial.println(F("%"));

  Serial.println(F("\n--- DIAGNOSIS ---"));
  float absError = abs(error);
  if (absError < 5.0) {
    Serial.println(F("✓ EXCELLENT: Very accurate!"));
    Serial.println(F("  < 1.4% error - gyro calibration is good"));
  } else if (absError < 15.0) {
    Serial.println(F("✓ GOOD: Acceptable accuracy"));
    Serial.println(F("  May improve with better calibration"));
  } else if (absError < 30.0) {
    Serial.println(F("⚠ WARNING: Moderate error"));
    Serial.println(F("  Possible causes:"));
    Serial.println(F("  - Gyro not level (see Test 1)"));
    Serial.println(F("  - Rotated too fast"));
    Serial.println(F("  - Didn't return to exact position"));
  } else {
    Serial.println(F("✗ PROBLEM: Large error!"));
    Serial.println(F("  Check:"));
    Serial.println(F("  - Gyro mounting/orientation"));
    Serial.println(F("  - Sensor may be faulty"));
    Serial.println(F("  - Gyro direction reversed incorrectly"));
  }
}

// ==================== Button Helper ====================
bool waitForButton(const __FlashStringHelper* msg) {
  Serial.println(msg);
  while (digitalRead(BTN_START) == HIGH) {
    delay(10);
  }
  delay(300);  // Debounce
  while (digitalRead(BTN_START) == LOW) {
    delay(10);
  }
  delay(300);
  return true;
}

// ==================== Setup ====================
void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println(F("\n\n"));
  Serial.println(F("========================================"));
  Serial.println(F("   MPU6050 GYRO DIAGNOSTIC TOOL"));
  Serial.println(F("========================================"));
  Serial.println(F("This will test:"));
  Serial.println(F("  1. Level (is Z-axis vertical?)"));
  Serial.println(F("  2. Drift (bias calibration quality)"));
  Serial.println(F("  3. Noise (sensor/vibration issues)"));
  Serial.println(F("  4. Accuracy (360° rotation test)"));
  Serial.println(F("========================================"));

  pinMode(BTN_START, INPUT_PULLUP);

  initMPU6050();

  Serial.println(F("\n\nPress button to start tests..."));
  while (digitalRead(BTN_START) == HIGH) {
    delay(10);
  }
  delay(500);

  // Run all tests
  testLevel();
  waitForButton(F("\nPress button for Drift Test..."));

  testDrift();
  waitForButton(F("\nPress button for Noise Test..."));

  testNoise();
  waitForButton(F("\nPress button for Rotation Test..."));

  testRotationAccuracy();

  Serial.println(F("\n\n========================================"));
  Serial.println(F("   ALL TESTS COMPLETE!"));
  Serial.println(F("========================================"));
  Serial.println(F("Review results above to diagnose issues."));
  Serial.println(F("\nReset to run again."));
}

void loop() {
  // Tests run once in setup
}
