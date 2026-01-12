// ==================== TB6612FNG + Dual Encoder + MPU6050 Continuous Control ====================
// Unified PWM control loop that continuously tracks position and orientation
// Button on D8, Gyro on I2C (SDA=A4, SCL=A5)

#include <Arduino.h>
#include <Wire.h>

// ==================== Robot State Structure ====================
struct RobotState {
  float x;          // X position in mm
  float y;          // Y position in mm
  float heading;    // Heading in degrees (0 = initial direction)
};

struct Target {
  float x;          // Target X position in mm
  float y;          // Target Y position in mm
  float heading;    // Target heading in degrees
  bool active;      // Whether this target is active
  bool reverse;     // True for backward motion

  // Two-stage approach
  enum Stage { STAGE_POSITION, STAGE_HEADING };
  Stage stage;      // Current stage of approach
};

// Global state
RobotState currentState = {0, 0, 0};
Target currentTarget = {0, 0, 0, false, false};

// ==================== Move Types ====================
enum MoveType {
  MOVE_FORWARD,
  MOVE_BACKWARD,
  MOVE_TURN_LEFT,
  MOVE_TURN_RIGHT
};

struct Move {
  MoveType type;
  float value;
  const char* description;
};

// =================================================================================================
//                                        USER TUNABLES
// =================================================================================================

// ---------- Turn Calibration ----------
const float TURN_TARGET_BIAS_DEG = 0.08f;  // Calibrated offset (from turn_calibration.ino)
const float TURN_BIAS_MIN_DEG = 5.0f;      // Only apply bias to turns >= this

// ---------- Move Distance Presets ----------
const float FWD_SHORT = 250;    // '1'
const float FWD_MEDIUM = 500;   // '2'
const float FWD_LONG = 1000;    // '3'
const float FWD_XLONG = 1500;   // '4'

const float BWD_SHORT = 500;    // '5'
const float BWD_LONG = 1000;    // '6'

const float TURN_90 = 90;       // 'R' or 'L'
const float TURN_180 = 180;     // 'r' or 'l'

// ---------- Movement Sequence -------------------------------------------------------------------------------------------------------------------------------------------------------------------
// Characters: 1,2,3,4=Forward | 5,6=Backward | R,L=Turn90 | r,l=Turn180
const char* MOVE_SEQUENCE = "2R2R2R2R2L2L2L2L";

// ---------- Robot Geometry / Encoders ----------
const float COUNTS_PER_REV = 900.0;
const float WHEEL_DIAMETER_MM = 73.02;
const float WHEEL_BASE_MM = 172.3;

const int8_t DIR_A_SIGN = -1;  // Right motor's encoder sign
const int8_t DIR_B_SIGN = +1;  // Left motor's encoder sign

// ---------- Gyro Configuration ----------
const float GYRO_CALIBRATION_SAMPLES = 500;
const float GYRO_DRIFT_COMP = 0.0;

// ---------- Control Loop Parameters ----------
const float CONTROL_LOOP_HZ = 100.0f;  // 100 Hz control loop
const float CONTROL_DT = 1.0f / CONTROL_LOOP_HZ;

// Two-stage approach tolerances
// Stage 1: Navigate to position (loose heading tolerance)
const float STAGE1_POSITION_TOLERANCE_MM = 15.0f;  // Position target for stage 1
const float STAGE1_HEADING_TOLERANCE_DEG = 15.0f;  // Very loose heading tolerance in stage 1

// Stage 2: Fine-tune heading (tight heading tolerance)
const float STAGE2_POSITION_TOLERANCE_MM = 20.0f;  // Allow some drift while rotating
const float STAGE2_HEADING_TOLERANCE_DEG = 0.2f;   // Very precise heading (was 0.5°)

// Stability requirements
const float POSITION_STABILITY_TIME_MS = 300;  // Position must be stable for this long
const float POSITION_STABILITY_THRESHOLD_MM = 5.0f;  // Max position change during stability check

// Slow-down zones for gentle approach (increased for stability)
const float POSITION_SLOWDOWN_MM = 300.0f;  // Start slowing at 300mm from target
const float HEADING_SLOWDOWN_DEG = 40.0f;   // Start slowing at 40° from target

// ---------- PID Gains for Position Control ----------
const float POS_KP = 0.4f;   // Proportional gain (very gentle)
const float POS_KI = 0.05f;  // Integral gain (minimal)
const float POS_KD = 0.1f;   // Derivative gain (minimal)
const float POS_OUT_MIN = -255.0f;
const float POS_OUT_MAX = 255.0f;

// ---------- PID Gains for Heading Control ----------
const float HDG_KP = 2.0f;   // Proportional gain (very gentle to prevent oscillation)
const float HDG_KI = 0.1f;   // Integral gain (minimal)
const float HDG_KD = 0.2f;   // Derivative gain (minimal)
const float HDG_OUT_MIN = -120.0f;  // Reduced max turn rate
const float HDG_OUT_MAX = 120.0f;

// ---------- PWM Limits ----------
const int MIN_PWM = 100;
const int MAX_PWM = 200;  // Reduced max speed for better control

// ---------- Safety ----------
const unsigned long MOVE_TIMEOUT_MS = 10000UL;
const bool ENABLE_LOGGING = true;

// =================================================================================================
//                                 Derived constants
// =================================================================================================
const float MM_PER_COUNT = (PI * WHEEL_DIAMETER_MM) / COUNTS_PER_REV;

// ==================== SEQUENCE ====================
const int MAX_SEQUENCE = 100;
Move sequence[MAX_SEQUENCE];
int sequenceLength = 0;

// =================================================================================================
//                                      MPU6050 Gyro
// =================================================================================================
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

// -------------------- Phases --------------------
enum Phase {
  PHASE_IDLE,
  PHASE_EXECUTING,
  PHASE_DONE
};
Phase phase = PHASE_IDLE;

// -------------------- Current Move State --------------------
int currentMoveIndex = 0;
unsigned long moveStartMs = 0;
unsigned long sequenceStartMs = 0;

// -------------------- Motor Driver (TB6612FNG) --------------------
const uint8_t STBY = 9;
const uint8_t PWMA = 11;
const uint8_t AIN1 = 10;
const uint8_t AIN2 = 12;
const uint8_t PWMB = 5;
const uint8_t BIN1 = 7;
const uint8_t BIN2 = 6;

// -------------------- Hall Sensor Encoders --------------------
const uint8_t ENC_A1 = A3;
const uint8_t ENC_A2 = A2;
const uint8_t ENC_B1 = A1;
const uint8_t ENC_B2 = A0;

// -------------------- Control Button --------------------
const uint8_t BTN_START = 8;
const unsigned long DEBOUNCE_MS = 30;
unsigned long lastDebounceAt = 0;
bool lastStableBtn = HIGH;

// ==================== State ====================
volatile long encCountA = 0;
volatile long encCountB = 0;
long lastEncCountA = 0;
long lastEncCountB = 0;

int lastPwmA = 0, lastPwmB = 0;
volatile uint8_t prevA = 0;
volatile uint8_t prevB = 0;

// ==================== PID Controller ====================
struct PID {
  float kp, ki, kd;
  float i;
  float prevErr;
  float outMin, outMax;

  void init(float _kp, float _ki, float _kd, float _outMin, float _outMax) {
    kp = _kp; ki = _ki; kd = _kd;
    i = 0.0f; prevErr = 0.0f;
    outMin = _outMin; outMax = _outMax;
  }

  float step(float err, float dt) {
    if (dt < 0.0001f) dt = 0.0001f;

    i += err * dt;
    float ki_safe = (ki == 0.0f) ? 0.0001f : ki;
    float iMax = (outMax != 0.0f) ? (0.5f * outMax / ki_safe) : 1000.0f;
    i = constrain(i, -iMax, iMax);

    float d = (err - prevErr) / dt;
    prevErr = err;

    float u = kp * err + ki * i + kd * d;
    return constrain(u, outMin, outMax);
  }

  void reset() {
    i = 0.0f;
    prevErr = 0.0f;
  }
};

PID pidPosition;
PID pidHeading;

unsigned long lastControlMs = 0;

// ==================== Helper Functions ====================
void addMove(MoveType type, float value, const char* desc) {
  if (sequenceLength < MAX_SEQUENCE) {
    sequence[sequenceLength].type = type;
    sequence[sequenceLength].value = value;
    sequence[sequenceLength].description = desc;
    sequenceLength++;
  }
}

// ==================== MPU6050 Functions ====================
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

  // Wake up
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_PWR_MGMT_1);
  Wire.write(0x01);
  byte error = Wire.endTransmission();

  if (error != 0) {
    Serial.println(F("ERROR: MPU6050 not found!"));
    while (1);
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

  // Configure DLPF (94Hz bandwidth)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_CONFIG);
  Wire.write(0x02);
  Wire.endTransmission();

  // Enable all axes
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_PWR_MGMT_2);
  Wire.write(0x00);
  Wire.endTransmission();

  delay(100);

  Serial.println(F("Calibrating..."));
  calibrateGyro();

  lastGyroTime = micros();
  gyroReady = true;
  Serial.println(F("Gyro ready!"));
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

void calibrateGyro() {
  long sum = 0;
  int samples = GYRO_CALIBRATION_SAMPLES;

  for (int i = 0; i < samples; i++) {
    sum += readGyroZ();
    if (i % 100 == 0) Serial.print(F("."));
    delay(5);
  }
  Serial.println();

  gyroZBias = (float)sum / samples;
}

// Update robot state from sensors
void updateState() {
  if (!gyroReady) return;

  // Update heading from gyro
  unsigned long now = micros();
  float dt = (now - lastGyroTime) / 1000000.0f;

  if (dt > 0.0001f && dt < 0.5f) {
    int16_t raw = readGyroZ();
    float rate = ((float)raw - gyroZBias) / 131.0f;
    rate = -rate;  // Reverse direction
    rate -= GYRO_DRIFT_COMP;

    currentState.heading += rate * dt;
    lastGyroTime = now;
  }

  // Update position from encoders
  long countA, countB;
  noInterrupts();
  countA = encCountA;
  countB = encCountB;
  interrupts();

  // Calculate distance traveled since last update
  long deltaA = countA - lastEncCountA;
  long deltaB = countB - lastEncCountB;

  float distA = (float)(DIR_A_SIGN * deltaA) * MM_PER_COUNT;
  float distB = (float)(DIR_B_SIGN * deltaB) * MM_PER_COUNT;
  float avgDist = 0.5f * (distA + distB);

  // Update X, Y position based on heading
  float headingRad = currentState.heading * DEG_TO_RAD;
  currentState.x += avgDist * cos(headingRad);
  currentState.y += avgDist * sin(headingRad);

  lastEncCountA = countA;
  lastEncCountB = countB;
}

// ==================== Motor Control ====================
static inline void setMotorA(int pwm) {
  pwm = constrain(pwm, -255, 255);
  lastPwmA = pwm;

  if (pwm >= 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
  }
  analogWrite(PWMA, abs(pwm));
}

static inline void setMotorB(int pwm) {
  pwm = constrain(pwm, -255, 255);
  lastPwmB = pwm;

  if (pwm >= 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
  }
  analogWrite(PWMB, abs(pwm));
}

static inline void motors_brake() {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMA, 255);
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMB, 255);
  lastPwmA = lastPwmB = 0;
}

static inline void softStop(uint16_t ms) {
  const int steps = 20;
  const int delayPer = max(1, (int)(ms / steps));
  int startA = lastPwmA, startB = lastPwmB;

  for (int i = steps; i >= 0; --i) {
    int pA = (long)startA * i / steps;
    int pB = (long)startB * i / steps;
    setMotorA(pA);
    setMotorB(pB);

    unsigned long stepStart = millis();
    while (millis() - stepStart < delayPer) {
      updateState();
      delay(1);
    }
  }
  motors_brake();
}

static inline int applyPwmFloor(int pwm) {
  if (pwm > 0 && pwm < MIN_PWM) return MIN_PWM;
  if (pwm < 0 && -pwm < MIN_PWM) return -MIN_PWM;
  return pwm;
}

// ==================== Quadrature Decoding ====================
inline int8_t quadStep(uint8_t prev, uint8_t curr) {
  static const int8_t table[16] = {
    0, +1, -1, 0,
    -1, 0, 0, +1,
    +1, 0, 0, -1,
    0, -1, +1, 0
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

// ==================== Control Loop ====================
void controlLoop() {
  unsigned long now = millis();
  float dt = (now - lastControlMs) / 1000.0f;

  if (dt < CONTROL_DT * 0.9f) return;  // Not time for next update yet
  lastControlMs = now;

  // Update robot state from sensors
  updateState();

  if (!currentTarget.active) {
    motors_brake();
    return;
  }

  // Calculate position errors
  float dx = currentTarget.x - currentState.x;
  float dy = currentTarget.y - currentState.y;
  float distError = sqrt(dx*dx + dy*dy);

  // Calculate heading error to final target orientation
  float finalHeadingError = currentTarget.heading - currentState.heading;

  // Normalize heading error to [-180, 180]
  while (finalHeadingError > 180.0f) finalHeadingError -= 360.0f;
  while (finalHeadingError < -180.0f) finalHeadingError += 360.0f;

  // ========== TWO-STAGE APPROACH ==========

  // Track position stability for stage transition
  static unsigned long positionStableStart = 0;
  static float lastStableX = 0, lastStableY = 0;

  if (currentTarget.stage == Target::STAGE_POSITION) {
    // Check if position reached and stable
    bool positionReached = (distError < STAGE1_POSITION_TOLERANCE_MM);

    if (positionReached) {
      // Check stability
      float positionDrift = sqrt(pow(currentState.x - lastStableX, 2) +
                                 pow(currentState.y - lastStableY, 2));

      if (positionDrift < POSITION_STABILITY_THRESHOLD_MM) {
        if (positionStableStart == 0) {
          positionStableStart = now;
          lastStableX = currentState.x;
          lastStableY = currentState.y;
        } else if (now - positionStableStart >= POSITION_STABILITY_TIME_MS) {
          // Transition to Stage 2
          currentTarget.stage = Target::STAGE_HEADING;
          positionStableStart = 0;
          pidHeading.reset();  // Reset PID for clean heading control

          if (ENABLE_LOGGING) {
            Serial.println(F(">>> STAGE 2: Fine-tuning heading <<<"));
          }
        }
      } else {
        positionStableStart = 0;
        lastStableX = currentState.x;
        lastStableY = currentState.y;
      }
    } else {
      positionStableStart = 0;
    }
  }

  int basePWM = 0;
  int turnPWM = 0;

  if (currentTarget.stage == Target::STAGE_POSITION) {
    // ========== STAGE 1: GET TO POSITION ==========

    bool positionReached = (distError < STAGE1_POSITION_TOLERANCE_MM);

    if (positionReached) {
      // At position, waiting for stability
      basePWM = 0;
      turnPWM = 0;
    } else {
      // Navigate to position with loose heading tolerance
      float desiredHeading, headingError;

      if (currentTarget.reverse) {
        // Backward motion
        desiredHeading = currentTarget.heading;
        headingError = desiredHeading - currentState.heading;

        while (headingError > 180.0f) headingError -= 360.0f;
        while (headingError < -180.0f) headingError += 360.0f;

        float forwardCmd = pidPosition.step(distError, dt);
        basePWM = -(int)constrain(forwardCmd, -MAX_PWM, MAX_PWM);

        float turnCmd = pidHeading.step(headingError, dt);
        turnPWM = (int)constrain(turnCmd, HDG_OUT_MIN, HDG_OUT_MAX);

      } else {
        // Forward motion - point toward target
        desiredHeading = atan2(dy, dx) * RAD_TO_DEG;
        headingError = desiredHeading - currentState.heading;

        while (headingError > 180.0f) headingError -= 360.0f;
        while (headingError < -180.0f) headingError += 360.0f;

        float forwardCmd = pidPosition.step(distError, dt);
        basePWM = (int)constrain(forwardCmd, -MAX_PWM, MAX_PWM);

        float turnCmd = pidHeading.step(headingError, dt);
        turnPWM = (int)constrain(turnCmd, HDG_OUT_MIN, HDG_OUT_MAX);
      }
    }

  } else {
    // ========== STAGE 2: FIX HEADING ==========
    // Position stable, now precisely adjust heading

    // Check heading stability before declaring success
    static unsigned long headingStableStart = 0;
    static float lastStableHeading = 0;

    bool headingReached = (abs(finalHeadingError) < STAGE2_HEADING_TOLERANCE_DEG);

    if (headingReached) {
      // Check heading stability
      float headingDrift = abs(currentState.heading - lastStableHeading);

      if (headingDrift < 0.1f) {  // Heading must be stable within 0.1°
        if (headingStableStart == 0) {
          headingStableStart = now;
          lastStableHeading = currentState.heading;
        } else if (now - headingStableStart >= 200) {  // Stable for 200ms
          // Target fully reached!
          motors_brake();
          currentTarget.active = false;
          headingStableStart = 0;  // Reset for next move

          if (ENABLE_LOGGING) {
            Serial.print(F(">>> TARGET REACHED | Pos: ("));
            Serial.print(currentState.x, 1);
            Serial.print(F(", "));
            Serial.print(currentState.y, 1);
            Serial.print(F(") Hdg: "));
            Serial.print(currentState.heading, 2);
            Serial.println(F("° <<<"));
          }
          return;
        }
      } else {
        // Heading drifted - reset stability timer
        headingStableStart = 0;
        lastStableHeading = currentState.heading;
      }

      // Within tolerance but waiting for stability - hold still
      basePWM = 0;
      turnPWM = 0;

    } else {
      headingStableStart = 0;  // Not at target yet

      // Pure rotation - NO forward movement
      basePWM = 0;

      float turnCmd = pidHeading.step(finalHeadingError, dt);
      turnPWM = (int)constrain(turnCmd, HDG_OUT_MIN, HDG_OUT_MAX);
    }
  }

  // Apply slow-down zones for gentle approach
  float speedScale = 1.0f;

  if (currentTarget.stage == Target::STAGE_POSITION) {
    // Stage 1: Slow down as approaching position
    if (distError < POSITION_SLOWDOWN_MM) {
      float posScale = distError / POSITION_SLOWDOWN_MM;
      posScale = constrain(posScale, 0.3f, 1.0f);
      speedScale = min(speedScale, posScale);
    }
  } else {
    // Stage 2: Slow down rotation as approaching final heading
    if (abs(finalHeadingError) < HEADING_SLOWDOWN_DEG) {
      float hdgScale = abs(finalHeadingError) / HEADING_SLOWDOWN_DEG;
      hdgScale = constrain(hdgScale, 0.3f, 1.0f);
      speedScale = min(speedScale, hdgScale);
    }
  }

  // Apply speed scaling
  basePWM = (int)(basePWM * speedScale);
  turnPWM = (int)(turnPWM * speedScale);

  // Convert to differential drive
  int pwmA = basePWM + turnPWM;
  int pwmB = basePWM - turnPWM;

  // Apply limits and floor
  pwmA = constrain(pwmA, -MAX_PWM, MAX_PWM);
  pwmB = constrain(pwmB, -MAX_PWM, MAX_PWM);

  // Only apply floor if we're actually trying to move
  if (basePWM != 0 || turnPWM != 0) {
    pwmA = applyPwmFloor(pwmA);
    pwmB = applyPwmFloor(pwmB);
  }

  // Stall detection: check if we're making progress
  static unsigned long lastStallCheckMs = 0;
  static float lastDistError = 999999.0f;
  static float lastHeadingError = 999.0f;

  if (now - lastStallCheckMs >= 500) {  // Check every 500ms
    // Check if errors haven't decreased significantly
    float distProgress = abs(lastDistError - distError);
    float headingProgress = abs(lastHeadingError - abs(finalHeadingError));

    bool stalled = false;

    if (currentTarget.stage == Target::STAGE_POSITION) {
      // Stage 1: Check position progress
      if (distError > 50.0f && distProgress < 5.0f) {
        // Not making distance progress and still far from target
        stalled = true;
      }
    } else {
      // Stage 2: Check heading progress
      if (abs(finalHeadingError) > 5.0f && headingProgress < 1.0f) {
        // Not making heading progress and still far from target
        stalled = true;
      }
    }

    if (stalled) {
      Serial.print(F(">>> STALL: Stage="));
      Serial.print(currentTarget.stage == Target::STAGE_POSITION ? 1 : 2);
      Serial.print(F(" dErr="));
      Serial.print(distError, 1);
      Serial.print(F(" dProg="));
      Serial.print(distProgress, 1);
      Serial.print(F(" hErr="));
      Serial.print(finalHeadingError, 1);
      Serial.print(F(" hProg="));
      Serial.print(headingProgress, 1);
      Serial.println(F(" <<<"));
      motors_brake();
      currentTarget.active = false;
      return;
    }

    lastStallCheckMs = now;
    lastDistError = distError;
    lastHeadingError = abs(finalHeadingError);
  }

  setMotorA(pwmA);
  setMotorB(pwmB);

  // Periodic logging
  static unsigned long lastLogMs = 0;
  if (ENABLE_LOGGING && (now - lastLogMs >= 500)) {
    Serial.print(currentTarget.stage == Target::STAGE_POSITION ? F("STAGE1") : F("STAGE2"));
    Serial.print(F(" | Pos: ("));
    Serial.print(currentState.x, 1);
    Serial.print(F(", "));
    Serial.print(currentState.y, 1);
    Serial.print(F(") -> ("));
    Serial.print(currentTarget.x, 1);
    Serial.print(F(", "));
    Serial.print(currentTarget.y, 1);
    Serial.print(F(") | Hdg: "));
    Serial.print(currentState.heading, 1);
    Serial.print(F("° -> "));
    Serial.print(currentTarget.heading, 1);
    Serial.print(F("° | dErr: "));
    Serial.print(distError, 1);
    Serial.print(F("mm hErr: "));
    Serial.print(finalHeadingError, 1);
    Serial.print(F("° | PWM: "));
    Serial.print(lastPwmA);
    Serial.print(F(","));
    Serial.print(lastPwmB);

    // Show encoder counts for debugging
    long countA, countB;
    noInterrupts();
    countA = encCountA;
    countB = encCountB;
    interrupts();
    Serial.print(F(" | Enc: "));
    Serial.print(countA);
    Serial.print(F(","));
    Serial.println(countB);

    lastLogMs = now;
  }
}

// ==================== Sequence Management ====================
void setNextTarget() {
  if (currentMoveIndex >= sequenceLength) {
    currentTarget.active = false;
    phase = PHASE_IDLE;

    unsigned long totalTime = millis() - sequenceStartMs;
    Serial.println(F("\n==== SEQUENCE COMPLETE ===="));
    Serial.print(F("Total time: "));
    Serial.print(totalTime / 1000.0f, 1);
    Serial.println(F(" seconds"));
    Serial.print(F("Final position: ("));
    Serial.print(currentState.x, 1);
    Serial.print(F(", "));
    Serial.print(currentState.y, 1);
    Serial.print(F(") Heading: "));
    Serial.print(currentState.heading, 1);
    Serial.println(F("°"));

    // Check if returned to start
    float distFromStart = sqrt(currentState.x*currentState.x + currentState.y*currentState.y);
    if (distFromStart < 50.0f && abs(currentState.heading) < 10.0f) {
      Serial.println(F("*** Near start position! ***"));
    }
    Serial.println(F("==========================="));
    Serial.println(F("Press button to run again"));
    return;
  }

  Move* move = &sequence[currentMoveIndex];

  Serial.print(F("\n>>> Move "));
  Serial.print(currentMoveIndex + 1);
  Serial.print(F("/"));
  Serial.print(sequenceLength);
  Serial.print(F(": "));
  Serial.println(move->description);

  // Calculate new target based on move type
  float moveValue = fabs(move->value);

  switch (move->type) {
    case MOVE_FORWARD: {
      // Move forward by distance
      float headingRad = currentState.heading * DEG_TO_RAD;
      currentTarget.x = currentState.x + moveValue * cos(headingRad);
      currentTarget.y = currentState.y + moveValue * sin(headingRad);
      currentTarget.heading = currentState.heading;  // Keep heading
      currentTarget.reverse = false;
      break;
    }

    case MOVE_BACKWARD: {
      // Move backward by distance
      float headingRad = currentState.heading * DEG_TO_RAD;
      currentTarget.x = currentState.x - moveValue * cos(headingRad);
      currentTarget.y = currentState.y - moveValue * sin(headingRad);
      currentTarget.heading = currentState.heading;  // Keep heading
      currentTarget.reverse = true;  // Drive in reverse
      break;
    }

    case MOVE_TURN_LEFT:
      // Turn in place (left = negative)
      currentTarget.x = currentState.x;
      currentTarget.y = currentState.y;
      currentTarget.heading = currentState.heading - moveValue;
      // Apply calibration bias for turns
      if (moveValue >= TURN_BIAS_MIN_DEG) {
        currentTarget.heading -= TURN_TARGET_BIAS_DEG;
      }
      currentTarget.reverse = false;
      break;

    case MOVE_TURN_RIGHT:
      // Turn in place (right = positive)
      currentTarget.x = currentState.x;
      currentTarget.y = currentState.y;
      currentTarget.heading = currentState.heading + moveValue;
      // Apply calibration bias for turns
      if (moveValue >= TURN_BIAS_MIN_DEG) {
        currentTarget.heading += TURN_TARGET_BIAS_DEG;
      }
      currentTarget.reverse = false;
      break;
  }

  currentTarget.active = true;
  currentTarget.stage = Target::STAGE_POSITION;  // Always start in Stage 1
  moveStartMs = millis();

  // Reset PIDs for new move
  pidPosition.reset();
  pidHeading.reset();

  if (ENABLE_LOGGING) {
    Serial.print(F("Target set: Pos ("));
    Serial.print(currentTarget.x, 1);
    Serial.print(F(", "));
    Serial.print(currentTarget.y, 1);
    Serial.print(F(") Hdg: "));
    Serial.print(currentTarget.heading, 1);
    Serial.println(F("°"));
  }
}

// ==================== Button Reading ====================
static bool readButtonPressedEdge() {
  bool raw = digitalRead(BTN_START);
  unsigned long now = millis();

  if (raw != lastStableBtn && (now - lastDebounceAt) >= DEBOUNCE_MS) {
    lastStableBtn = raw;
    lastDebounceAt = now;
    if (raw == LOW) return true;
  }
  return false;
}

// ==================== Move String Parser ====================
void parseMoveString(const char* moves) {
  for (int i = 0; moves[i] != '\0'; i++) {
    char c = moves[i];

    switch (c) {
      case '1': addMove(MOVE_FORWARD, FWD_SHORT, "Fwd short"); break;
      case '2': addMove(MOVE_FORWARD, FWD_MEDIUM, "Fwd med"); break;
      case '3': addMove(MOVE_FORWARD, FWD_LONG, "Fwd long"); break;
      case '4': addMove(MOVE_FORWARD, FWD_XLONG, "Fwd xlong"); break;
      case '5': addMove(MOVE_BACKWARD, BWD_SHORT, "Bwd short"); break;
      case '6': addMove(MOVE_BACKWARD, BWD_LONG, "Bwd long"); break;
      case 'R': addMove(MOVE_TURN_RIGHT, TURN_90, "Right 90"); break;
      case 'r': addMove(MOVE_TURN_RIGHT, TURN_180, "Right 180"); break;
      case 'L': addMove(MOVE_TURN_LEFT, TURN_90, "Left 90"); break;
      case 'l': addMove(MOVE_TURN_LEFT, TURN_180, "Left 180"); break;
      case ' ':
      case '\n':
      case '\r':
        break;
      default:
        Serial.print(F("Unknown move: "));
        Serial.println(c);
        break;
    }
  }
}

void displaySequence() {
  Serial.println(F("\nSequence:"));
  for (int i = 0; i < sequenceLength; i++) {
    Serial.print(F("  "));
    Serial.print(i + 1);
    Serial.print(F(". "));
    Serial.println(sequence[i].description);
  }
  Serial.println();
}

// ==================== Setup ====================
void setup() {
  Serial.begin(115200);
  Serial.println(F("=== Robot Continuous Control ==="));

  // Initialize Gyro
  initGyro();

  // Load sequence
  parseMoveString(MOVE_SEQUENCE);
  displaySequence();

  // Motor driver
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  // Encoders
  pinMode(ENC_A1, INPUT_PULLUP);
  pinMode(ENC_A2, INPUT_PULLUP);
  pinMode(ENC_B1, INPUT_PULLUP);
  pinMode(ENC_B2, INPUT_PULLUP);

  // Enable Pin Change Interrupts for PORTC (A0-A3)
  PCICR |= (1 << PCIE1);
  PCMSK1 |= (1 << PCINT11) | (1 << PCINT10) | (1 << PCINT9) | (1 << PCINT8);

  uint8_t pinc = PINC;
  prevA = (((pinc >> 3) & 1) << 1) | ((pinc >> 2) & 1);
  prevB = (((pinc >> 1) & 1) << 1) | ((pinc >> 0) & 1);

  // Button
  pinMode(BTN_START, INPUT_PULLUP);

  // Initialize encoders
  noInterrupts();
  encCountA = 0;
  encCountB = 0;
  interrupts();
  lastEncCountA = 0;
  lastEncCountB = 0;

  // Initialize PIDs
  pidPosition.init(POS_KP, POS_KI, POS_KD, POS_OUT_MIN, POS_OUT_MAX);
  pidHeading.init(HDG_KP, HDG_KI, HDG_KD, HDG_OUT_MIN, HDG_OUT_MAX);

  motors_brake();
  lastControlMs = millis();

  Serial.print(F("\nMoves: "));
  Serial.println(sequenceLength);
  Serial.println(F("Press button to start"));
}

// ==================== Main Loop ====================
void loop() {
  // Always update state
  updateState();

  // Wait for button press to start
  if (phase == PHASE_IDLE) {
    if (readButtonPressedEdge()) {
      Serial.println(F("\n>>> START <<<"));

      // Reset state
      currentState.x = 0;
      currentState.y = 0;
      currentState.heading = 0;

      noInterrupts();
      encCountA = 0;
      encCountB = 0;
      interrupts();
      lastEncCountA = 0;
      lastEncCountB = 0;

      currentMoveIndex = 0;
      sequenceStartMs = millis();
      phase = PHASE_EXECUTING;

      setNextTarget();
    }
    delay(5);
    return;
  }

  // Execute control loop
  if (phase == PHASE_EXECUTING) {
    // Timeout check
    if ((millis() - moveStartMs) > MOVE_TIMEOUT_MS) {
      Serial.println(F("!!! TIMEOUT !!!"));
      currentTarget.active = false;
    }

    // Run control loop
    controlLoop();

    // Check if current target reached
    if (!currentTarget.active) {
      // Settling period: let oscillations die down and ensure accurate final position
      unsigned long settleStart = millis();
      while (millis() - settleStart < 300) {  // 300ms settle time for accuracy
        updateState();
        delay(10);
      }

      currentMoveIndex++;
      setNextTarget();
    }
  }
}
