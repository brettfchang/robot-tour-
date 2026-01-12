// ==================== Waypoint-Based Navigation System ====================
// Converts all moves into position/heading waypoints
// Clean separation: Go to position → Rotate to heading
// Button on D8, Gyro on I2C (SDA=A4, SCL=A5)

#include <Arduino.h>
#include <Wire.h>

// ==================== Waypoint Structure ====================
struct Waypoint {
  float x;              // Target X position (mm)
  float y;              // Target Y position (mm)
  float heading;        // Target heading (degrees)
  bool isRotation;      // True if pure rotation, false if translation
  const char* description;
};

struct RobotState {
  float x;
  float y;
  float heading;
};

// =================================================================================================
//                                        USER TUNABLES
// =================================================================================================

// ---------- Move Sequence ----------
// Characters: 1,2,3,4=Forward | 5,6=Backward | R,L=Turn90 | r,l=Turn180
const char* MOVE_SEQUENCE = "2R2R2R2R";

// ---------- Move Distance Presets ----------
const float FWD_SHORT = 250;
const float FWD_MEDIUM = 500;
const float FWD_LONG = 1000;
const float FWD_XLONG = 1500;
const float BWD_SHORT = 500;
const float BWD_LONG = 1000;
const float TURN_90 = 90;
const float TURN_180 = 180;

// ---------- Robot Geometry ----------
const float COUNTS_PER_REV = 900.0;
const float WHEEL_DIAMETER_MM = 73.02;
const float WHEEL_BASE_MM = 172.3;
const int8_t DIR_A_SIGN = -1;
const int8_t DIR_B_SIGN = +1;

// ---------- Gyro Configuration ----------
const float GYRO_CALIBRATION_SAMPLES = 500;
const float GYRO_DRIFT_COMP = 0.0;

// ---------- Control Parameters ----------
const float CONTROL_LOOP_HZ = 100.0f;
const float CONTROL_DT = 1.0f / CONTROL_LOOP_HZ;

// Tolerances
const float POSITION_TOLERANCE_MM = 15.0f;
const float ROTATION_TOLERANCE_DEG = 3.0f;   // Loose - fine-tune during straights
const float HEADING_STABILITY_DEG = 0.5f;
const float HEADING_STABILITY_TIME_MS = 20;  // Minimal check

// Slow-down zones
const float POSITION_SLOWDOWN_MM = 250.0f;
const float HEADING_SLOWDOWN_DEG = 30.0f;

// Motion blending
const float HEADING_CORRECTION_FADE_MM = 200.0f;  // Start reducing heading correction
const float TURN_BLEND_START_MM = 100.0f;         // Start blending into next turn
const float TURN_BLEND_STRENGTH = 0.6f;           // How aggressively to anticipate turns

// Smooth curved corners using circular arcs (racing line)
const float CORNER_ARC_RADIUS = 120.0f;           // Radius of turn (larger = gentler)
const float CORNER_LOOKAHEAD_ANGLE = 15.0f;       // Degrees ahead on arc to target
const float CORNER_ENTRY_THRESHOLD = 180.0f;      // Start arc mode when this close
const float CORNER_EXIT_THRESHOLD = 30.0f;        // Exit arc mode when this close to exit

// PID Gains - Translation (position control)
const float TRANS_KP = 0.35f;
const float TRANS_KI = 0.04f;
const float TRANS_KD = 0.08f;
const float TRANS_OUT_MIN = -255.0f;
const float TRANS_OUT_MAX = 255.0f;

// PID Gains - Translation heading correction (active for loose rotation exits)
const float TRANS_HDG_KP = 2.5f;
const float TRANS_HDG_KI = 0.15f;
const float TRANS_HDG_KD = 0.25f;
const float TRANS_HDG_OUT_MIN = -100.0f;
const float TRANS_HDG_OUT_MAX = 100.0f;

// PID Gains - Rotation (heading control)
const float ROT_KP = 1.8f;
const float ROT_KI = 0.08f;
const float ROT_KD = 0.15f;
const float ROT_OUT_MIN = -100.0f;
const float ROT_OUT_MAX = 100.0f;

// PWM Limits
const int MIN_PWM = 100;
const int MAX_PWM = 180;

// =================================================================================================
//                                 Derived constants
// =================================================================================================
const float MM_PER_COUNT = (PI * WHEEL_DIAMETER_MM) / COUNTS_PER_REV;

// ==================== Global State ====================
const int MAX_WAYPOINTS = 50;
Waypoint waypoints[MAX_WAYPOINTS];
int waypointCount = 0;
int currentWaypointIndex = 0;

RobotState currentState = {0, 0, 0};
bool waypointActive = false;

// Corner arc following state
bool followingArc = false;
float arcCenterX, arcCenterY;
float arcStartAngle, arcSweepAngle;  // Start angle and total sweep
float arcEntryHeading, arcExitHeading;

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

// Motor Driver
const uint8_t STBY = 9;
const uint8_t PWMA = 11, AIN1 = 10, AIN2 = 12;
const uint8_t PWMB = 5, BIN1 = 7, BIN2 = 6;

// Encoders
const uint8_t ENC_A1 = A3, ENC_A2 = A2;
const uint8_t ENC_B1 = A1, ENC_B2 = A0;

volatile long encCountA = 0, encCountB = 0;
long lastEncCountA = 0, lastEncCountB = 0;
volatile uint8_t prevA = 0, prevB = 0;
int lastPwmA = 0, lastPwmB = 0;

// Button
const uint8_t BTN_START = 8;
const unsigned long DEBOUNCE_MS = 30;
unsigned long lastDebounceAt = 0;
bool lastStableBtn = HIGH;

// PID Controllers
struct PID {
  float kp, ki, kd;
  float i, prevErr;
  float outMin, outMax;

  void init(float _kp, float _ki, float _kd, float _outMin, float _outMax) {
    kp = _kp; ki = _ki; kd = _kd;
    i = 0.0f; prevErr = 0.0f;
    outMin = _outMin; outMax = _outMax;
  }

  float step(float err, float dt) {
    if (dt < 0.0001f) dt = 0.0001f;
    i += err * dt;
    float iMax = (outMax != 0.0f) ? (0.5f * outMax / ki) : 1000.0f;
    i = constrain(i, -iMax, iMax);
    float d = (err - prevErr) / dt;
    prevErr = err;
    return constrain(kp * err + ki * i + kd * d, outMin, outMax);
  }

  void reset() { i = 0.0f; prevErr = 0.0f; }
};

PID pidTranslation, pidTransHeading, pidRotation;
unsigned long lastControlMs = 0;
unsigned long waypointStartMs = 0;
unsigned long sequenceStartMs = 0;

enum Phase { PHASE_IDLE, PHASE_EXECUTING, PHASE_DONE };
Phase phase = PHASE_IDLE;

// =================================================================================================
//                                      MPU6050 Functions
// =================================================================================================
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

  Serial.println(F("Calibrating..."));
  long sum = 0;
  for (int i = 0; i < GYRO_CALIBRATION_SAMPLES; i++) {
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
  gyroZBias = (float)sum / GYRO_CALIBRATION_SAMPLES;

  lastGyroTime = micros();
  gyroReady = true;
  Serial.println(F("Gyro ready!"));
}

void updateState() {
  if (!gyroReady) return;

  // Update heading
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
      rate -= GYRO_DRIFT_COMP;
      currentState.heading += rate * dt;

      // Normalize heading to 0-360 range
      while (currentState.heading >= 360.0f) currentState.heading -= 360.0f;
      while (currentState.heading < 0.0f) currentState.heading += 360.0f;
    }
    lastGyroTime = now;
  }

  // Update position from encoders
  long countA, countB;
  noInterrupts();
  countA = encCountA;
  countB = encCountB;
  interrupts();

  long deltaA = countA - lastEncCountA;
  long deltaB = countB - lastEncCountB;

  float distA = (float)(DIR_A_SIGN * deltaA) * MM_PER_COUNT;
  float distB = (float)(DIR_B_SIGN * deltaB) * MM_PER_COUNT;
  float avgDist = 0.5f * (distA + distB);

  float headingRad = currentState.heading * DEG_TO_RAD;
  currentState.x += avgDist * cos(headingRad);
  currentState.y += avgDist * sin(headingRad);

  lastEncCountA = countA;
  lastEncCountB = countB;
}

// =================================================================================================
//                                      Motor Control
// =================================================================================================
void setMotorA(int pwm) {
  pwm = constrain(pwm, -255, 255);
  lastPwmA = pwm;
  digitalWrite(AIN1, pwm >= 0 ? HIGH : LOW);
  digitalWrite(AIN2, pwm >= 0 ? LOW : HIGH);
  analogWrite(PWMA, abs(pwm));
}

void setMotorB(int pwm) {
  pwm = constrain(pwm, -255, 255);
  lastPwmB = pwm;
  digitalWrite(BIN1, pwm >= 0 ? HIGH : LOW);
  digitalWrite(BIN2, pwm >= 0 ? LOW : HIGH);
  analogWrite(PWMB, abs(pwm));
}

void motors_brake() {
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH); analogWrite(PWMA, 255);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, HIGH); analogWrite(PWMB, 255);
  lastPwmA = lastPwmB = 0;
}

int applyPwmFloor(int pwm) {
  if (pwm > 0 && pwm < MIN_PWM) return MIN_PWM;
  if (pwm < 0 && -pwm < MIN_PWM) return -MIN_PWM;
  return pwm;
}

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

// =================================================================================================
//                                   Waypoint Generation
// =================================================================================================
void addWaypoint(float x, float y, float heading, bool isRotation, const char* desc) {
  if (waypointCount < MAX_WAYPOINTS) {
    waypoints[waypointCount].x = x;
    waypoints[waypointCount].y = y;
    waypoints[waypointCount].heading = heading;
    waypoints[waypointCount].isRotation = isRotation;
    waypoints[waypointCount].description = desc;
    waypointCount++;
  }
}

void generateWaypoints(const char* moveSequence) {
  float x = 0, y = 0;
  float heading = 0;  // Perfect mathematical heading for all calculations

  for (int i = 0; moveSequence[i] != '\0'; i++) {
    char c = moveSequence[i];
    float distance = 0;
    float turnAngle = 0;

    switch (c) {
      case '1': distance = FWD_SHORT; break;
      case '2': distance = FWD_MEDIUM; break;
      case '3': distance = FWD_LONG; break;
      case '4': distance = FWD_XLONG; break;
      case '5': distance = -BWD_SHORT; break;
      case '6': distance = -BWD_LONG; break;
      case 'R': turnAngle = TURN_90; break;
      case 'r': turnAngle = TURN_180; break;
      case 'L': turnAngle = -TURN_90; break;
      case 'l': turnAngle = -TURN_180; break;
      case ' ': case '\n': case '\r': continue;
      default: continue;
    }

    if (distance != 0) {
      // Translation waypoint - use perfect heading for position calculation
      float headingRad = heading * DEG_TO_RAD;
      float newX = x + distance * cos(headingRad);
      float newY = y + distance * sin(headingRad);

      // Round to avoid floating point drift
      newX = round(newX);
      newY = round(newY);

      addWaypoint(newX, newY, heading, false, distance > 0 ? "Move fwd" : "Move bwd");
      x = newX;
      y = newY;
    }

    if (turnAngle != 0) {
      // Update heading with perfect angles
      heading += turnAngle;

      // Rotation waypoint with pure mathematical target
      addWaypoint(x, y, heading, true, turnAngle > 0 ? "Turn right" : "Turn left");
    }
  }

  Serial.print(F("Generated "));
  Serial.print(waypointCount);
  Serial.println(F(" waypoints"));
}

void displayWaypoints() {
  Serial.println(F("\nWaypoints:"));
  for (int i = 0; i < waypointCount; i++) {
    Serial.print(F("  "));
    Serial.print(i + 1);
    Serial.print(F(". "));
    Serial.print(waypoints[i].description);
    Serial.print(F(" -> ("));
    Serial.print(waypoints[i].x, 0);
    Serial.print(F(", "));
    Serial.print(waypoints[i].y, 0);
    Serial.print(F(") @ "));
    Serial.print(waypoints[i].heading, 1);
    Serial.print(F("° ["));
    Serial.print(waypoints[i].isRotation ? F("ROT") : F("TRANS"));
    Serial.println(F("]"));
  }
  Serial.println();
}

// =================================================================================================
//                                      Navigation Control
// =================================================================================================
void controlLoop() {
  unsigned long now = millis();
  float dt = (now - lastControlMs) / 1000.0f;
  if (dt < CONTROL_DT * 0.9f) return;
  lastControlMs = now;

  updateState();

  if (!waypointActive) {
    motors_brake();
    return;
  }

  Waypoint* wp = &waypoints[currentWaypointIndex];

  float dx = wp->x - currentState.x;
  float dy = wp->y - currentState.y;
  float distError = sqrt(dx * dx + dy * dy);

  float headingError = wp->heading - currentState.heading;
  while (headingError > 180.0f) headingError -= 360.0f;
  while (headingError < -180.0f) headingError += 360.0f;

  int basePWM = 0, turnPWM = 0;

  if (wp->isRotation) {
    // ===== ROTATION MODE =====
    // Use loose tolerance - heading will be fine-tuned during translation
    static unsigned long headingStableStart = 0;
    static float lastStableHeading = 0;

    if (abs(headingError) < ROTATION_TOLERANCE_DEG) {
      float headingDrift = abs(currentState.heading - lastStableHeading);

      if (headingDrift < HEADING_STABILITY_DEG) {
        if (headingStableStart == 0) {
          headingStableStart = now;
          lastStableHeading = currentState.heading;
        } else if (now - headingStableStart >= HEADING_STABILITY_TIME_MS) {
          // Waypoint reached! No brake - flow into next waypoint
          waypointActive = false;
          headingStableStart = 0;

          Serial.print(F(">>> WP"));
          Serial.print(currentWaypointIndex + 1);
          Serial.print(F(" REACHED | Hdg: "));
          Serial.print(currentState.heading, 2);
          Serial.print(F("° (tgt: "));
          Serial.print(wp->heading, 1);
          Serial.println(F("°) <<<"));
          return;
        }
      } else {
        headingStableStart = 0;
        lastStableHeading = currentState.heading;
      }

      basePWM = 0;
      turnPWM = 0;
    } else {
      headingStableStart = 0;
      basePWM = 0;
      float rotCmd = pidRotation.step(headingError, dt);
      turnPWM = (int)constrain(rotCmd, ROT_OUT_MIN, ROT_OUT_MAX);

      // Slow-down zone
      if (abs(headingError) < HEADING_SLOWDOWN_DEG) {
        float scale = abs(headingError) / HEADING_SLOWDOWN_DEG;
        scale = constrain(scale, 0.25f, 1.0f);
        turnPWM = (int)(turnPWM * scale);
      }
    }

  } else {
    // ===== TRANSLATION MODE =====
    // Check for corner sequence: TRANS → ROT → TRANS
    bool isCornerApproach = false;
    Waypoint* cornerWP = nullptr;
    Waypoint* exitWP = nullptr;

    if (currentWaypointIndex + 2 < waypointCount) {
      cornerWP = &waypoints[currentWaypointIndex + 1];
      exitWP = &waypoints[currentWaypointIndex + 2];
      if (cornerWP->isRotation && !exitWP->isRotation) {
        isCornerApproach = true;
      }
    }

    // Initialize arc following when approaching corner
    if (isCornerApproach && !followingArc && distError < CORNER_ENTRY_THRESHOLD) {
      followingArc = true;

      arcEntryHeading = wp->heading;
      arcExitHeading = cornerWP->heading;
      float turnAngle = arcExitHeading - arcEntryHeading;
      while (turnAngle > 180.0f) turnAngle -= 360.0f;
      while (turnAngle < -180.0f) turnAngle += 360.0f;
      arcSweepAngle = turnAngle;

      // Store arc start position
      arcCenterX = currentState.x;  // Entry position
      arcCenterY = currentState.y;

      Serial.print(F(">>> CORNER CURVE | Entry hdg="));
      Serial.print(arcEntryHeading, 1);
      Serial.print(F("° Exit hdg="));
      Serial.print(arcExitHeading, 1);
      Serial.println(F("° <<<"));
    }

    // Follow smooth curve through corner (blend path)
    if (followingArc) {
      // Distance from arc entry point
      float entryDX = currentState.x - arcCenterX;
      float entryDY = currentState.y - arcCenterY;
      float distFromEntry = sqrt(entryDX * entryDX + entryDY * entryDY);

      // Blend toward exit waypoint (0.0 = current WP, 1.0 = exit WP)
      float blend = constrain(distFromEntry / CORNER_ENTRY_THRESHOLD, 0.0f, 1.0f);
      blend = blend * blend;  // Quadratic easing

      // Blended target position (curve from current WP toward exit WP)
      float targetX = wp->x + blend * (exitWP->x - wp->x);
      float targetY = wp->y + blend * (exitWP->y - wp->y);

      // Blended target heading (smoothly rotate from entry to exit heading)
      float targetHeading = arcEntryHeading + blend * arcSweepAngle;
      while (targetHeading >= 360.0f) targetHeading -= 360.0f;
      while (targetHeading < 0.0f) targetHeading += 360.0f;

      // Navigate to blended target
      dx = targetX - currentState.x;
      dy = targetY - currentState.y;
      float pathError = sqrt(dx * dx + dy * dy);

      headingError = targetHeading - currentState.heading;
      while (headingError > 180.0f) headingError -= 360.0f;
      while (headingError < -180.0f) headingError += 360.0f;

      // Control
      float forwardCmd = pidTranslation.step(pathError, dt);
      basePWM = (int)constrain(forwardCmd, -MAX_PWM, MAX_PWM);

      float hdgCmd = pidTransHeading.step(headingError, dt);
      turnPWM = (int)constrain(hdgCmd, TRANS_HDG_OUT_MIN, TRANS_HDG_OUT_MAX);

      // Check if close to exit waypoint
      float toExitX = exitWP->x - currentState.x;
      float toExitY = exitWP->y - currentState.y;
      float exitDist = sqrt(toExitX * toExitX + toExitY * toExitY);

      if (exitDist < CORNER_EXIT_THRESHOLD || blend > 0.95f) {
        // Curve complete! Skip to exit waypoint
        followingArc = false;
        currentWaypointIndex += 2;  // Skip current TRANS and ROT waypoints
        waypointActive = false;

        Serial.print(F(">>> CURVE EXIT | Dist to exit: "));
        Serial.print(exitDist, 1);
        Serial.println(F("mm <<<"));
        return;
      }

    } else {
      // Normal translation (no corner ahead or not in arc yet)
      if (distError < POSITION_TOLERANCE_MM) {
        waypointActive = false;

        Serial.print(F(">>> WP"));
        Serial.print(currentWaypointIndex + 1);
        Serial.print(F(" REACHED | Pos: ("));
        Serial.print(currentState.x, 1);
        Serial.print(F(", "));
        Serial.print(currentState.y, 1);
        Serial.print(F(") Hdg: "));
        Serial.print(currentState.heading, 1);
        Serial.println(F("° <<<"));
        return;
      }

      // Navigate to position
      float forwardCmd = pidTranslation.step(distError, dt);
      basePWM = (int)constrain(forwardCmd, -MAX_PWM, MAX_PWM);

      float hdgCmd = pidTransHeading.step(headingError, dt);
      turnPWM = (int)constrain(hdgCmd, TRANS_HDG_OUT_MIN, TRANS_HDG_OUT_MAX);

      // Slow-down zone
      if (distError < POSITION_SLOWDOWN_MM) {
        float scale = distError / POSITION_SLOWDOWN_MM;
        scale = constrain(scale, 0.3f, 1.0f);
        basePWM = (int)(basePWM * scale);
      }
    }
  }

  // Apply to motors
  int pwmA = basePWM + turnPWM;
  int pwmB = basePWM - turnPWM;

  pwmA = constrain(pwmA, -MAX_PWM, MAX_PWM);
  pwmB = constrain(pwmB, -MAX_PWM, MAX_PWM);

  if (basePWM != 0 || turnPWM != 0) {
    pwmA = applyPwmFloor(pwmA);
    pwmB = applyPwmFloor(pwmB);
  }

  setMotorA(pwmA);
  setMotorB(pwmB);

  // Logging
  static unsigned long lastLogMs = 0;
  if (now - lastLogMs >= 500) {
    Serial.print(wp->isRotation ? F("ROT") : F("TRANS"));
    Serial.print(F(" | Pos: ("));
    Serial.print(currentState.x, 1);
    Serial.print(F(", "));
    Serial.print(currentState.y, 1);
    Serial.print(F(") Hdg: "));
    Serial.print(currentState.heading, 1);
    Serial.print(F("° | Err: "));
    Serial.print(distError, 1);
    Serial.print(F("mm "));
    Serial.print(headingError, 1);
    Serial.print(F("° | PWM: "));
    Serial.print(lastPwmA);
    Serial.print(F(","));
    Serial.println(lastPwmB);
    lastLogMs = now;
  }
}

void startNextWaypoint() {
  if (currentWaypointIndex >= waypointCount) {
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

    float distFromStart = sqrt(currentState.x * currentState.x + currentState.y * currentState.y);
    if (distFromStart < 50.0f && abs(currentState.heading) < 10.0f) {
      Serial.println(F("*** Near start position! ***"));
    }
    Serial.println(F("==========================="));

    phase = PHASE_IDLE;
    currentWaypointIndex = 0;
    Serial.println(F("Press button to run again"));
    return;
  }

  Waypoint* wp = &waypoints[currentWaypointIndex];

  // Check if mode is changing (TRANS <-> ROT)
  bool modeChange = false;
  if (currentWaypointIndex > 0) {
    bool prevWasRotation = waypoints[currentWaypointIndex - 1].isRotation;
    bool currIsRotation = wp->isRotation;
    modeChange = (prevWasRotation != currIsRotation);
  }

  Serial.print(F("\n>>> Waypoint "));
  Serial.print(currentWaypointIndex + 1);
  Serial.print(F("/"));
  Serial.print(waypointCount);
  Serial.print(F(": "));
  Serial.print(wp->description);
  Serial.print(F(" -> ("));
  Serial.print(wp->x, 0);
  Serial.print(F(", "));
  Serial.print(wp->y, 0);
  Serial.print(F(") @ "));
  Serial.print(wp->heading, 1);
  Serial.println(F("°"));

  waypointActive = true;
  waypointStartMs = millis();

  // Only reset PIDs when switching between rotation and translation modes
  // This preserves momentum for smoother continuous motion
  if (modeChange || currentWaypointIndex == 0) {
    if (wp->isRotation) {
      pidRotation.reset();
    } else {
      pidTranslation.reset();
      pidTransHeading.reset();
    }
  }
}

// =================================================================================================
//                                      Button & Setup
// =================================================================================================
bool readButtonPressedEdge() {
  bool raw = digitalRead(BTN_START);
  unsigned long now = millis();
  if (raw != lastStableBtn && (now - lastDebounceAt) >= DEBOUNCE_MS) {
    lastStableBtn = raw;
    lastDebounceAt = now;
    if (raw == LOW) return true;
  }
  return false;
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("=== Waypoint Navigation ==="));

  initGyro();
  generateWaypoints(MOVE_SEQUENCE);
  displayWaypoints();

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

  noInterrupts();
  encCountA = 0; encCountB = 0;
  interrupts();
  lastEncCountA = 0; lastEncCountB = 0;

  pidTranslation.init(TRANS_KP, TRANS_KI, TRANS_KD, TRANS_OUT_MIN, TRANS_OUT_MAX);
  pidTransHeading.init(TRANS_HDG_KP, TRANS_HDG_KI, TRANS_HDG_KD, TRANS_HDG_OUT_MIN, TRANS_HDG_OUT_MAX);
  pidRotation.init(ROT_KP, ROT_KI, ROT_KD, ROT_OUT_MIN, ROT_OUT_MAX);

  motors_brake();
  lastControlMs = millis();

  Serial.println(F("Press button to start"));
}

void loop() {
  updateState();

  if (phase == PHASE_IDLE) {
    if (readButtonPressedEdge()) {
      Serial.println(F("\n>>> START <<<"));
      displayWaypoints();

      currentState.x = 0;
      currentState.y = 0;
      currentState.heading = 0;

      noInterrupts();
      encCountA = 0; encCountB = 0;
      interrupts();
      lastEncCountA = 0; lastEncCountB = 0;

      currentWaypointIndex = 0;
      followingArc = false;  // Reset arc state
      sequenceStartMs = millis();
      phase = PHASE_EXECUTING;

      startNextWaypoint();
    }
    delay(5);
    return;
  }

  if (phase == PHASE_EXECUTING) {
    if ((millis() - waypointStartMs) > 10000) {
      Serial.println(F("!!! TIMEOUT !!!"));
      waypointActive = false;
    }

    controlLoop();

    if (!waypointActive) {
      // No delay - continuous flow into next waypoint
      currentWaypointIndex++;
      startNextWaypoint();
    }
  }
}
