// ==================== Stanley Controller Path Following System ====================
// Generates smooth curved path from waypoints with circular corner transitions
// Uses Stanley controller (cross-track error + heading error) to follow the curve
// Button on D8, Gyro on I2C (SDA=A4, SCL=A5)

#include <Arduino.h>
#include <Wire.h>

// ==================== Path Segment Structure ====================
struct PathSegment {
  uint8_t type;               // 0=LINE, 1=ARC (1 byte instead of enum)
  int16_t startX, startY;     // Start position (int16 = 2 bytes each)
  int16_t endX, endY;         // End position
  int16_t param1, param2;     // For LINE: unused, For ARC: centerX, centerY
  uint16_t length;            // Segment length (mm, max 65535mm)
  int16_t heading1;           // Start heading * 10 (to save space)
  int16_t heading2;           // End heading * 10 (for arcs) or sweep * 10
};

#define SEG_LINE 0
#define SEG_ARC 1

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
const char* MOVE_SEQUENCE = "3R3R3R3R";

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

// ---------- Path Generation Parameters ----------
const float CORNER_ARC_RADIUS = 175.0f;           // Radius of corner arcs (mm)
const float CORNER_TRANSITION_DISTANCE = 175.0f;  // Distance before/after corner to start/end curve (should match radius)

// ---------- Control Parameters ----------
const float CONTROL_LOOP_HZ = 100.0f;
const float CONTROL_DT = 1.0f / CONTROL_LOOP_HZ;

// Stanley Controller Parameters
const float TARGET_SPEED_MM_PER_SEC = 200.0f;     // Target forward velocity (mm/s)
const float STANLEY_K_CROSSTRACK = 2.0f;          // Cross-track error gain (higher = more aggressive correction)
const float STANLEY_K_SOFT = 10.0f;               // Softening constant to avoid division by zero at low speeds

// Speed control
const float SPEED_KP = 0.4f;
const float SPEED_KI = 0.05f;
const float SPEED_KD = 0.1f;

// Heading control gains (Stanley steering output is added to this)
const float STEER_KP = 2.5f;
const float STEER_KI = 0.1f;
const float STEER_KD = 0.2f;
const float STEER_OUT_MIN = -120.0f;
const float STEER_OUT_MAX = 120.0f;

// PWM Limits
const int MIN_PWM = 100;
const int MAX_PWM = 180;

// =================================================================================================
//                                 Derived constants
// =================================================================================================
const float MM_PER_COUNT = (PI * WHEEL_DIAMETER_MM) / COUNTS_PER_REV;

// ==================== Global State ====================
const int MAX_PATH_SEGMENTS = 16;  // Minimal for "3R3R3R3R" = ~12 segments
PathSegment pathSegments[MAX_PATH_SEGMENTS];
int pathSegmentCount = 0;
float totalPathLength = 0.0f;

RobotState currentState = {0, 0, 0};
bool pathActive = false;

// Calculated at startup
float targetRunTime = 0.0f;  // Will be set to totalPathLength / TARGET_SPEED_MM_PER_SEC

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

PID pidSpeed, pidSteer;
unsigned long lastControlMs = 0;
unsigned long pathStartMs = 0;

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

  // Save old heading before updating
  float oldHeading = currentState.heading;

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

  // Use average of old and new heading for position update
  // This accounts for heading changing during the motion
  // Handle wraparound: if headings are on opposite sides of 0°, adjust
  float headingDiff = currentState.heading - oldHeading;
  while (headingDiff > 180.0f) headingDiff -= 360.0f;
  while (headingDiff < -180.0f) headingDiff += 360.0f;

  float avgHeading = oldHeading + headingDiff * 0.5f;
  while (avgHeading >= 360.0f) avgHeading -= 360.0f;
  while (avgHeading < 0.0f) avgHeading += 360.0f;

  float headingRad = avgHeading * DEG_TO_RAD;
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
//                                   Smooth Path Generation
// =================================================================================================
void addLineSegment(float x1, float y1, float x2, float y2, float heading) {
  if (pathSegmentCount >= MAX_PATH_SEGMENTS) return;

  PathSegment* seg = &pathSegments[pathSegmentCount];
  seg->type = SEG_LINE;
  seg->startX = (int16_t)x1;
  seg->startY = (int16_t)y1;
  seg->endX = (int16_t)x2;
  seg->endY = (int16_t)y2;
  seg->heading1 = (int16_t)(heading * 10.0f);
  seg->heading2 = seg->heading1;

  float dx = x2 - x1;
  float dy = y2 - y1;
  float len = sqrt(dx * dx + dy * dy);
  seg->length = (uint16_t)len;

  totalPathLength += len;
  pathSegmentCount++;
}

void addArcSegment(float centerX, float centerY, float radius,
                   float startAngle, float sweep, float startHdg, float endHdg) {
  if (pathSegmentCount >= MAX_PATH_SEGMENTS) return;

  PathSegment* seg = &pathSegments[pathSegmentCount];
  seg->type = SEG_ARC;
  seg->param1 = (int16_t)centerX;  // Store center in param fields
  seg->param2 = (int16_t)centerY;
  seg->heading1 = (int16_t)(startHdg * 10.0f);
  seg->heading2 = (int16_t)(sweep * 10.0f);  // Store sweep in heading2

  // Calculate start and end positions
  float sx = centerX + radius * cos(startAngle * DEG_TO_RAD);
  float sy = centerY + radius * sin(startAngle * DEG_TO_RAD);
  seg->startX = (int16_t)sx;
  seg->startY = (int16_t)sy;

  float endAngle = startAngle + sweep;
  float ex = centerX + radius * cos(endAngle * DEG_TO_RAD);
  float ey = centerY + radius * sin(endAngle * DEG_TO_RAD);
  seg->endX = (int16_t)ex;
  seg->endY = (int16_t)ey;

  float len = radius * abs(sweep) * DEG_TO_RAD;
  seg->length = (uint16_t)len;

  totalPathLength += len;
  pathSegmentCount++;
}

void generateSmoothPath(const char* moveSequence) {
  Serial.println(F("Generating smooth path..."));

  pathSegmentCount = 0;
  totalPathLength = 0.0f;

  // First, extract waypoints from move sequence
  struct TempWaypoint {
    float x, y, heading;
    bool isRotation;
  };

  TempWaypoint waypoints[30];
  int wpCount = 0;

  float x = 0, y = 0, heading = 0;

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
      float headingRad = heading * DEG_TO_RAD;
      float newX = x + distance * cos(headingRad);
      float newY = y + distance * sin(headingRad);
      newX = round(newX);
      newY = round(newY);

      waypoints[wpCount].x = newX;
      waypoints[wpCount].y = newY;
      waypoints[wpCount].heading = heading;
      waypoints[wpCount].isRotation = false;
      wpCount++;

      x = newX;
      y = newY;
    }

    if (turnAngle != 0) {
      heading += turnAngle;
      while (heading >= 360.0f) heading -= 360.0f;
      while (heading < 0.0f) heading += 360.0f;

      waypoints[wpCount].x = x;
      waypoints[wpCount].y = y;
      waypoints[wpCount].heading = heading;
      waypoints[wpCount].isRotation = true;
      wpCount++;
    }
  }

  Serial.print(F("Extracted "));
  Serial.print(wpCount);
  Serial.println(F(" waypoints"));

  // Now generate smooth path from translation waypoints only
  // Build list of translation-only waypoints with their exit headings
  struct TransWP { float x, y, entryHeading, exitHeading; };
  TransWP transWPs[20];
  int transCount = 0;

  for (int i = 0; i < wpCount; i++) {
    if (!waypoints[i].isRotation) {
      transWPs[transCount].x = waypoints[i].x;
      transWPs[transCount].y = waypoints[i].y;
      transWPs[transCount].entryHeading = waypoints[i].heading;

      // Find next rotation to get exit heading
      transWPs[transCount].exitHeading = waypoints[i].heading;
      for (int j = i + 1; j < wpCount; j++) {
        if (waypoints[j].isRotation) {
          transWPs[transCount].exitHeading = waypoints[j].heading;
          break;
        }
      }
      transCount++;
    }
  }

  Serial.print(F("Found "));
  Serial.print(transCount);
  Serial.println(F(" translation waypoints"));

  // Generate path segments
  for (int i = 0; i < transCount; i++) {
    if (i == 0) {
      // First segment - line from origin to first waypoint
      float dist = sqrt(transWPs[0].x * transWPs[0].x + transWPs[0].y * transWPs[0].y);
      if (dist > CORNER_TRANSITION_DISTANCE) {
        float endX = transWPs[0].x - CORNER_TRANSITION_DISTANCE * cos(transWPs[0].entryHeading * DEG_TO_RAD);
        float endY = transWPs[0].y - CORNER_TRANSITION_DISTANCE * sin(transWPs[0].entryHeading * DEG_TO_RAD);
        addLineSegment(0, 0, endX, endY, transWPs[0].entryHeading);
      }

      // Arc at first corner if heading changes
      float hdgChange = transWPs[0].exitHeading - transWPs[0].entryHeading;
      while (hdgChange > 180.0f) hdgChange -= 360.0f;
      while (hdgChange < -180.0f) hdgChange += 360.0f;

      if (abs(hdgChange) > 5.0f) {
        float entryX = transWPs[0].x - CORNER_TRANSITION_DISTANCE * cos(transWPs[0].entryHeading * DEG_TO_RAD);
        float entryY = transWPs[0].y - CORNER_TRANSITION_DISTANCE * sin(transWPs[0].entryHeading * DEG_TO_RAD);

        float perpHdg = transWPs[0].entryHeading + (hdgChange > 0 ? 90.0f : -90.0f);
        float centerX = entryX + CORNER_ARC_RADIUS * cos(perpHdg * DEG_TO_RAD);
        float centerY = entryY + CORNER_ARC_RADIUS * sin(perpHdg * DEG_TO_RAD);
        float arcStart = atan2(entryY - centerY, entryX - centerX) * RAD_TO_DEG;

        addArcSegment(centerX, centerY, CORNER_ARC_RADIUS, arcStart, hdgChange,
                     transWPs[0].entryHeading, transWPs[0].exitHeading);
      }

    } else {
      // Segments between waypoints
      float startX = transWPs[i-1].x;
      float startY = transWPs[i-1].y;
      float startHdg = transWPs[i-1].exitHeading;

      float endX = transWPs[i].x;
      float endY = transWPs[i].y;
      float endHdg = transWPs[i].exitHeading;
      float entryHdg = transWPs[i].entryHeading;

      // Straight section from previous corner exit to this corner entry
      float exitX = startX + CORNER_TRANSITION_DISTANCE * cos(startHdg * DEG_TO_RAD);
      float exitY = startY + CORNER_TRANSITION_DISTANCE * sin(startHdg * DEG_TO_RAD);

      float entryX = endX - CORNER_TRANSITION_DISTANCE * cos(entryHdg * DEG_TO_RAD);
      float entryY = endY - CORNER_TRANSITION_DISTANCE * sin(entryHdg * DEG_TO_RAD);

      addLineSegment(exitX, exitY, entryX, entryY, startHdg);

      // Arc at this corner
      float hdgChange = endHdg - entryHdg;
      while (hdgChange > 180.0f) hdgChange -= 360.0f;
      while (hdgChange < -180.0f) hdgChange += 360.0f;

      if (abs(hdgChange) > 5.0f) {
        float perpHdg = entryHdg + (hdgChange > 0 ? 90.0f : -90.0f);
        float centerX = entryX + CORNER_ARC_RADIUS * cos(perpHdg * DEG_TO_RAD);
        float centerY = entryY + CORNER_ARC_RADIUS * sin(perpHdg * DEG_TO_RAD);
        float arcStart = atan2(entryY - centerY, entryX - centerX) * RAD_TO_DEG;

        addArcSegment(centerX, centerY, CORNER_ARC_RADIUS, arcStart, hdgChange, entryHdg, endHdg);
      }
    }
  }

  // Calculate target run time
  targetRunTime = totalPathLength / TARGET_SPEED_MM_PER_SEC;

  Serial.print(F("Generated path with "));
  Serial.print(pathSegmentCount);
  Serial.print(F(" segments, total length: "));
  Serial.print(totalPathLength, 1);
  Serial.print(F("mm, target time: "));
  Serial.print(targetRunTime, 1);
  Serial.println(F("s"));

  // Print segments
  for (int i = 0; i < pathSegmentCount; i++) {
    Serial.print(F("  Seg"));
    Serial.print(i + 1);
    Serial.print(F(": "));
    if (pathSegments[i].type == SEG_LINE) {
      Serial.print(F("LINE "));
      Serial.print(pathSegments[i].length);
      Serial.print(F("mm @ "));
      Serial.print((float)pathSegments[i].heading1 / 10.0f, 0);
      Serial.println(F("°"));
    } else {
      Serial.print(F("ARC "));
      Serial.print(pathSegments[i].length);
      Serial.print(F("mm Sweep="));
      Serial.print((float)pathSegments[i].heading2 / 10.0f, 0);
      Serial.println(F("°"));
    }
  }
}

// =================================================================================================
//                                      Path Point Calculation
// =================================================================================================
// Find which segment contains a given distance along the path
int findSegmentAtDistance(float distAlongPath, float* distIntoSegment) {
  float accumulated = 0.0f;
  for (int i = 0; i < pathSegmentCount; i++) {
    if (accumulated + (float)pathSegments[i].length >= distAlongPath) {
      *distIntoSegment = distAlongPath - accumulated;
      return i;
    }
    accumulated += (float)pathSegments[i].length;
  }
  // Past end of path - return last segment
  *distIntoSegment = (float)pathSegments[pathSegmentCount - 1].length;
  return pathSegmentCount - 1;
}

// Calculate position and heading at a given distance along a segment
void getPointOnSegment(PathSegment* seg, float distAlongSeg, float* outX, float* outY, float* outHeading) {
  float t = distAlongSeg / (float)seg->length;
  t = constrain(t, 0.0f, 1.0f);

  if (seg->type == SEG_LINE) {
    // Linear interpolation
    *outX = (float)seg->startX + t * ((float)seg->endX - (float)seg->startX);
    *outY = (float)seg->startY + t * ((float)seg->endY - (float)seg->startY);
    *outHeading = (float)seg->heading1 / 10.0f;

  } else {  // SEG_ARC
    // Reconstruct arc parameters
    float centerX = (float)seg->param1;
    float centerY = (float)seg->param2;
    float startHdg = (float)seg->heading1 / 10.0f;
    float sweep = (float)seg->heading2 / 10.0f;

    // Calculate radius from start point
    float dx = (float)seg->startX - centerX;
    float dy = (float)seg->startY - centerY;
    float radius = sqrt(dx * dx + dy * dy);

    // Start angle from center
    float startAngle = atan2(dy, dx) * RAD_TO_DEG;

    // Position along arc
    float angle = startAngle + t * sweep;
    *outX = centerX + radius * cos(angle * DEG_TO_RAD);
    *outY = centerY + radius * sin(angle * DEG_TO_RAD);

    // Heading is tangent to arc
    *outHeading = startHdg + t * sweep;
    while (*outHeading >= 360.0f) *outHeading -= 360.0f;
    while (*outHeading < 0.0f) *outHeading += 360.0f;
  }
}

// Find closest point on path to current position
void findClosestPointOnPath(float robotX, float robotY, float* outDist, float* outX, float* outY, float* outHeading, float* crossTrackError) {
  float minDistance = 1e9;
  float bestDistAlongPath = 0.0f;
  float bestX = 0.0f;
  float bestY = 0.0f;
  float bestHeading = 0.0f;

  float accumulatedDist = 0.0f;

  // Search through all segments
  for (int i = 0; i < pathSegmentCount; i++) {
    PathSegment* seg = &pathSegments[i];

    if (seg->type == SEG_LINE) {
      // For line segments, find closest point on line
      float x1 = (float)seg->startX;
      float y1 = (float)seg->startY;
      float x2 = (float)seg->endX;
      float y2 = (float)seg->endY;

      float dx = x2 - x1;
      float dy = y2 - y1;
      float len2 = dx * dx + dy * dy;

      if (len2 < 0.01f) continue; // Skip degenerate segments

      // Project robot position onto line
      float t = ((robotX - x1) * dx + (robotY - y1) * dy) / len2;
      t = constrain(t, 0.0f, 1.0f);

      float closestX = x1 + t * dx;
      float closestY = y1 + t * dy;

      float dist = sqrt((robotX - closestX) * (robotX - closestX) +
                        (robotY - closestY) * (robotY - closestY));

      if (dist < minDistance) {
        minDistance = dist;
        bestDistAlongPath = accumulatedDist + t * (float)seg->length;
        bestX = closestX;
        bestY = closestY;
        bestHeading = (float)seg->heading1 / 10.0f;
      }

    } else {  // SEG_ARC
      // For arc segments, sample points along the arc
      float centerX = (float)seg->param1;
      float centerY = (float)seg->param2;
      float startHdg = (float)seg->heading1 / 10.0f;
      float sweep = (float)seg->heading2 / 10.0f;

      float dx = (float)seg->startX - centerX;
      float dy = (float)seg->startY - centerY;
      float radius = sqrt(dx * dx + dy * dy);
      float startAngle = atan2(dy, dx) * RAD_TO_DEG;

      // Sample 10 points along the arc
      for (int j = 0; j <= 10; j++) {
        float t = (float)j / 10.0f;
        float angle = startAngle + t * sweep;
        float px = centerX + radius * cos(angle * DEG_TO_RAD);
        float py = centerY + radius * sin(angle * DEG_TO_RAD);
        float ph = startHdg + t * sweep;

        float dist = sqrt((robotX - px) * (robotX - px) + (robotY - py) * (robotY - py));

        if (dist < minDistance) {
          minDistance = dist;
          bestDistAlongPath = accumulatedDist + t * (float)seg->length;
          bestX = px;
          bestY = py;
          bestHeading = ph;
        }
      }
    }

    accumulatedDist += (float)seg->length;
  }

  *outDist = bestDistAlongPath;
  *outX = bestX;
  *outY = bestY;
  *outHeading = bestHeading;
  *crossTrackError = minDistance;
}

// =================================================================================================
//                                      Stanley Controller
// =================================================================================================
void stanleyControl() {
  unsigned long now = millis();
  float dt = (now - lastControlMs) / 1000.0f;
  if (dt < CONTROL_DT * 0.9f) return;
  lastControlMs = now;

  updateState();

  if (!pathActive) {
    motors_brake();
    return;
  }

  // Calculate elapsed time and expected distance along path (TIME-BASED PROGRESS)
  float elapsedTime = (now - pathStartMs) / 1000.0f;
  float expectedDistance = elapsedTime * TARGET_SPEED_MM_PER_SEC;

  // Stop when we reach the end time
  if (expectedDistance >= totalPathLength) {
    motors_brake();
    pathActive = false;

    Serial.println(F("\n==== PATH COMPLETE ===="));
    Serial.print(F("Time: "));
    Serial.print(elapsedTime, 1);
    Serial.print(F(" sec (target: "));
    Serial.print(targetRunTime, 1);
    Serial.println(F(" sec)"));
    Serial.print(F("Final pos: ("));
    Serial.print(currentState.x, 1);
    Serial.print(F(", "));
    Serial.print(currentState.y, 1);
    Serial.print(F(") @ "));
    Serial.print(currentState.heading, 1);
    Serial.println(F("°"));

    phase = PHASE_IDLE;
    Serial.println(F("Press button to run again"));
    return;
  }

  // Get target point on path at SCHEDULED distance (not closest point!)
  if (expectedDistance > totalPathLength) expectedDistance = totalPathLength;

  float distIntoSegment;
  int segmentIndex = findSegmentAtDistance(expectedDistance, &distIntoSegment);
  PathSegment* targetSeg = &pathSegments[segmentIndex];

  float targetX, targetY, pathHeading;
  getPointOnSegment(targetSeg, distIntoSegment, &targetX, &targetY, &pathHeading);

  // Calculate CROSS-TRACK ERROR (perpendicular distance from path)
  // Project the position error onto the path's perpendicular direction
  float dx = currentState.x - targetX;
  float dy = currentState.y - targetY;
  float pathAngleRad = pathHeading * DEG_TO_RAD;

  // Cross-track is the component perpendicular to path direction
  // Positive = right of path, Negative = left of path
  float crossTrackError = -dx * sin(pathAngleRad) + dy * cos(pathAngleRad);

  // Stanley controller steering law:
  // delta = theta_e + arctan(k * e / v)
  // where:
  //   theta_e = heading error (path heading - robot heading)
  //   e = cross-track error
  //   v = forward velocity
  //   k = gain parameter

  // Calculate heading error
  float headingError = pathHeading - currentState.heading;
  while (headingError > 180.0f) headingError -= 360.0f;
  while (headingError < -180.0f) headingError += 360.0f;

  // Stanley cross-track term: arctan(k * e / (v + k_soft))
  float crossTrackAngle = atan2(STANLEY_K_CROSSTRACK * crossTrackError,
                                 TARGET_SPEED_MM_PER_SEC + STANLEY_K_SOFT) * RAD_TO_DEG;

  // Total steering angle (Stanley controller output)
  float steeringAngle = headingError + crossTrackAngle;

  // Convert steering angle directly to PWM differential
  // Use VERY gentle gain - with bad odometry, steering angles can be huge
  // Limit maximum correction to prevent death spiral
  float steeringGain = 0.5f;  // PWM per degree of steering angle (very conservative)
  int turnPWM = (int)(steeringAngle * steeringGain);
  turnPWM = constrain(turnPWM, -40, 40);  // Limit to ±40 PWM differential (keep both wheels moving)

  // Constant forward speed (no feedback control since we don't measure actual speed)
  int basePWM = MIN_PWM + 40;  // Higher base speed for more forward bias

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
    long countA, countB;
    noInterrupts();
    countA = encCountA;
    countB = encCountB;
    interrupts();

    Serial.print(F("t="));
    Serial.print(elapsedTime, 1);
    Serial.print(F("s Exp="));
    Serial.print(expectedDistance, 0);
    Serial.print(F("/"));
    Serial.print(totalPathLength, 0);
    Serial.print(F("mm | Pos: ("));
    Serial.print(currentState.x, 0);
    Serial.print(F(", "));
    Serial.print(currentState.y, 0);
    Serial.print(F(") Hdg: "));
    Serial.print(currentState.heading, 1);
    Serial.print(F("° | XTE: "));
    Serial.print(crossTrackError, 0);
    Serial.print(F("mm θe: "));
    Serial.print(headingError, 1);
    Serial.print(F("° δ: "));
    Serial.print(steeringAngle, 1);
    Serial.print(F("° | PWM: "));
    Serial.print(lastPwmA);
    Serial.print(F(","));
    Serial.print(lastPwmB);
    Serial.print(F(" | Enc: "));
    Serial.print(countA);
    Serial.print(F(","));
    Serial.println(countB);
    lastLogMs = now;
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
  Serial.println(F("=== Stanley Controller Path Following ==="));

  initGyro();
  generateSmoothPath(MOVE_SEQUENCE);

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

  pidSpeed.init(SPEED_KP, SPEED_KI, SPEED_KD, -255.0f, 255.0f);
  pidSteer.init(STEER_KP, STEER_KI, STEER_KD, STEER_OUT_MIN, STEER_OUT_MAX);

  motors_brake();
  lastControlMs = millis();

  Serial.println(F("Press button to start"));
}

void loop() {
  updateState();

  if (phase == PHASE_IDLE) {
    if (readButtonPressedEdge()) {
      Serial.println(F("\n>>> START <<<"));

      currentState.x = 0;
      currentState.y = 0;
      currentState.heading = 0;

      noInterrupts();
      encCountA = 0; encCountB = 0;
      interrupts();
      lastEncCountA = 0; lastEncCountB = 0;

      pidSpeed.reset();
      pidSteer.reset();

      pathActive = true;
      pathStartMs = millis();
      phase = PHASE_EXECUTING;
    }
    delay(5);
    return;
  }

  if (phase == PHASE_EXECUTING) {
    stanleyControl();
  }
}
