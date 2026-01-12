// ==================== Timing Measurement Utility ====================
// Runs the square pattern and measures timing for each segment
// Use this to determine baseline timings before implementing speed control

#include <Arduino.h>
#include <Wire.h>

// ==================== Move Types ====================
enum MoveType { MOVE_FORWARD, MOVE_BACKWARD, MOVE_TURN_LEFT, MOVE_TURN_RIGHT };

struct Move {
  MoveType type;
  float value;
  const char* description;
  unsigned long startTime;
  unsigned long endTime;
  unsigned long duration;
};

// =================================================================================================
//                                        USER TUNABLES
// =================================================================================================
const float TURN_TARGET_BIAS_DEG = 0.35f;
const float TURN_BIAS_MIN_DEG    = 5.0f;

// ---------- Robot Geometry / Encoders ----------
const float COUNTS_PER_REV    = 900.0;
const float WHEEL_DIAMETER_MM = 73.02;
const float WHEEL_BASE_MM     = 172.3;

const int8_t DIR_A_SIGN = -1;
const int8_t DIR_B_SIGN = +1;

// ---------- Gyro Configuration ----------
const float GYRO_CALIBRATION_SAMPLES = 500;
const float GYRO_DRIFT_COMP = 0.0;

// ---------- Linear (Forward/Backward) Control ----------
const float FORWARD_STOP_WINDOW_MM = 5.0f;
const int   MIN_FORWARD_PWM        = 50;
const int   MAX_FORWARD_PWM        = 100;
const unsigned long FORWARD_STALL_MS = 400;
const float FORWARD_SLOW_ZONE_MM   = 50.0f;

const float FWD_KP = 1.0f;
const float FWD_KI = 0.1f;
const float FWD_KD = 0.2f;
const float FWD_OUT_MIN = -150.0f;
const float FWD_OUT_MAX =  150.0f;

const float HDG_KP     = 4.0f;
const float HDG_KI     = 0.2f;
const float HDG_KD     = 0.5f;
const float HDG_OUT_MIN = -80.0f;
const float HDG_OUT_MAX =  80.0f;

// ---------- In-Place Turn Control ----------
const float TURN_STOP_WINDOW_DEG = 0.5f;
const int   MIN_TURN_PWM         = 40;
const int   MAX_TURN_PWM         = 110;
const unsigned long TURN_STALL_MS = 400;
const float TURN_SLOW_ZONE_DEG   = 15.0f;

const float TURN_KP = 3.0f;
const float TURN_KI = 0.2f;
const float TURN_KD = 0.5f;
const float TURN_OUT_MIN = -150.0f;
const float TURN_OUT_MAX =  150.0f;

// ---------- Safety / Logging ----------
const unsigned long MOVE_TIMEOUT_MS = 10000UL;
const unsigned long LOG_INTERVAL_MS = 100;
bool enableLogging = false;  // Disabled for cleaner timing output

// =================================================================================================
const float MM_PER_COUNT  = (PI * WHEEL_DIAMETER_MM) / COUNTS_PER_REV;
const float COUNTS_PER_MM = 1.0f / MM_PER_COUNT;

// ==================== PRE-DEFINED SEQUENCE ====================
const int MAX_SEQUENCE = 20;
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
float gyroHeading = 0.0;
unsigned long lastGyroTime = 0;
bool gyroReady = false;

// -------------------- Phases --------------------
enum Phase { PHASE_IDLE, PHASE_EXECUTING, PHASE_DONE };
Phase phase = PHASE_IDLE;

// -------------------- Current Move State --------------------
int currentMoveIndex = 0;
Move* currentMove = nullptr;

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

int lastPwmA = 0, lastPwmB = 0;
volatile uint8_t prevA = 0;
volatile uint8_t prevB = 0;

long startCountA = 0, startCountB = 0;
float startGyroHeading = 0.0;

float moveTarget = 0;
unsigned long moveStartMs = 0;
unsigned long underFloorSince = 0;
unsigned long sequenceStartMs = 0;

// ==================== PID ====================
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
    if (i >  iMax) i =  iMax;
    if (i < -iMax) i = -iMax;
    float d = (err - prevErr) / dt;
    prevErr = err;
    float u = kp * err + ki * i + kd * d;
    if (u > outMax) u = outMax;
    if (u < outMin) u = outMin;
    return u;
  }

  void reset() { i = 0.0f; prevErr = 0.0f; }
};

PID pidForward;
PID pidHeading;
PID pidTurn;

unsigned long lastLogMs = 0;
unsigned long lastMs = 0;

// ==================== Helper Functions ====================
void addMove(MoveType type, float value, const char* desc) {
  if (sequenceLength < MAX_SEQUENCE) {
    sequence[sequenceLength].type = type;
    sequence[sequenceLength].value = value;
    sequence[sequenceLength].description = desc;
    sequence[sequenceLength].startTime = 0;
    sequence[sequenceLength].endTime = 0;
    sequence[sequenceLength].duration = 0;
    sequenceLength++;
  }
}

void initGyro() {
  Serial.println(F("Initializing MPU6050..."));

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
  byte error = Wire.endTransmission();

  if (error != 0) {
    Serial.println(F("ERROR: MPU6050 not found!"));
    while(1);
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
  Wire.write(0x03);
  Wire.endTransmission();

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_PWR_MGMT_2);
  Wire.write(0x00);
  Wire.endTransmission();

  delay(100);

  Serial.println(F("Calibrating gyro..."));
  long sum = 0;
  int samples = GYRO_CALIBRATION_SAMPLES;

  for (int i = 0; i < samples; i++) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(MPU6050_GYRO_ZOUT_H);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU6050_ADDR, (uint8_t)2);

    if (Wire.available() >= 2) {
      int16_t raw = (Wire.read() << 8) | Wire.read();
      sum += raw;
    }
    if (i % 50 == 0) Serial.print(F("."));
    delay(5);
  }
  Serial.println();

  gyroZBias = (float)sum / samples;
  Serial.print(F("Gyro bias: "));
  Serial.println(gyroZBias, 2);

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

void updateGyro() {
  if (!gyroReady) return;

  unsigned long now = micros();
  float dt = (now - lastGyroTime) / 1000000.0f;

  if (dt > 0.0001f && dt < 0.5f) {
    int16_t raw = readGyroZ();
    float rate = ((float)raw - gyroZBias) / 131.0f;
    rate = -rate;
    rate -= GYRO_DRIFT_COMP;

    if (abs(rate) > 0.1) {
      gyroHeading += rate * dt;
    }

    lastGyroTime = now;
  }
}

void resetGyroHeading() {
  gyroHeading = 0.0;
  lastGyroTime = micros();
}

// ==================== Motor helpers ====================
static inline int withFloorSigned(int pwm, int floorAbs) {
  if (pwm > 0 && pwm < floorAbs)  return  floorAbs;
  if (pwm < 0 && -pwm < floorAbs) return -floorAbs;
  return pwm;
}

static inline void setMotorA(int pwm) {
  pwm = constrain(pwm, -255, 255);
  lastPwmA = pwm;
  if (pwm >= 0) { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);  }
  else          { digitalWrite(AIN1, LOW);  digitalWrite(AIN2, HIGH); }
  analogWrite(PWMA, abs(pwm));
}

static inline void setMotorB(int pwm) {
  pwm = constrain(pwm, -255, 255);
  lastPwmB = pwm;
  if (pwm >= 0) { digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW);  }
  else          { digitalWrite(BIN1, LOW);  digitalWrite(BIN2, HIGH); }
  analogWrite(PWMB, abs(pwm));
}

static inline void motors_brake() {
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH); analogWrite(PWMA, 255);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, HIGH); analogWrite(PWMB, 255);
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
    delay(delayPer);
  }
  motors_brake();
}

// ==================== Quadrature decoding ====================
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

// ==================== Segment & Kinematics ====================
static inline void resetSegment() {
  noInterrupts();
  startCountA = encCountA;
  startCountB = encCountB;
  interrupts();
  startGyroHeading = gyroHeading;
}

static inline void getSegmentMM(float &aMM, float &bMM, float &avgMM) {
  long a, b;
  noInterrupts();
  a = encCountA - startCountA;
  b = encCountB - startCountB;
  interrupts();
  aMM = (float)(DIR_A_SIGN * a) * MM_PER_COUNT;
  bMM = (float)(DIR_B_SIGN * b) * MM_PER_COUNT;
  avgMM = 0.5f * (aMM + bMM);
}

static inline float getSegmentAngleDeg() {
  return gyroHeading - startGyroHeading;
}

// ==================== Movement Execution ====================
bool executeLinearMove() {
  unsigned long now = millis();
  float dt = (now - lastMs) / 1000.0f;
  if (dt < 0.01f) return false;
  lastMs = now;

  updateGyro();

  float aMM, bMM, avgMM;
  getSegmentMM(aMM, bMM, avgMM);
  float currentDist = avgMM;
  float err = moveTarget - currentDist;

  if (abs(err) <= FORWARD_STOP_WINDOW_MM) {
    motors_brake();
    return true;
  }

  float forwardCmd = pidForward.step(err, dt);
  float angleDeg = getSegmentAngleDeg();
  float headingErr = 0.0f - angleDeg;
  float turnCmd = pidHeading.step(headingErr, dt);

  int basePWM = (int)constrain((int)forwardCmd, -MAX_FORWARD_PWM, MAX_FORWARD_PWM);

  if (abs(err) <= FORWARD_SLOW_ZONE_MM) {
    float scale = abs(err) / FORWARD_SLOW_ZONE_MM;
    scale = constrain(scale, 0.3f, 1.0f);
    basePWM = (int)(basePWM * scale);
  }

  int basePWMRaw = basePWM;
  basePWM = withFloorSigned(basePWM, MIN_FORWARD_PWM);
  bool underFloor = (abs(basePWMRaw) > 0 && abs(basePWMRaw) < MIN_FORWARD_PWM);
  if (underFloor) {
    if (underFloorSince == 0) underFloorSince = now;
    if (now - underFloorSince >= FORWARD_STALL_MS) {
      motors_brake();
      return true;
    }
  } else {
    underFloorSince = 0;
  }

  int turnPWM = (int)constrain((int)turnCmd, (int)HDG_OUT_MIN, (int)HDG_OUT_MAX);
  int pwmA = basePWM + turnPWM;
  int pwmB = basePWM - turnPWM;

  pwmA = constrain(pwmA, -MAX_FORWARD_PWM, MAX_FORWARD_PWM);
  pwmB = constrain(pwmB, -MAX_FORWARD_PWM, MAX_FORWARD_PWM);

  setMotorA(pwmA);
  setMotorB(pwmB);
  return false;
}

bool executeTurn() {
  unsigned long now = millis();
  float dt = (now - lastMs) / 1000.0f;
  if (dt < 0.01f) return false;
  lastMs = now;

  updateGyro();

  float theta = getSegmentAngleDeg();
  float err = moveTarget - theta;

  if (abs(err) <= TURN_STOP_WINDOW_DEG) {
    motors_brake();
    return true;
  }

  float spin = pidTurn.step(err, dt);
  int spinPWM = (int)constrain((int)spin, -MAX_TURN_PWM, MAX_TURN_PWM);

  if (abs(err) <= TURN_SLOW_ZONE_DEG) {
    float scale = abs(err) / TURN_SLOW_ZONE_DEG;
    scale = constrain(scale, 0.3f, 1.0f);
    spinPWM = (int)(spinPWM * scale);
  }

  int spinPWMRaw = spinPWM;
  spinPWM = withFloorSigned(spinPWM, MIN_TURN_PWM);
  bool underFloor = (abs(spinPWMRaw) > 0 && abs(spinPWMRaw) < MIN_TURN_PWM);
  if (underFloor) {
    if (underFloorSince == 0) underFloorSince = now;
    if (now - underFloorSince >= TURN_STALL_MS) {
      motors_brake();
      return true;
    }
  } else {
    underFloorSince = 0;
  }

  int pwmA =  spinPWM;
  int pwmB = -spinPWM;
  setMotorA(pwmA);
  setMotorB(pwmB);
  return false;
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

// ==================== Sequence Management ====================
void startNextMove() {
  if (currentMoveIndex >= sequenceLength) {
    // Print timing report
    unsigned long totalTime = millis() - sequenceStartMs;

    Serial.println(F("\n========== TIMING REPORT =========="));
    Serial.print(F("Total sequence time: "));
    Serial.print(totalTime);
    Serial.println(F(" ms"));
    Serial.println();

    for (int i = 0; i < sequenceLength; i++) {
      Serial.print(F("Move "));
      Serial.print(i + 1);
      Serial.print(F(": "));
      Serial.print(sequence[i].description);
      Serial.print(F(" - "));
      Serial.print(sequence[i].duration);
      Serial.println(F(" ms"));
    }

    Serial.println(F("===================================\n"));

    phase = PHASE_IDLE;
    currentMoveIndex = 0;
    Serial.println(F("Press button to run again"));
    return;
  }

  currentMove = &sequence[currentMoveIndex];
  currentMove->startTime = millis();

  Serial.print(F("Move "));
  Serial.print(currentMoveIndex + 1);
  Serial.print(F("/"));
  Serial.print(sequenceLength);
  Serial.print(F(": "));
  Serial.println(currentMove->description);

  resetSegment();
  pidForward.reset();
  pidHeading.reset();
  pidTurn.reset();
  underFloorSince = 0;
  moveStartMs = millis();
  lastLogMs = moveStartMs;
  lastMs = millis();

  switch (currentMove->type) {
    case MOVE_FORWARD:    moveTarget =  +fabs(currentMove->value); break;
    case MOVE_BACKWARD:   moveTarget =  -fabs(currentMove->value); break;
    case MOVE_TURN_LEFT:  moveTarget =  -fabs(currentMove->value); break;
    case MOVE_TURN_RIGHT: moveTarget =  +fabs(currentMove->value); break;
  }

  if (currentMove->type == MOVE_TURN_LEFT || currentMove->type == MOVE_TURN_RIGHT) {
    float requested = fabs(currentMove->value);
    if (requested >= TURN_BIAS_MIN_DEG) {
      float sign = (currentMove->type == MOVE_TURN_RIGHT) ? +1.0f : -1.0f;
      moveTarget += sign * TURN_TARGET_BIAS_DEG;
    }
  }
}

// ==================== Setup/Loop ====================
void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.println(F("========================================"));
  Serial.println(F("     TIMING MEASUREMENT UTILITY"));
  Serial.println(F("========================================\n"));

  initGyro();

  // Define square pattern
  addMove(MOVE_FORWARD,   500, "Forward 500mm (Side 1)");
  addMove(MOVE_TURN_RIGHT, 90, "Turn Right 90°");
  addMove(MOVE_FORWARD,   500, "Forward 500mm (Side 2)");
  addMove(MOVE_TURN_RIGHT, 90, "Turn Right 90°");
  addMove(MOVE_FORWARD,   500, "Forward 500mm (Side 3)");
  addMove(MOVE_TURN_RIGHT, 90, "Turn Right 90°");
  addMove(MOVE_FORWARD,   500, "Forward 500mm (Side 4)");
  addMove(MOVE_TURN_RIGHT, 90, "Turn Right 90° (complete)");

  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  pinMode(PWMA, OUTPUT); pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);

  pinMode(ENC_A1, INPUT_PULLUP);
  pinMode(ENC_A2, INPUT_PULLUP);
  pinMode(ENC_B1, INPUT_PULLUP);
  pinMode(ENC_B2, INPUT_PULLUP);

  PCICR  |= (1 << PCIE1);
  PCMSK1 |= (1 << PCINT11) | (1 << PCINT10) | (1 << PCINT9) | (1 << PCINT8);

  uint8_t pinc = PINC;
  prevA = (((pinc >> 3) & 1) << 1) | ((pinc >> 2) & 1);
  prevB = (((pinc >> 1) & 1) << 1) | ((pinc >> 0) & 1);

  pinMode(BTN_START, INPUT_PULLUP);

  noInterrupts();
  encCountA = 0;
  encCountB = 0;
  interrupts();

  lastMs = millis();

  pidForward.init(FWD_KP, FWD_KI, FWD_KD, FWD_OUT_MIN, FWD_OUT_MAX);
  pidHeading.init(HDG_KP, HDG_KI, HDG_KD, HDG_OUT_MIN, HDG_OUT_MAX);
  pidTurn.init(TURN_KP, TURN_KI, TURN_KD, TURN_OUT_MIN, TURN_OUT_MAX);

  motors_brake();
  resetSegment();

  Serial.println(F("Press button to start timing measurement\n"));
}

void loop() {
  if (phase == PHASE_DONE) { while (1) {} }

  updateGyro();

  if (phase == PHASE_IDLE) {
    if (readButtonPressedEdge()) {
      Serial.println(F("\n>>> STARTING SEQUENCE <<<\n"));
      phase = PHASE_EXECUTING;
      currentMoveIndex = 0;
      sequenceStartMs = millis();

      noInterrupts();
      encCountA = 0;
      encCountB = 0;
      interrupts();

      resetGyroHeading();

      startNextMove();
    }
    delay(5);
    return;
  }

  if (phase == PHASE_EXECUTING) {
    bool moveComplete = false;
    unsigned long now = millis();

    if ((now - moveStartMs) > MOVE_TIMEOUT_MS) {
      Serial.println(F("!!! TIMEOUT !!!"));
      moveComplete = true;
    }

    if (!moveComplete && currentMove) {
      switch (currentMove->type) {
        case MOVE_FORWARD:
        case MOVE_BACKWARD:
          moveComplete = executeLinearMove();
          break;
        case MOVE_TURN_LEFT:
        case MOVE_TURN_RIGHT:
          moveComplete = executeTurn();
          break;
      }
    }

    if (moveComplete) {
      currentMove->endTime = millis();
      currentMove->duration = currentMove->endTime - currentMove->startTime;

      Serial.print(F("  Completed in "));
      Serial.print(currentMove->duration);
      Serial.println(F(" ms\n"));

      softStop(300);
      delay(100);
      currentMoveIndex++;
      startNextMove();
    }
  }
}
