// -------------------- Pin Definitions --------------------
#define FB_DIR     2
#define FB_STEP    3
#define FB_SLEEP   6   // Sleep pin for FB driver

#define LR_DIR     4
#define LR_STEP    5
#define LR_SLEEP   7   // Sleep pin for LR driver

#define SWITCH_1   12

// -------------------- Motor and Wheel Constants --------------------
#define STEPS_PER_REV 333  // Standard stepper motor steps per revolution

// Without microstepping the effective steps equal the full steps per revolution.
#define EFFECTIVE_STEPS_LR STEPS_PER_REV
#define EFFECTIVE_STEPS_FB STEPS_PER_REV

// Wheel Diameters (in millimeters)
#define WHEEL_DIAM_LR 72.0  // mm (Left/Right movement)
#define WHEEL_DIAM_FB 96.0  // mm (Forward/Backward movement)

// -------------------- Distance Calculation --------------------
#define PI 3.141592653589793
#define DISTANCE_PER_REV_LR (PI * WHEEL_DIAM_LR / 1000.0)  // meters per full revolution (LR)
#define DISTANCE_PER_REV_FB (PI * WHEEL_DIAM_FB / 1000.0)  // meters per full revolution (FB)

#define DISTANCE_PER_STEP_LR (DISTANCE_PER_REV_LR / EFFECTIVE_STEPS_LR)
#define DISTANCE_PER_STEP_FB (DISTANCE_PER_REV_FB / EFFECTIVE_STEPS_FB)

// Steps required for 0.5 meters
#define STEPS_FOR_05M_LR (0.5 / DISTANCE_PER_STEP_LR)
#define STEPS_FOR_05M_FB (0.5 / DISTANCE_PER_STEP_FB)

// Predefined movement timings and sequence
float FBMoveTime = 3499;  // millis
float LRMoveTime = 3544;  // millis
float STime = 2577;
float ETime = 769;
float QTime = 2000;
float TwoTime = 6569;
float ThreeTime = 9638;
float FourTime = 12706;
float RLTwoTime = 6425;
float RLThreeTime = 9950;

// f1- 1, f2- 2, f3- 3, f4- 4, b1- b, b2- 0, b3- 9, b4- 8, l1 - l, l2 - p, l3 - o, r1 - r, r2 - i, r3 - u, 
//start (0.7) - s, end (0.2 b) e
//start w/o barriers, no end - q
String predefinedSequence = "s2p0l3oe";
float givenTime = 61000;  // millis

// -------------------- Setup --------------------
void setup() {
  Serial.begin(9600);
  Serial.println("Robot waiting for button press...");

  // Configure motor pins as OUTPUT
  pinMode(LR_DIR, OUTPUT);
  pinMode(LR_STEP, OUTPUT);
  pinMode(FB_DIR, OUTPUT);
  pinMode(FB_STEP, OUTPUT);

  // Configure sleep pins as OUTPUT and set to sleep (LOW)
  pinMode(FB_SLEEP, OUTPUT);
  pinMode(LR_SLEEP, OUTPUT);
  digitalWrite(FB_SLEEP, LOW);  // Sleep FB driver initially
  digitalWrite(LR_SLEEP, LOW);  // Sleep LR driver initially

  // Configure button as INPUT with pull-up resistor
  pinMode(SWITCH_1, INPUT_PULLUP);
}

// -------------------- Stepper Motor Movement --------------------
// Added speedMultiplier parameter. Higher multiplier -> slower speed.
void moveStepper(int stepPin, int dirPin, long steps, bool direction, float speedMultiplier) {
  digitalWrite(dirPin, direction ? HIGH : LOW);

  // Original delays (in microseconds)
  int baseMinDelay = 3000;  // slowest speed
  int baseMaxDelay = 2000;  // fastest speed

  // Define acceleration and deceleration steps
  long accelSteps = 200;
  long decelSteps = 100;
  // long accelSteps = 0;
  // long decelSteps = 0;

  if (steps < 300) {
    accelSteps = steps * 2 / 3;
    decelSteps = steps / 3;
  }

  long remainSteps = steps - (accelSteps + decelSteps);
  if (remainSteps < 0) {
    remainSteps = 0;
  }

  for (long i = 0; i < steps; i++) {
    float stepDelay;

    // Acceleration phase
    if (i < accelSteps) {
      float ratio = (float)i / accelSteps;
      stepDelay = baseMinDelay - (baseMinDelay - baseMaxDelay) * ratio;
    }
    // Constant speed phase
    else if (i < (accelSteps + remainSteps)) {
      stepDelay = baseMaxDelay;
    }
    // Deceleration phase
    else {
      long decelIndex = i - (accelSteps + remainSteps);
      float ratio = (float)decelIndex / decelSteps;
      stepDelay = baseMaxDelay + (baseMinDelay - baseMaxDelay) * ratio;
    }

    // Multiply the computed delay by the speed multiplier.
    stepDelay *= speedMultiplier;

    // Output step pulse
    digitalWrite(stepPin, HIGH);
    delayMicroseconds((int)stepDelay);
    digitalWrite(stepPin, LOW);
    delayMicroseconds((int)stepDelay);
  }
}

// -------------------- Execute Move --------------------
void executeMove(char move) {
  Serial.print("Executing move: ");
  Serial.println(move);
  Serial.print("START TIME: ");
  Serial.println(millis());
  const float startTime = millis();

  // Determine which driver to wake based on move command.
  // FB moves: f, b, 4, 3, 2, 0, 9, 8, s
  // LR moves: l, r, i, u, p, o
  bool isFBMove = false;
  bool isLRMove = false;
  float speedMultiplier = 1.0;  // default value

  switch (move) {
    case 's':
    case 'f':
    case 'e':
    case '4':
    case '3':
    case '2':
    case 'b':
    case '0':
    case '9':
    case '8':
    case 'q':
      isFBMove = true;
      speedMultiplier = 1.375;  // slower moves for FB (higher delay)
      break;
    case 'l':
    case 'r':
    case 'i':
    case 'u':
    case 'p':
    case 'o':
      isLRMove = true;
      speedMultiplier = 1.075;  // faster moves for LR (lower delay)
      break;
    default:
      Serial.println("Invalid move command!");
      return;
  }

  // Wake up the appropriate driver(s)
  if (isFBMove) {
    digitalWrite(FB_SLEEP, HIGH);  // Wake FB driver
  }
  if (isLRMove) {
    digitalWrite(LR_SLEEP, HIGH);  // Wake LR driver
  }

  // Execute the move using the speedMultiplier
  switch (move) {
    case 's':
      moveStepper(FB_STEP, FB_DIR, (long)(STEPS_FOR_05M_FB * 0.7), HIGH, speedMultiplier);
      break;
    case 'q':
      moveStepper(FB_STEP, FB_DIR, (long)(STEPS_FOR_05M_FB * 0.5), HIGH, speedMultiplier);
      break;
    case 'f':  // Forward
      moveStepper(FB_STEP, FB_DIR, (long)STEPS_FOR_05M_FB, HIGH, speedMultiplier);
      break;
    case '4':
      moveStepper(FB_STEP, FB_DIR, (long)(STEPS_FOR_05M_FB * 4), HIGH, speedMultiplier);
      break;
    case '3':
      moveStepper(FB_STEP, FB_DIR, (long)(STEPS_FOR_05M_FB * 3), HIGH, speedMultiplier);
      break;
    case '2':
      moveStepper(FB_STEP, FB_DIR, (long)(STEPS_FOR_05M_FB * 2), HIGH, speedMultiplier);
      break;
    case 'b':  // Backward
      moveStepper(FB_STEP, FB_DIR, (long)STEPS_FOR_05M_FB, LOW, speedMultiplier);
      break;
    case 'e':  // Backward
      moveStepper(FB_STEP, FB_DIR, (long)(STEPS_FOR_05M_FB * 0.2), LOW, speedMultiplier);
      break;
    case '0':
      moveStepper(FB_STEP, FB_DIR, (long)(STEPS_FOR_05M_FB * 2), LOW, speedMultiplier);
      break;
    case '9':
      moveStepper(FB_STEP, FB_DIR, (long)(STEPS_FOR_05M_FB * 3), LOW, speedMultiplier);
      break;
    case '8':
      moveStepper(FB_STEP, FB_DIR, (long)(STEPS_FOR_05M_FB * 2), LOW, speedMultiplier);
      break;
    case 'r':  // Right
      moveStepper(LR_STEP, LR_DIR, (long)STEPS_FOR_05M_LR, LOW, speedMultiplier);
      break;
    case 'p':  // Right extra
      moveStepper(LR_STEP, LR_DIR, (long)(STEPS_FOR_05M_LR * 1.9), LOW, speedMultiplier);
      break;
    case 'o':  // Right extra more
      moveStepper(LR_STEP, LR_DIR, (long)(STEPS_FOR_05M_LR * 3), LOW, speedMultiplier);
      break;
    case 'l':  // Left
      moveStepper(LR_STEP, LR_DIR, (long)STEPS_FOR_05M_LR, HIGH, speedMultiplier);
      break;
    case 'i':  // Left extra
      moveStepper(LR_STEP, LR_DIR, (long)(STEPS_FOR_05M_LR * 2), HIGH, speedMultiplier);
      break;
    case 'u':  // Left extra more
      moveStepper(LR_STEP, LR_DIR, (long)(STEPS_FOR_05M_LR * 3), HIGH, speedMultiplier);
      break;
  }

  // Put the drivers back to sleep after the move
  if (isFBMove) {
    digitalWrite(FB_SLEEP, LOW);  // Sleep FB driver
  }
  if (isLRMove) {
    digitalWrite(LR_SLEEP, LOW);  // Sleep LR driver
  }

  Serial.print("END TIME: ");
  Serial.println(millis());
  Serial.print("TIME TAKEN: ");
  Serial.println(millis() - startTime);
}

// -------------------- Wait for Button Press --------------------
void waitForButtonPress() {
  Serial.println("Waiting for button press...");
  // Wait until the button is pressed (active LOW)
  while (digitalRead(SWITCH_1) == HIGH) {
    delay(50);
  }
  Serial.println("Button released.");
}

// -------------------- Delay Between Moves --------------------
void delayBetweenMoves(String movesLeft, float timeLeft) {
  const float delayTime = computeDelay(movesLeft, timeLeft);
  delay(delayTime);
}

long computeTotalStepsForSequence(const String &seq) {
  long total = 0;
  for (int i = 0; i < seq.length(); i++) {
    char c = seq[i];
    if (c == 'f' || c == 'b') {
      total += FBMoveTime;
    } else if (c == 'l' || c == 'r') {
      total += LRMoveTime;
    } else if (c == 's') {
      total += STime;
    } else if (c == '2' || c == '0') {
      total += TwoTime;
    } else if (c == '3' || c == '9') {
      total += ThreeTime;
    } else if (c == '4' || c == '8') {
      total += FourTime;
    } else if (c == 'i' || c == 'p') {
      total += RLTwoTime;
    } else if (c == 'u' || c == 'o') {
      total += RLThreeTime;
    }
  }
  return total;
}

long computeDelay(String movesLeft, float timeLeft) {
  float totalMoveTimeLeft = computeTotalStepsForSequence(movesLeft);
  const float delayTime = (timeLeft - totalMoveTimeLeft) / movesLeft.length();

  Serial.println(delayTime);
  Serial.println(movesLeft);
  Serial.println(timeLeft);
  if (delayTime > 3) {
    return 3;
  }
  if (delayTime < 0.5) {
    return 0.5;
  }
  return delayTime;
}

// -------------------- Main Loop --------------------
void loop() {
  waitForButtonPress();
  Serial.println("Executing movement sequence...");
  float timeLeft = givenTime;
  float startMillis = millis();

  for (int i = 0; i < predefinedSequence.length(); i++) {
    executeMove(predefinedSequence[i]);
    String movesLeft = predefinedSequence.substring(i + 1);
    Serial.println(givenTime);
    Serial.println(startMillis);
    Serial.println(millis());
    Serial.println("_______");
    timeLeft = givenTime + startMillis - millis();
    delayBetweenMoves(movesLeft, timeLeft);
  }
  Serial.println("Movement sequence complete.");
}
