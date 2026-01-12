

#define WHEEL_DISTANCE 14

//gyroscope stuff :D
/*
   Arduino and MPU6050 Accelerometer and Gyroscope Sensor Tutorial
   by Dejan, https://howtomechatronics.com
*/
#include <Wire.h>

// MPU6050 I2C address
const int MPU = 0x68;

// Variables to store raw accelerometer and gyroscope data
float AccX, AccY, AccZ;
float GyroX, GyroY, GyroZ;

// Variables to store calculated angles
float accAngleX, accAngleY;
float gyroAngleX = 0.0, gyroAngleY = 0.0, yaw = 0.0;
float roll, pitch;

// Calibration error variables
float AccErrorX = 0.0, AccErrorY = 0.0;
float GyroErrorX = 0.0, GyroErrorY = 0.0, GyroErrorZ = 0.0;

// Time variables for integration
float elapsedTime, currentTime, previousTime;

// Counter for calibration
int c = 0;

//INPUTS
String moves = "1r1";
const int givenTime = 10;
const int power = 2;
// Parameters
const int drive_distance[3] = {47, 44, 44};
const int initial_distance[3] = {34, 30, 26};
const int final_move[3] = {9, 6, 6};
const int turn_speed = 110;
const float turn_time = 0.69; //should get a more accurate number
const float init_time[3] = {2.93, 2.01, 1.42};
const float drive_time[3] = {1.86, 1.35, 1.95};
const float finish_time[3] = {1.09, 0.83, 0.69};
const float motor_power[3] = {110, 150, 200}; // 0-255
const int left_deg_fix = 12;
const int right_deg_fix = 9;
const int motor_offset = 10;
const int motor_offset_turn = 5; // Diff. when driving straight
const int wheel_d = 65; // Wheel diameter (mm)
const float wheel_c = PI * wheel_d; // Wheel circumference (mm)
const int counts_per_rev = 294; // (4 pairs N-S) * (48:1 gearbox) * (2 falling/rising edges) = 384
const int turnCalibration = 10;

const int enc_l_pin = 2; // Motor A
const int enc_r_pin = 3; // Motor B
const int pwma_pin = 6;
const int ain1_pin = 13;
const int ain2_pin = 12;
const int pwmb_pin = 11;
const int bin1_pin = 8;
const int bin2_pin = 7;
const int stby_pin = 10;

// Globals
volatile unsigned long enc_l = 0;
volatile unsigned long enc_r = 0;

int last_button_val = LOW;
int startMillis = 0;
float remainingTimeNeeded = 0;
int currentYaw = 0;

void setup() {

  // Debug
  Serial.begin(9600);

  // Set up pins
  pinMode(enc_l_pin, INPUT_PULLUP);
  pinMode(enc_r_pin, INPUT_PULLUP);
  pinMode(pwma_pin, OUTPUT);
  pinMode(ain1_pin, OUTPUT);
  pinMode(ain2_pin, OUTPUT);
  pinMode(pwmb_pin, OUTPUT);
  pinMode(bin1_pin, OUTPUT);
  pinMode(bin2_pin, OUTPUT);
  pinMode(stby_pin, OUTPUT);

  // Set up interrupts
  attachInterrupt(digitalPinToInterrupt(enc_l_pin), countLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(enc_r_pin), countRight, CHANGE);

  //gyroscope  
  // Initialize I2C communication
  Wire.begin();
  
  // Wake up the MPU6050 by writing 0 to the power management register
  Wire.beginTransmission(MPU);
  Wire.write(0x6B); // Power management register
  Wire.write(0x00); // Set to zero to wake up the MPU6050
  Wire.endTransmission(true);
  
  /*
  // Optional: Configure Accelerometer and Gyroscope Sensitivity
  // Uncomment and adjust if you need different sensitivity settings
  
  // Configure Accelerometer Sensitivity - Full Scale Range (default +/- 2g)
  Wire.beginTransmission(MPU);
  Wire.write(0x1C); // ACCEL_CONFIG register
  Wire.write(0x10); // Set to +/- 8g
  Wire.endTransmission(true);
  
  // Configure Gyroscope Sensitivity - Full Scale Range (default +/- 250deg/s)
  Wire.beginTransmission(MPU);
  Wire.write(0x1B); // GYRO_CONFIG register
  Wire.write(0x10); // Set to +/- 1000deg/s
  Wire.endTransmission(true);
  
  delay(20);
  */
  
  // Perform calibration to determine sensor biases
  calculate_IMU_error();
  
  // Initialize time variables
  previousTime = millis();
  
  // Initialize angles to zero
  gyroAngleX = 0.0;
  gyroAngleY = 0.0;
  yaw = 0.0;
}

void run() {
  Serial.print("running");
    startMillis = millis();
  remainingTimeNeeded = calculateMoveTime(moves, power);
  delay(1000);
  enableMotors(true);
  traverse(moves, givenTime, power);
  // testTimes();
  // testTurns();
  // getEstimatedDelaysForMultiplePowers(moves, givenTime);
  delay(500);
}

void testTimes() {
  while(true){
    const int firstMillis = millis();
    turnLeft(90);
    Serial.println((millis()-firstMillis));
    delay(3000);
  }
}

void testTurns() {
  while(true){
    const int firstMillis = millis();
    turnRight(90);
    Serial.println((millis()-firstMillis));
    delay(3000);
    const int firstMillis2 = millis();
    turnLeft(90);
    Serial.println((millis()-firstMillis2));
    delay(3000);
  }
}

// each move takes 3500 millis
void traverse(String str, int target_time, int power) {
  for( int i = 0; i<str.length(); i++) {
    Serial.print("time left: ");
    Serial.println(getTimeLeft());
    Serial.print("time needed: ");
    Serial.println(remainingTimeNeeded);
    const char c = str[i];
    float delay_time_required = (getTimeLeft() - remainingTimeNeeded)/(str.length()-i);
    delay(1000 * delay_time_required);
    Serial.print("Still need: ");
    Serial.println(remainingTimeNeeded);
    Serial.print("Time left: ");
    Serial.println(getTimeLeft());
    switch (c) {
      case 's':
        driveStraight(initial_distance[power], power);
        remainingTimeNeeded -= init_time[power];
        break;
      case '1':
        driveStraight(drive_distance[power], power);
        remainingTimeNeeded -= drive_time[power];
        break;
      case '2':
        driveStraight(drive_distance[power] * 2, power);
        remainingTimeNeeded -= 1.8*drive_time[power];
        break;
      case '3':
        driveStraight(drive_distance[power] * 3, power);
        remainingTimeNeeded -= 2.6*drive_time[power];
        break;
      case 'l':
        turnLeft(90);
        remainingTimeNeeded -= turn_time;
        break;
      case 'r':
        turnRight(90);
        remainingTimeNeeded -= turn_time;
        break;
      case 'b':
        driveReverse(drive_distance[power], power);
        remainingTimeNeeded -= drive_time[power];
        break;
      case 'e':
        driveReverse(final_move[power], power);
        remainingTimeNeeded -= finish_time[power];
        break;
      }
  }
}

// Returns move time in seconds, without delays
float calculateMoveTime(String str, int power) {
  float time = 0.0;
  for (char c : str) {
    switch (c) {
    case 's':
      time += init_time[power];
      break;
    case '1':
      time += drive_time[power];
      break;
    case '2':
      time += 1.8*drive_time[power];
      break;
    case '3':
      time += 2.6*drive_time[power];
      break;
    case 'b':
      time += drive_time[power];
      break;
    case 'e':
      time += finish_time[power];
      break;
    case 'l':
      time += turn_time;
      break;
    case 'r':
      time += turn_time;
      break;
    }
    Serial.print("finding time: ");
    Serial.println(time);
  }
  return time;
}

void getEstimatedDelays(String str, int target_time, int power) {
  float delay_time_required = target_time - calculateMoveTime(str, power); // in seconds
  float delay_per_move = (delay_time_required / (str.length()-1)) + 0.22; // in seconds
  Serial.print("power: ");
  Serial.print(power);
  Serial.print(" --- DELAY PER MOVE: ");
  Serial.println(delay_per_move);
  // Serial.print("MOVE TIME: ");
  // Serial.println(calculateMoveTime(str, power));
}

void getEstimatedDelaysForMultiplePowers(String str, int target_time) {
  getEstimatedDelays(str, target_time, 1);
  getEstimatedDelays(str, target_time, 2);
  getEstimatedDelays(str, target_time, 3);
}

void loop() {
  int current_button_val = digitalRead(4);
  readAngle();
  Serial.println(yaw);
  if (last_button_val == LOW && current_button_val == HIGH)
  {
    Serial.println("RUNNING");
    run();
  }
  last_button_val = current_button_val;
}

void turnRight(float deg) {

  const float startYaw = currentYaw;

  unsigned long num_ticks_l;
  unsigned long num_ticks_r;

  // Set initial motor power
  int power_l = turn_speed;
  int power_r = -1 * turn_speed;

  // Used to determine which way to turn to adjust
  unsigned long diff_l;
  unsigned long diff_r;

  // Reset encoder counts
  enc_l = 0;
  enc_r = 0;

  // Remember previous encoder counts
  unsigned long enc_l_prev = enc_l;
  unsigned long enc_r_prev = enc_r;

  // Calculate target number of ticks
  float dist = WHEEL_DISTANCE * PI * (deg-right_deg_fix) / 360;
  float num_rev = (dist * 10) / wheel_c; // Convert to mm
  unsigned long target_count = num_rev * counts_per_rev;
  drive(255, -255);
  delay(2);
  // Drive until one of the encoders reaches desired count
  while ( currentYaw > (startYaw - deg + turnCalibration) ) {
    readAngle();
    // Sample number of encoder ticks
    num_ticks_l = enc_l;
    num_ticks_r = enc_r;

    // Print out current number of ticks

    // Drive
    drive(power_l, power_r);

    // Number of ticks counted since last time
    diff_l = num_ticks_l - enc_l_prev;
    diff_r = num_ticks_r - enc_r_prev;

    // Store current tick counter for next time
    enc_l_prev = num_ticks_l;
    enc_r_prev = num_ticks_r;

    // If left is faster, slow it down and speed up right
    if ( diff_l > diff_r ) {
      power_l -= motor_offset_turn;
      power_r -= motor_offset_turn;
    }

    // If right is faster, slow it down and speed up left
    if ( diff_l < diff_r ) {
      power_l += motor_offset_turn;
      power_r += motor_offset_turn;
    }

    // Brief pause to let motors respond
    delay(5);
  }

  //drive(-255, 255);
  //delay(10);
  // Brake
  brake();
}

void turnLeft(float deg) {
  const float startYaw = currentYaw;
  unsigned long num_ticks_l;
  unsigned long num_ticks_r;

  // Set initial motor power
  int power_l = -1 * turn_speed;
  int power_r = turn_speed;

  // Used to determine which way to turn to adjust
  unsigned long diff_l;
  unsigned long diff_r;

  // Reset encoder counts
  enc_l = 0;
  enc_r = 0;

  // Remember previous encoder counts
  unsigned long enc_l_prev = enc_l;
  unsigned long enc_r_prev = enc_r;

  // Calculate target number of ticks
  float dist = WHEEL_DISTANCE * PI * (deg-left_deg_fix) / 360;
  float num_rev = (dist * 10) / wheel_c; // Convert to mm
  unsigned long target_count = num_rev * counts_per_rev;
  drive(-255, 255);
  delay(2);

  // Drive until one of the encoders reaches desired count
  while ( currentYaw < (startYaw + deg - turnCalibration) ) {
    readAngle();
    // Sample number of encoder ticks
    num_ticks_l = enc_l;
    num_ticks_r = enc_r;

    // Drive
    drive(power_l, power_r);

    // Number of ticks counted since last time
    diff_l = num_ticks_l - enc_l_prev;
    diff_r = num_ticks_r - enc_r_prev;

    // Store current tick counter for next time
    enc_l_prev = num_ticks_l;
    enc_r_prev = num_ticks_r;

    // If left is faster, slow it down and speed up right
    if ( diff_l > diff_r ) {
      power_l += motor_offset_turn;
      power_r += motor_offset_turn;
    }

    // If right is faster, slow it down and speed up left
    if ( diff_l < diff_r ) {
      power_l -= motor_offset_turn;
      power_r -= motor_offset_turn;
    }

    // Brief pause to let motors respond
    delay(5);
  }

// Brake
  brake();
}

void enableMotors(boolean en) {
  if ( en ) {
    digitalWrite(stby_pin, HIGH);
  } else {
    digitalWrite(stby_pin, LOW);
  }
}

void driveStraight(float dist, int power) {

  unsigned long num_ticks_l;
  unsigned long num_ticks_r;

  // Set initial motor power
  int power_l = motor_power[power];
  int power_r = motor_power[power];

  // Used to determine which way to turn to adjust
  unsigned long diff_l;
  unsigned long diff_r;

  // Reset encoder counts
  enc_l = 0;
  enc_r = 0;

  // Remember previous encoder counts
  unsigned long enc_l_prev = enc_l;
  unsigned long enc_r_prev = enc_r;

  // Calculate target number of ticks
  float num_rev = (dist * 10) / wheel_c; // Convert to mm
  unsigned long target_count = num_rev * counts_per_rev;

  drive(200, 240);
  delay(5);

  // Drive until one of the encoders reaches desired count
  while ( (enc_l < target_count) && (enc_r < target_count) ) {

    // Sample number of encoder ticks
    num_ticks_l = enc_l;
    num_ticks_r = enc_r;

    // Drive
    drive(power_l, power_r);

    // Number of ticks counted since last time
    diff_l = num_ticks_l - enc_l_prev;
    diff_r = num_ticks_r - enc_r_prev;

    // Store current tick counter for next time
    enc_l_prev = num_ticks_l;
    enc_r_prev = num_ticks_r;

    // If left is faster, slow it down and speed up right
    if ( diff_l > diff_r ) {
      power_l -= motor_offset;
      power_r += motor_offset;
    }

    // If right is faster, slow it down and speed up left
    if ( diff_l < diff_r ) {
      power_l += motor_offset;
      power_r -= motor_offset;
    }

    // Brief pause to let motors respond
    delay(5);
  }

// Brake
  brake();
}

void driveReverse(float dist, int power) {

  unsigned long num_ticks_l;
  unsigned long num_ticks_r;

  // Set initial motor power
  int power_l = -1 * motor_power[power];
  int power_r = -1 * motor_power[power];

  // Used to determine which way to turn to adjust
  unsigned long diff_l;
  unsigned long diff_r;

  // Reset encoder counts
  enc_l = 0;
  enc_r = 0;

  // Remember previous encoder counts
  unsigned long enc_l_prev = enc_l;
  unsigned long enc_r_prev = enc_r;

  // Calculate target number of ticks
  float num_rev = (dist * 10) / wheel_c; // Convert to mm
  unsigned long target_count = num_rev * counts_per_rev;

  drive(-255, -255);
  delay(5);

  // Drive until one of the encoders reaches desired count
  while ( (enc_l < target_count) && (enc_r < target_count) ) {

    // Sample number of encoder ticks
    num_ticks_l = enc_l;
    num_ticks_r = enc_r;

    // Drive
    drive(power_l, power_r);

    // Number of ticks counted since last time
    diff_l = num_ticks_l - enc_l_prev;
    diff_r = num_ticks_r - enc_r_prev;

    // Store current tick counter for next time
    enc_l_prev = num_ticks_l;
    enc_r_prev = num_ticks_r;

    // If left is faster, slow it down and speed up right
    if ( diff_l > diff_r ) {
      power_l += motor_offset;
      power_r -= motor_offset;
    }

    // If right is faster, slow it down and speed up left
    if ( diff_l < diff_r ) {
      power_l -= motor_offset;
      power_r += motor_offset;
    }

    // Brief pause to let motors respond
    delay(5);
  }

// Brake
  brake();
}

void drive(int power_a, int power_b) {

  // Constrain power to between -255 and 255
  power_a = constrain(power_a, -255, 255);
  power_b = constrain(power_b, -255, 255);

  // Left motor direction
  if ( power_a < 0 ) {
    digitalWrite(ain1_pin, HIGH);
    digitalWrite(ain2_pin, LOW);
  } else {
    digitalWrite(ain1_pin, LOW);
    digitalWrite(ain2_pin, HIGH);
  }

  // Right motor direction
  if ( power_b < 0 ) {
    digitalWrite(bin1_pin, HIGH);
    digitalWrite(bin2_pin, LOW);
  } else {
    digitalWrite(bin1_pin, LOW);
    digitalWrite(bin2_pin, HIGH);
  }

  // Set speed
  analogWrite(pwma_pin, abs(power_a));
  analogWrite(pwmb_pin, abs(power_b));
}

void brake() {
  digitalWrite(ain1_pin, HIGH);
  digitalWrite(ain2_pin, HIGH);
  digitalWrite(bin1_pin, HIGH);
  digitalWrite(bin2_pin, HIGH);
  analogWrite(pwma_pin, 0);
  analogWrite(pwmb_pin, 0);
}

void countLeft() {
  enc_l++;
}

void countRight() {
  enc_r++;
}

float getTimeLeft() {
  return (float)(givenTime - (millis() - startMillis) / 1000.0);  // in seconds
}

void calculate_IMU_error() {
  Serial.println("Calibrating MPU6050. Please wait...");

  // === Calibrate Accelerometer === //
  for (c = 0; c < 200; c++) {
    // Read accelerometer data
    Wire.beginTransmission(MPU);
    Wire.write(0x3B); // ACCEL_XOUT_H
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 6, true);
    
    AccX = (Wire.read() << 8 | Wire.read()) / 16384.0; // X-axis
    AccY = (Wire.read() << 8 | Wire.read()) / 16384.0; // Y-axis
    AccZ = (Wire.read() << 8 | Wire.read()) / 16384.0; // Z-axis
    
    // Calculate accelerometer angles
    float tempAccAngleX = atan(AccY / sqrt(pow(AccX, 2) + pow(AccZ, 2))) * 180 / PI;
    float tempAccAngleY = atan(-AccX / sqrt(pow(AccY, 2) + pow(AccZ, 2))) * 180 / PI;
    
    // Sum the angles for averaging
    AccErrorX += tempAccAngleX;
    AccErrorY += tempAccAngleY;
    
    delay(5); // Small delay between readings
  }
  
  // Calculate average accelerometer errors
  AccErrorX /= 200.0;
  AccErrorY /= 200.0;
  
  // Reset counter
  c = 0;
  
  // === Calibrate Gyroscope === //
  for (c = 0; c < 200; c++) {
    // Read gyroscope data
    Wire.beginTransmission(MPU);
    Wire.write(0x43); // GYRO_XOUT_H
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 6, true);
    
    GyroX = (Wire.read() << 8 | Wire.read()) / 131.0; // X-axis
    GyroY = (Wire.read() << 8 | Wire.read()) / 131.0; // Y-axis
    GyroZ = (Wire.read() << 8 | Wire.read()) / 131.0; // Z-axis
    
    // Sum the gyroscope readings for averaging
    GyroErrorX += GyroX;
    GyroErrorY += GyroY;
    GyroErrorZ += GyroZ;
    
    delay(5); // Small delay between readings
  }
  
  // Calculate average gyroscope errors
  GyroErrorX /= 200.0;
  GyroErrorY /= 200.0;
  GyroErrorZ /= 200.0;
  
  // === Print Calibration Errors === //
  Serial.print("Calibration Complete.\n");
  Serial.print("AccErrorX: ");
  Serial.println(AccErrorX, 2);
  Serial.print("AccErrorY: ");
  Serial.println(AccErrorY, 2);
  Serial.print("GyroErrorX: ");
  Serial.println(GyroErrorX, 2);
  Serial.print("GyroErrorY: ");
  Serial.println(GyroErrorY, 2);
  Serial.print("GyroErrorZ: ");
  Serial.println(GyroErrorZ, 2);
  
  // Delay before starting the main loop
  delay(1000);
}

void readAngle() {
  // === Read Accelerometer Data === //
  Wire.beginTransmission(MPU);
  Wire.write(0x3B); // Starting register for accelerometer data (ACCEL_XOUT_H)
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 6, true); // Request 6 bytes (AccX, AccY, AccZ)
  
  // Combine high and low bytes and scale to g's
  AccX = (Wire.read() << 8 | Wire.read()) / 16384.0; // X-axis
  AccY = (Wire.read() << 8 | Wire.read()) / 16384.0; // Y-axis
  AccZ = (Wire.read() << 8 | Wire.read()) / 16384.0; // Z-axis
  
  // === Calculate Accelerometer Angles (Roll and Pitch) === //
  accAngleX = (atan(AccY / sqrt(pow(AccX, 2) + pow(AccZ, 2))) * 180 / PI) - AccErrorX;
  accAngleY = (atan(-AccX / sqrt(pow(AccY, 2) + pow(AccZ, 2))) * 180 / PI) - AccErrorY;
  
  // === Read Gyroscope Data === //
  previousTime = currentTime;        // Store the previous time
  currentTime = millis();            // Get the current time in milliseconds
  elapsedTime = (currentTime - previousTime) / 1000.0; // Calculate elapsed time in seconds
  
  Wire.beginTransmission(MPU);
  Wire.write(0x43); // Starting register for gyroscope data (GYRO_XOUT_H)
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 6, true); // Request 6 bytes (GyroX, GyroY, GyroZ)
  
  // Combine high and low bytes and scale to degrees per second
  GyroX = (Wire.read() << 8 | Wire.read()) / 131.0; // X-axis
  GyroY = (Wire.read() << 8 | Wire.read()) / 131.0; // Y-axis
  GyroZ = (Wire.read() << 8 | Wire.read()) / 131.0; // Z-axis
  
  // === Apply Calibration Offsets === //
  GyroX = GyroX - GyroErrorX;
  GyroY = GyroY - GyroErrorY;
  GyroZ = GyroZ - GyroErrorZ;
  
  // === Integrate Gyroscope Data to Get Angles === //
  gyroAngleX += GyroX * elapsedTime; // Integration to get roll
  gyroAngleY += GyroY * elapsedTime; // Integration to get pitch
  yaw += GyroZ * elapsedTime;        // Integration to get yaw
  
  // === Output the Angles === //
  // Serial.print(roll, 2);   // Roll angle with 2 decimal places
  // Serial.print("/");
  // Serial.print(pitch, 2);  // Pitch angle with 2 decimal places
  // Serial.print("/");
  // Serial.println(yaw, 2);  // Yaw angle with 2 decimal places
  currentYaw = yaw;
}