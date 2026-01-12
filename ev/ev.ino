#include <AFMotor.h>

AF_DCMotor motor1(1, MOTOR12_64KHZ);

void setup() {
  Serial.begin(9600);
  Serial.print("EHELLOOO");
  motor1.setSpeed(255);
  motor1.run(FORWARD);
  delay(1000);
  motor1.run(RELEASE);
}

void loop() {
  // ...
}
