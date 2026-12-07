
#include <Stepper.h>
#include <Servo.h>

// ============ CHANGE THESE VARIABLES ============

const int STEPPER_RPM = 15;    // Speed (start with 10-15 RPM)
const int STEPPER_STEPS = 128; // Rotation distance in steps

const int SERVO_START = 90;    // Starting angle (0-180)
const int SERVO_END = 100;     // Ending angle (0-180)

const int WAIT_MS = 1000;      // Wait between movements (ms)

// ============ MOTOR CONNECTIONS ============

Stepper stm(2048, A0, A2, A1, A3);
Servo svm;

void setup() {
  Serial.begin(115200);
  stm.setSpeed(STEPPER_RPM);

  Serial.println("t = Stepper test");
  Serial.println("s = Servo test");
}

void loop() {
  if (!Serial.available()) return;
  char command = Serial.read();

  // Test stepper forward and backward.
  if (command == 't') {
    stm.step(STEPPER_STEPS);
    delay(WAIT_MS);
    stm.step(-STEPPER_STEPS);
  }

  // Test servo between two angles.
  if (command == 's') {
    if (!svm.attached()) svm.attach(A8, 500, 2500);

    svm.write(SERVO_START);
    delay(WAIT_MS);
    svm.write(SERVO_END);
    delay(WAIT_MS);
    svm.write(SERVO_START);
  }
}
