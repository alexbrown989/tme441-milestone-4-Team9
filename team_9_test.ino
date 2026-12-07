
#include <Servo.h>
#include <Stepper.h>

// Initialize motors using our actual wiring.
Servo svm;
Stepper stm(2048, A0, A2, A1, A3);

void setup() {
  Serial.begin(115200);
  stm.setSpeed(10);

  Serial.println("[ = Servo 0 degrees");
  Serial.println("] = Servo 180 degrees");
  Serial.println("n = Servo center");
  Serial.println("s = Servo sweep");
  Serial.println("+ = Stepper forward");
  Serial.println("- = Stepper reverse");
  Serial.println("t = Stepper test");
  Serial.println("x = Release stepper");
}

// Move servo directly to commanded position.
void moveServo(int angle) {
  if (!svm.attached()) {
    svm.attach(A8, 500, 2500);
  }

  svm.write(angle);
  Serial.print("Servo command: ");
  Serial.println(angle);
}

// Release stepper motor coils.
void releaseStepper() {
  digitalWrite(A0, LOW);
  digitalWrite(A1, LOW);
  digitalWrite(A2, LOW);
  digitalWrite(A3, LOW);
}

void loop() {
  if (!Serial.available()) return;

  switch (Serial.read()) {
    case '[':
      moveServo(0);
      break;

    case ']':
      moveServo(180);
      break;

    case 'n':
      moveServo(90);
      break;

    case 's':
      moveServo(0);
      delay(1000);
      moveServo(180);
      delay(1000);
      moveServo(0);
      break;

    case '+':
      stm.step(2048);
      break;

    case '-':
      stm.step(-2048);
      break;

    case 't':
      stm.step(2048);
      delay(1000);
      stm.step(-2048);
      break;

    case 'x':
      releaseStepper();
      break;
  }
}
