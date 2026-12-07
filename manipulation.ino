/* Direct actuator commands from the successful standalone test design. */

/** Command a servo angle immediately. Input: 0-180 degrees. Return: none. */
void moveServo(int angle) {
  stopDriving();
  angle = constrain(angle, 0, 180);
  if (!testServo.attached()) testServo.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
  testServo.write(angle);
  servoAngle = angle;
  Serial.print(F("Servo command (deg): ")); Serial.println(angle);
}

/** Read g followed by 1-3 digits (e.g. g135). Return: none. */
void readServoAngle() {
  int angle = 0, digits = 0;
  bool valid = true;
  unsigned long last = millis();
  while (millis() - last < 150UL) {
    if (!Serial.available()) { delay(1); continue; }
    char c = Serial.read();
    if (c == '\r' || c == '\n') break;
    if (c < '0' || c > '9' || digits == 3) { valid = false; break; }
    angle = angle * 10 + c - '0'; ++digits; last = millis();
  }
  if (valid && digits && angle <= 180) moveServo(angle);
  else Serial.println(F("Use g0 through g180, for example g135."));
}

/** Sweep directly between test endpoints. Inputs/return: none. */
void testServoMotor() {
  moveServo(SERVO_DOWN); delay(SERVO_SETTLE_MS);
  moveServo(SERVO_LIFT); delay(SERVO_SETTLE_MS);
  moveServo(SERVO_DOWN);
}

/** Release holding torque. Inputs/return: none. Support the load first. */
void releaseStepper() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

/** Move signed step count and keep coils energized to hold position. Return: none. */
void jogStepper(int steps) {
  stopDriving();
  testMotor.step(steps);
  Serial.print(F("Stepper steps commanded: ")); Serial.println(steps);
}

/** Open or close once, based on the last commanded position.
 * @param open True opens, false closes. @return False if position is unknown.
 * The stepper has no position sensor; this does not prove actual movement.
 */
bool setClawOpen(bool open) {
  if (!clawStateKnown) {
    Serial.println(F("Claw position unknown. Reset with configured physical starting position."));
    return false;
  }
  if (clawIsOpen != open) {
    jogStepper(open ? OPEN_STEPS : CLOSE_STEPS);
    clawIsOpen = open;
  }
  Serial.println(open ? F("Claw commanded OPEN") : F("Claw commanded CLOSED"));
  return true;
}

/** Test close/open from a known open position. Return: none. */
void testStepperMotor() {
  if (!setClawOpen(true) || !setClawOpen(false)) return;
  delay(500);
  setClawOpen(true);
}
