/* Adapted from Team 9 M2 driving.ino: same wheel geometry and encoder control,
 * with the original M2 acceleration and deceleration profile.
 */
// Requested encoder speeds (ticks/sec) and acceleration/deceleration settings.
const long MAX_SPEED_TICKS = DRIVE_SPEED_TICKS;
const long MIN_SPEED_TICKS = 180L;
const long ACCEL_STEP_TICKS = 30L;
const long RAMP_DOWN_TICKS = 1500L;
const unsigned long MOVEMENT_TIMEOUT_MS = 60000UL;
const unsigned long NO_PROGRESS_TIMEOUT_MS = 3000UL;
long driveSpeedLimit = MAX_SPEED_TICKS; // Normal driving speed, including manual tests.

/** Brake both wheels and update dead reckoning. */
void stopDriving() {
  motorHalt(LMOTOR); motorHalt(RMOTOR);
  updateOdometry(); resetPID();
}

/** Select a speed that respects both acceleration and braking limits.
 * @param remaining Encoder ticks still needed to reach the target.
 * @param accelSpeed Current acceleration-limited speed in ticks/sec.
 * @return Nonnegative requested speed in ticks/sec.
 */
long profiledSpeed(long remaining, long accelSpeed) {
  if (remaining <= 0) return 0;
  const long decelSpeed = remaining >= RAMP_DOWN_TICKS ? driveSpeedLimit :
    MIN_SPEED_TICKS + (driveSpeedLimit - MIN_SPEED_TICKS) * remaining / RAMP_DOWN_TICKS;
  return min(accelSpeed, decelSpeed);
}

/** Move the wheels independently using encoder feedback.
 * @param leftCm Signed left wheel travel in cm.
 * @param rightCm Signed right wheel travel in cm.
 * @return True on completion; false on timeout or encoder stall.
 */
bool moveWheels(float leftCm, float rightCm) {
  stopDriving();
  if (!isfinite(leftCm) || !isfinite(rightCm) || fabsf(leftCm) > 300 || fabsf(rightCm) > 300) return false;
  // Convert the requested physical distance to an encoder count.
  const float ticksPerCm = ENCODER_TICKS_PER_WHEEL_REV / (PI * WHEEL_DIAMETER_CM);
  const long targetL = lroundf(fabsf(leftCm) * ticksPerCm);
  const long targetR = lroundf(fabsf(rightCm) * ticksPerCm);
  const int dirL = leftCm < 0 ? -1 : 1, dirR = rightCm < 0 ? -1 : 1;
  const long startL = enc_l.read(), startR = enc_r.read();
  const unsigned long start = millis();
  unsigned long progressTimeL = start, progressTimeR = start;
  long bestL = 0, bestR = 0, accel = MIN_SPEED_TICKS;
  bool doneL = targetL == 0, doneR = targetR == 0;
  resetPID();
  // Repeatedly measure progress, update odometry and request wheel speeds.
  while (!doneL || !doneR) {
    updateOdometry();
    const unsigned long now = millis();
    const long progressL = dirL * (enc_l.read() - startL);
    const long progressR = dirR * (enc_r.read() - startR);
    if (progressL > bestL) { bestL = progressL; progressTimeL = now; }
    if (progressR > bestR) { bestR = progressR; progressTimeR = now; }
    doneL = doneL || progressL >= targetL;
    doneR = doneR || progressR >= targetR;
    if (doneL && doneR) break;
    // Brake if a wheel stalls or the overall movement takes too long.
    if (now - start >= MOVEMENT_TIMEOUT_MS ||
        (!doneL && now - progressTimeL >= NO_PROGRESS_TIMEOUT_MS) ||
        (!doneR && now - progressTimeR >= NO_PROGRESS_TIMEOUT_MS)) {
      stopDriving();
      Serial.print(F("Drive stopped. L ticks=")); Serial.print(progressL);
      Serial.print(F("/")); Serial.print(targetL);
      Serial.print(F(" R ticks=")); Serial.print(progressR);
      Serial.print(F("/")); Serial.println(targetR);
      return false;
    }
    // Ramp speed up, then reduce it as each wheel approaches its target.
    accel = min(accel + ACCEL_STEP_TICKS, driveSpeedLimit);
    const long speedL = doneL ? 0 : dirL * profiledSpeed(targetL - progressL, accel);
    const long speedR = doneR ? 0 : dirR * profiledSpeed(targetR - progressR, accel);
    updatePID(speedL, speedR, false);
    if (doneL) motorHalt(LMOTOR);
    if (doneR) motorHalt(RMOTOR);
    delay(PID_INT);
  }
  stopDriving(); delay(200); updateOdometry(); resetPID();
  return true;
}

/** Drive both wheels the same distance.
 * @param distanceCm Signed distance in cm; positive is forward.
 * @return True on completion; false if movement fails.
 */
bool driveDistance(float distanceCm) { return moveWheels(distanceCm, distanceCm); }

/** Turn about the chassis center using opposite wheel travel.
 * @param angleDegrees Signed rotation; positive is counterclockwise.
 * @return True on completion; false if movement fails.
 */
bool rotateCCW(float angleDegrees) {
  const float arc = PI * TRACK_WIDTH_CM * angleDegrees / 360.0f;
  return moveWheels(-arc, arc);
}

/** Print signed encoder counts without moving the robot. */
void printEncoders() {
  Serial.print(F("Left ticks=")); Serial.print(enc_l.read());
  Serial.print(F(" Right ticks=")); Serial.println(enc_r.read());
}

/** Test both drive motors at fixed PWM, wheels lifted. Reports encoder deltas. */
void testEncoders() {
  stopDriving();
  long l = enc_l.read(), r = enc_r.read();
  motorOn(LMOTOR, ENCODER_TEST_PWM);
  motorOn(RMOTOR, ENCODER_TEST_PWM);
  delay(ENCODER_TEST_MS);
  stopDriving(); delay(200); updateOdometry(); resetPID();
  Serial.print(F("PWM test delta L=")); Serial.print(enc_l.read() - l);
  Serial.print(F(" R=")); Serial.println(enc_r.read() - r);
  invalidateMap();
}
