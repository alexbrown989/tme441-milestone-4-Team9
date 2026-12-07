/* MILESTONE 3 | Ultrasonic approach, geared claw, string/pivot lift.
 * Start with configured physical claw position, cube in front of sonar, clear floor/rear.
 * Sonar measures range, not sideways position. No camera required for M3.
 */

/** Shift sideways using two 90-degree turns. Positive cm = left. */
bool shiftSideways(float leftCm) {
  if (fabsf(leftCm) < 0.25f) return true;
  float turn = leftCm > 0 ? 90.0f : -90.0f;
  return rotateCCW(turn) && driveDistance(fabsf(leftCm)) && rotateCCW(-turn);
}

/** Drive to a sonar distance using encoder movements and fresh range readings.
 * @param targetCm Desired sonar-to-cube gap. @param measuredCm Final reading.
 * @return True if the target is reached; false on bad echo or motion failure.
 */
bool reachSonarGap(float targetCm, float &measuredCm) {
  float travel = 0, previousError = 0;
  bool moved = false;
  for (int attempt = 0; attempt < 12; ++attempt) {
    measuredCm = readSonarCm();
    if (measuredCm < 0) break;
    Serial.print(F("Sonar cm: ")); Serial.println(measuredCm, 2);
    float error = measuredCm - targetCm;
    if (fabsf(error) <= STAGING_TOL_CM) return true;
    // A missed or unchanged target after moving is not a successful approach.
    if (moved && fabsf(error) >= fabsf(previousError) - 0.25f) break;
    if (error < 0 && !ALLOW_INITIAL_RETREAT) break;
    float step = constrain(error, -MAX_APPROACH_STEP_CM, MAX_APPROACH_STEP_CM);
    if (travel + fabsf(step) > MAX_APPROACH_TRAVEL_CM) break;
    if (!driveDistance(step)) break;
    travel += fabsf(step); previousError = error; moved = true;
  }
  stopDriving();
  Serial.println(F("Sonar approach failed: check echo, clearance or drive."));
  return false;
}

/** Position the claw. Outputs: sideways shift and final straight travel (cm).
 * @return True on completed positioning, not proof of a successful grip.
 */
bool approachCube(float &shiftCm, float &finalCm) {
  shiftCm = finalCm = 0;
  stopDriving();
  if (GRIP_DEPTH_CM < 2 || STAGING_DEPTH_CM <= GRIP_DEPTH_CM + STAGING_TOL_CM ||
      fabsf(CLAW_LEFT_OFFSET_CM) > 15 || !clawStateKnown) return false;
  // Lower and open BEFORE the wheels move. Do not over-open an already open claw.
  moveServo(SERVO_DOWN); delay(SERVO_SETTLE_MS);
  if (!setClawOpen(true)) return false;
  float depth = 0;
  // If sonar already points along the claw, no offset maneuver is needed.
  if (fabsf(CLAW_LEFT_OFFSET_CM) < 0.25f) return reachSonarGap(GRIP_DEPTH_CM, depth);
  // Move to clearance before turning, even for a very close starting cube.
  if (!reachSonarGap(STAGING_DEPTH_CM, depth)) return false;
  shiftCm = -CLAW_LEFT_OFFSET_CM;
  finalCm = depth - GRIP_DEPTH_CM;
  Serial.print(F("Side shift cm (left +): ")); Serial.println(shiftCm, 2);
  if (!shiftSideways(shiftCm)) return false;
  // The sonar now points beside the cube. Finish using encoders, not its echo.
  return driveDistance(finalCm);
}

/** Test just the approach at the normal M2 speed. Return: motion success. */
bool testCubeApproach() {
  float shift, travel;
  return approachCube(shift, travel);
}

/** Execute grip, pivot lift, carry and gravity-assisted flip. Return: command
 * completion only; lift, grip, top face and damage require physical inspection.
 */
bool runCubeMission() {
  float shift, finalTravel;
  if (!approachCube(shift, finalTravel)) return false;

  Serial.println(F("GRIP: geared stepper closes claw"));
  if (!setClawOpen(false)) return false; // Maintain holding torque.
  Serial.println(F("LIFT: servo pulls string around pivot"));
  moveServo(SERVO_LIFT); delay(SERVO_SETTLE_MS);
  Serial.println(F("CARRY: backward then forward"));
  if (!driveDistance(-CARRY_DISTANCE_CM) || !driveDistance(CARRY_DISTANCE_CM)) {
    stopDriving();
    Serial.println(F("Drive failed; grip stays powered. Support cube before recovery."));
    return false;
  }
  // Same lift angle is used for gravity-assisted release. Verify it actually tips.
  Serial.println(F("FLIP: release at lift angle"));
  if (!setClawOpen(true)) return false;
  delay(FLIP_SETTLE_MS);
  // Retreat before lowering the claw so it cannot hit the placed cube.
  float retreat = finalTravel > 0 ? finalTravel : STAGING_DEPTH_CM - GRIP_DEPTH_CM;
  // Back away straight. Do not undo the lateral shift or turn toward the cube.
  if (!driveDistance(-retreat)) return false;
  moveServo(SERVO_DOWN); delay(SERVO_SETTLE_MS);
  stopDriving();
  Serial.println(F("Sequence complete. Inspect lift, flip, damage and camera visibility."));
  // Sonar is still offset from the cube; do not treat its echo as verification.
  printPose();
  return true;
}
