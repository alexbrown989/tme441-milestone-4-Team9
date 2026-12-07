/* Adapted from Team 9 M2 dead reckoning; retains midpoint integration. */
// X forward, Y left, heading in radians; all relative to the initial pose.

long previousLeftTicks = 0, previousRightTicks = 0;
bool odometryStarted = false;

/** Normalize heading to one revolution centered on zero.
 * @param angle Heading in radians.
 * @return Equivalent angle between -pi and pi radians.
 */
float wrapAngle(float angle) {
  while (angle > PI) angle -= 2.0f * PI;
  while (angle < -PI) angle += 2.0f * PI;
  return angle;
}

/** Define current robot center and heading as origin. */
void resetOdometry() {
  poseX = poseY = poseTheta = robot_pose.s = 0.0f;
  previousLeftTicks = enc_l.read(); previousRightTicks = enc_r.read();
  odometryStarted = true;
}

/** Integrate wheel increments into estimated chassis position and heading. */
void updateOdometry() {
  if (!odometryStarted) return;
  const long left = enc_l.read(), right = enc_r.read();
  // Translate incremental encoder counts into wheel distances in cm.
  const float cmPerTick = PI * WHEEL_DIAMETER_CM / ENCODER_TICKS_PER_WHEEL_REV;
  const float dl = (left - previousLeftTicks) * cmPerTick;
  const float dr = (right - previousRightTicks) * cmPerTick;
  previousLeftTicks = left; previousRightTicks = right;
  // Average wheel travel gives center displacement; difference gives rotation.
  const float ds = (dl + dr) / 2.0f;
  const float dt = (dr - dl) / TRACK_WIDTH_CM;
  // Midpoint heading improves the position estimate during curved motion.
  poseX += ds * cosf(poseTheta + dt / 2.0f);
  poseY += ds * sinf(poseTheta + dt / 2.0f);
  poseTheta = wrapAngle(poseTheta + dt);
  robot_pose.s += ds; // Signed center travel, as in Ford's reference.
}

/** Print estimated pose; not an independent physical measurement. */
void printPose() {
  updateOdometry();
  Serial.print(F("X_cm=")); Serial.print(poseX, 1);
  Serial.print(F(" Y_cm=")); Serial.print(poseY, 1);
  Serial.print(F(" heading_deg=")); Serial.println(poseTheta * 180.0f / PI, 1);
}

/** Return to the estimated starting position, then restore the original heading.
 * @return True if the encoder-estimated position and heading are within tolerance.
 * Requires a clear path; encoder odometry cannot detect obstacles or wheel slip.
 */
bool returnHome() {
  for (int attempt = 0; attempt < 2; ++attempt) {
    updateOdometry();
    float distance = hypotf(poseX, poseY);
    if (distance <= 5.0f) break;
    if (distance > 300.0f) return false;
    float turn = wrapAngle(atan2f(-poseY, -poseX) - poseTheta) * 180.0f / PI;
    if (!rotateCCW(turn) || !driveDistance(distance)) return false;
  }
  updateOdometry();
  float correction = wrapAngle(-poseTheta) * 180.0f / PI;
  if (fabsf(correction) > 1.0f && !rotateCCW(correction)) return false;
  stopDriving();
  printPose();
  return hypotf(poseX, poseY) <= 5.0f && fabsf(poseTheta * 180.0f / PI) <= 5.0f;
}
