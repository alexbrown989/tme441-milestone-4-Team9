/* Compact restoration of Team 9's final M2 live navigation. AprilTags only.
 * No obstacle avoidance. Not used for unmarked cubes or automatic startup.
 */
const float STOP_GAP_CM = 8.5f, VISION_HANDOFF_GAP_CM = 25.0f;
const float MIN_VALID_GAP_CM = 4.5f, MAX_VALID_GAP_CM = 250.0f;
const float SEARCH_TURN_DEG = 15.0f, MIN_PIVOT_GAP_CM = 15.0f;
const float X_TOLERANCE_PX = 5.0f, HEADING_TOLERANCE_DEG = 1.5f;
const unsigned long CAMERA_POLL_MS = 140, CAMERA_LOST_TIMEOUT_MS = 350;
const unsigned long SEARCH_TIMEOUT_MS = 90000UL;
const long LIVE_MAX_BASE_TICKS = 900, LIVE_MIN_WHEEL_TICKS = 120;
const float MAX_LIVE_TRAVEL_CM = 260.0f;

/** Brake and report a navigation failure.
 * @param status -1 lost tag, -2 camera failure, -3 movement/range failure.
 * @return The supplied error code.
 */
int stopTagWithError(int status) {
  stopDriving();
  Serial.print(F("NAVIGATION ERROR: ")); Serial.println(status);
  return status;
}

/** Check whether the tag is horizontally centered in the camera.
 * @param tag Latest tag pose. @return True if within both M2 tolerances.
 */
bool tagCentered(const TagPose &tag) {
  return fabsf(tag.xCenter - CAMERA_CENTER_X) <= X_TOLERANCE_PX &&
         fabsf(tag.heading) <= HEADING_TOLERANCE_DEG;
}

/** Rotate in small increments until a tag is centered.
 * @param tagID Learned tag ID. @param tag Updated camera pose (by reference).
 * @return 1 on alignment, negative error code on failure.
 */
int alignTagToCenter(int tagID, TagPose &tag) {
  if (!ENABLE_LEGACY_MOTION) return stopTagWithError(-3);
  for (int attempt = 0; attempt <= 8; ++attempt) {
    if (tag.status != 1) return stopTagWithError(tag.status == -2 ? -2 : -1);
    float gap = distanceFromFront(tag);
    if (gap <= 0 || gap > MAX_VALID_GAP_CM) return stopTagWithError(-3);
    if (tagCentered(tag)) return 1;
    if (attempt == 8 || gap < MIN_PIVOT_GAP_CM) break;
    float turn = constrain(0.60f * tag.heading, -8.0f, 8.0f);
    if (fabsf(turn) < 0.15f || !rotateCCW(turn)) break;
    delay(180);
    tag = rangeAndHeadingToTag(tagID);
  }
  return stopTagWithError(-3);
}

/** Approach an aligned AprilTag with live differential steering, then encoders.
 * @param tagID Target ID. @param tag Initial pose, updated during approach.
 * @return 1 reached, -1 tag lost, -2 camera error, -3 unsafe range/stall/timeout.
 */
int liveDriveToTag(int tagID, TagPose &tag) {
  if (!ENABLE_LEGACY_MOTION) return stopTagWithError(-3);
  if (tag.status != 1) return stopTagWithError(tag.status == -2 ? -2 : -1);
  float gap = distanceFromFront(tag);
  if (gap < MIN_VALID_GAP_CM || gap > MAX_VALID_GAP_CM) return stopTagWithError(-3);
  stopDriving();
  if (gap <= STOP_GAP_CM) return 1;
  const float cmPerTick = PI * WHEEL_DIAMETER_CM / ENCODER_TICKS_PER_WHEEL_REV;
  const unsigned long start = millis();
  unsigned long poll = start, seen = start, report = start, lastL = start, lastR = start;
  long oldL = enc_l.read(), oldR = enc_r.read(), base = MIN_SPEED_TICKS;
  float traveled = 0, finishAt = 0;
  bool visible = true, encoderFinish = gap <= VISION_HANDOFF_GAP_CM;
  if (encoderFinish) finishAt = gap - STOP_GAP_CM;

  while (true) {
    updateOdometry();
    unsigned long now = millis();
    long left = enc_l.read(), right = enc_r.read();
    if (left != oldL) lastL = now;
    if (right != oldR) lastR = now;
    traveled += 0.5f * (labs(left - oldL) + labs(right - oldR)) * cmPerTick;
    oldL = left; oldR = right;
    if (now - start > MOVEMENT_TIMEOUT_MS || now - lastL > NO_PROGRESS_TIMEOUT_MS ||
        now - lastR > NO_PROGRESS_TIMEOUT_MS || traveled > MAX_LIVE_TRAVEL_CM)
      return stopTagWithError(-3);

    // Poll the camera without stopping the wheels; tolerate short missed frames.
    if (!encoderFinish && now - poll >= CAMERA_POLL_MS) {
      poll = now;
      TagPose newest = rangeAndHeadingToTag(tagID);
      now = millis();
      if (newest.status == -2) return stopTagWithError(-2);
      visible = newest.status == 1;
      if (visible) {
        tag = newest; gap = distanceFromFront(tag); seen = now;
        if (gap < MIN_VALID_GAP_CM || gap > MAX_VALID_GAP_CM) return stopTagWithError(-3);
        if (gap <= STOP_GAP_CM) break;
        if (gap <= VISION_HANDOFF_GAP_CM) {
          // Include encoder travel during the camera request before setting the target.
          left = enc_l.read(); right = enc_r.read();
          traveled += 0.5f * (labs(left - oldL) + labs(right - oldR)) * cmPerTick;
          if (left != oldL) lastL = now;
          if (right != oldR) lastR = now;
          oldL = left; oldR = right;
          finishAt = traveled + gap - STOP_GAP_CM;
          encoderFinish = true;
          Serial.println(F("LIVE: encoder handoff"));
        }
      }
    }
    if (!encoderFinish && now - seen > CAMERA_LOST_TIMEOUT_MS) return stopTagWithError(-1);
    float remaining = encoderFinish ? finishAt - traveled : gap - STOP_GAP_CM;
    if (remaining <= 0) break;

    // Original M2 speed ramp and steering gain, with bounded forward wheel commands.
    long desired = min(LIVE_MAX_BASE_TICKS, MIN_SPEED_TICKS + (long)(19.0f * remaining));
    if ((!visible && !encoderFinish) || remaining <= 1.0f) desired = MIN_SPEED_TICKS;
    if (base < desired) base = min(base + 30L, desired);
    else base = max(base - 60L, desired);
    long steer = (encoderFinish || !visible || tagCentered(tag)) ? 0L : (long)(18.0f * tag.heading);
    long limit = min(260L, base - LIVE_MIN_WHEEL_TICKS);
    steer = constrain(steer, -limit, limit);
    updatePID(min(MAX_SPEED_TICKS, base - steer), min(MAX_SPEED_TICKS, base + steer), false);
    if (now - report >= 300UL) {
      report = now;
      Serial.print(encoderFinish ? F("ENCODER remaining_cm=") : F("CAMERA remaining_cm="));
      Serial.println(remaining, 1);
    }
    delay(PID_INT);
  }
  stopDriving(); printPose(); return 1;
}

/** Search, align and approach a learned AprilTag using the M2 method.
 * @param tagID Target ID. @return 1 on success, negative navigation error otherwise.
 */
int driveToTag(int tagID) {
  if (!ENABLE_LEGACY_MOTION) return stopTagWithError(-3);
  unsigned long start = millis();
  TagPose tag = rangeAndHeadingToTag(tagID);
  for (int turns = 0; tag.status == 0 && turns < 24 && millis() - start < SEARCH_TIMEOUT_MS; ++turns) {
    if (!rotateCCW(SEARCH_TURN_DEG)) return stopTagWithError(-3);
    delay(100); tag = rangeAndHeadingToTag(tagID);
  }
  if (tag.status != 1) return stopTagWithError(tag.status == -2 ? -2 : -1);
  int status = alignTagToCenter(tagID, tag);
  return status == 1 ? liveDriveToTag(tagID, tag) : status;
}

/** Run the old three-tag demonstration, including the original reverse distances.
 * @return True if all three tags and the estimated return-home movement succeed.
 */
bool runMilestone2() {
  if (!ENABLE_LEGACY_MOTION || !cameraReady || !tagMode) return false;
  resetOdometry();
  for (int id = 1; id <= 3; ++id) {
    if (driveToTag(id) != 1) return false;
    delay(500);
    if (id < 3 && !driveDistance(-9.0f)) return false;
  }
  return driveDistance(-12.0f) && returnHome();
}

/** Run a short straight hardware test, at normal configured speed.
 * @param distanceCm Signed distance in centimeters.
 */
void testDrive(float distanceCm) {
  bool ok = driveDistance(distanceCm);
  Serial.println(ok ? F("Drive command completed.") : F("Drive test failed."));
  printPose();
}

/** Run a short turning hardware test, at normal configured speed.
 * @param degrees Signed heading change in degrees (positive left).
 */
void testTurn(float degrees) {
  bool ok = rotateCCW(degrees);
  Serial.println(ok ? F("Turn command completed.") : F("Turn test failed."));
  printPose();
}

