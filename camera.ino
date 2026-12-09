/* Restored M2 AprilTag measurements. Cube measurements remain in sensors.ino. */

/** Estimate tag range and heading from its image bounding box.
 * @param tagID Learned AprilTag ID (1-3 in M2).
 * @return Status 1=found, 0=not visible, -2=communication/mode error,
 * plus range in cm, heading in degrees (positive left), and image dimensions.
 */
TagPose rangeAndHeadingToTag(int tagID) {
  TagPose pose = {0, -1.0f, 0.0f, 0, 0};
  if (!cameraReady || !tagMode) { pose.status = -2; return pose; }
  bool received = false;
  for (int attempt = 0; attempt < 3 && !received; ++attempt) {
    received = cam.requestBlocks(tagID);
    if (!received && attempt < 2) delay(35);
  }
  if (!received) { pose.status = -2; return pose; }
  while (cam.available()) {
    HUSKYLENSResult b = cam.read();
    if (b.command != COMMAND_RETURN_BLOCK || b.ID != tagID || b.height <= 0) continue;
    pose.status = 1;
    pose.xCenter = b.xCenter;
    pose.height = b.height;
    pose.range = RANGE_SCALE / b.height - RANGE_OFFSET_CM;
    pose.heading = atan2f(CAMERA_CENTER_X - b.xCenter, CAMERA_FOCAL_PIXELS) * 180.0f / PI;
    pose.heading += CAMERA_YAW_OFFSET_DEG;
    return pose;
  }
  return pose;
}

/** Convert lens-to-tag distance to robot-front distance, in cm.
 * @param tag Valid measured tag pose.
 * @return Estimated gap from robot front.
 */
float distanceFromFront(TagPose tag) { return tag.range - CAMERA_TO_FRONT_CM; }

/* M4 uses all visible tags in a single request and its own range scale. */
/** Convert a camera block to a M4 measurement; input: detected block. */
TagPose blockTagPose(const HUSKYLENSResult &b) {
  TagPose t = {0, -1.0f, 0.0f, b.xCenter, b.height};
  if (b.command != COMMAND_RETURN_BLOCK || b.height <= 0) return t;
  t.status = 1;
  t.range = M4_TAG_RANGE_SCALE / b.height;
  t.heading = atan2f(CAMERA_CENTER_X - b.xCenter, CAMERA_FOCAL_PIXELS) * 180.0f / PI + CAMERA_YAW_OFFSET_DEG;
  return t;
}

/** Read the chosen M4 ID from all visible detections; return found/absent/error. */
TagPose readBlockTag(int id) {
  TagPose best = {0, -1.0f, 0.0f, 0, 0};
  if (isLandmarkID(id)) return best;
  if (!cameraReady || !tagMode || !cam.requestBlocks()) {
    best.status = -2; return best;
  }
  while (cam.available()) {
    HUSKYLENSResult b = cam.read();
    if (b.ID != id) continue;
    TagPose t = blockTagPose(b);
    if (t.status == 1 && t.height > best.height) best = t;
  }
  return best;
}

/** Print all raw IDs and range estimates while stopped. No driving. */
void diagnoseBlockTags() {
  if (!prepareTagMode() || !cam.requestBlocks()) {
    Serial.println(F("Camera request failed; check UART.")); return;
  }
  int count = 0;
  while (cam.available()) {
    HUSKYLENSResult b = cam.read();
    TagPose t = blockTagPose(b);
    if (t.status != 1) continue;
    if (isLandmarkID(b.ID)) t.range = RANGE_SCALE / b.height - RANGE_OFFSET_CM;
    ++count;
    Serial.print(F("ID=")); Serial.print(b.ID);
    Serial.print(F(" height_px=")); Serial.print(b.height);
    Serial.print(F(" heading_deg=")); Serial.print(t.heading, 1);
    Serial.print(F(" estimated_cm=")); Serial.println(t.range, 1);
  }
  if (!count) Serial.println(F("No tag blocks received from camera."));
  printSonarReading();
}
