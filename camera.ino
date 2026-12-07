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
