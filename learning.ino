/* M4: stationary 360-degree scans and field-coordinate block estimates. */
struct LearnedTag {
  bool seen, removed, confirmed;
  float x, y, bearing, quality, distance;
};
LearnedTag tagMap[TAG_COUNT + 1] = {}; // One entry per learned ID.
bool mapReady = false, motionFault = false, unresolvedTags = false;

/** Invalidate scan results after manual motion or another mission. */
void invalidateMap() { mapReady = false; }

/** Select the learned AprilTag mode. Return true if connected. */
bool prepareTagMode() { return (cameraReady && tagMode) || initCamera(true); }

/** Write axle position in field coordinates (cm) to x and y. */
void fieldPosition(float &x, float &y) {
  updateOdometry(); x = START_X_CM + poseX; y = START_Y_CM + poseY;
}

/** Test whether a block center x,y (cm) is within the actual playpen. */
bool blockInside(float x, float y) {
  return x >= 0 && y >= 0 && x <= FIELD_CM && y <= FIELD_CM;
}

/** Test whether the axle x,y (cm) has the configured turning clearance. */
bool insideField(float x, float y) {
  return x >= BODY_CLEARANCE_CM && y >= BODY_CLEARANCE_CM &&
         x <= FIELD_CM - BODY_CLEARANCE_CM && y <= FIELD_CM - BODY_CLEARANCE_CM;
}

/** Turn to an absolute heading in radians. Return true on completed motion. */
bool faceHeading(float heading) {
  updateOdometry();
  if (!rotateCCW(wrapAngle(heading - poseTheta) * 180.0f / PI)) {
    motionFault = true; return false;
  }
  return true;
}

/** Turn toward a selected ID using stationary camera readings. Return true if centered.
 * id identifies the block; tag receives the latest measurement.
 */
bool faceBlock(int id, TagPose &tag) {
  for (int attempt = 0; attempt < 8; ++attempt) {
    tag = readBlockTag(id);
    if (tag.status == -2) { motionFault = true; return false; }
    if (tag.status != 1) return false;
    if (fabsf(tag.heading) <= 3.0f) return true;
    if (!faceHeading(poseTheta + constrain(tag.heading, -15.0f, 15.0f) * PI / 180.0f)) return false;
    delay(SCAN_SETTLE_MS);
  }
  return false;
}

/** Project a centered sonar echo (cm) to the estimated block center x,y (cm). */
void sonarBlockPosition(float gap, float &x, float &y) {
  fieldPosition(x, y);
  float f = SONAR_FORWARD_CM + gap + BLOCK_WIDTH_CM / 2.0f;
  x += f * cosf(poseTheta) - SONAR_LEFT_CM * sinf(poseTheta);
  y += f * sinf(poseTheta) + SONAR_LEFT_CM * cosf(poseTheta);
}

/** Read all visible IDs while stopped. Save each ID's most centered view. */
bool observeTags() {
  if (!cam.requestBlocks()) { motionFault = true; return false; }
  while (cam.available()) {
    HUSKYLENSResult b = cam.read();
    if (b.ID < 1 || b.ID > TAG_COUNT || tagMap[b.ID].removed) continue;
    TagPose t = blockTagPose(b);
    if (t.status != 1 || !isfinite(t.range) || t.range <= 0) continue;
    LearnedTag &entry = tagMap[b.ID];
    float quality = fabsf(t.heading);
    if (entry.seen && quality >= entry.quality) continue;
    float x, y; fieldPosition(x, y);
    float f = CAMERA_FORWARD_CM + t.range + BLOCK_WIDTH_CM / 2.0f;
    float l = CAMERA_LEFT_CM + t.range * tanf(t.heading * PI / 180.0f);
    entry.x = x + f * cosf(poseTheta) - l * sinf(poseTheta);
    entry.y = y + f * sinf(poseTheta) + l * cosf(poseTheta);
    entry.bearing = wrapAngle(poseTheta + t.heading * PI / 180.0f);
    entry.quality = quality;
    entry.distance = hypotf(entry.x - x, entry.y - y);
    entry.seen = true;
  }
  return true;
}

/** Scan one full circle at the current position, then confirm each ID with sonar.
 * Return false on a camera/drive fault; unresolved detections are reported separately.
 */
bool learnMap() {
  mapReady = false; motionFault = false; unresolvedTags = false;
  float x, y; fieldPosition(x, y);
  if (!insideField(x, y) || !prepareTagMode() || !clawStateKnown || !clawIsOpen) return false;
  for (int id = 1; id <= TAG_COUNT; ++id) {
    if (!tagMap[id].removed) tagMap[id] = LearnedTag{};
  }
  const float initial = poseTheta;
  const int turns = (int)ceilf(360.0f / SCAN_ANGLE_DEG);
  // No camera transactions occur during the PID-controlled turns.
  for (int i = 0; i < turns; ++i) {
    delay(SCAN_SETTLE_MS);
    if (!observeTags() || !faceHeading(initial + (i + 1) * 2.0f * PI / turns)) return false;
  }
  // Revisit each visible ID. The sonar, not the printed tag size, sets its range.
  for (int id = 1; id <= TAG_COUNT; ++id) {
    LearnedTag &entry = tagMap[id];
    if (!entry.seen || entry.removed) continue;
    TagPose tag;
    if (!faceHeading(entry.bearing)) return false;
    delay(SCAN_SETTLE_MS);
    if (!faceBlock(id, tag)) {
      if (motionFault) return false;
      unresolvedTags = true; continue;
    }
    float gap = readSonarCm();
    if (gap < 0) {
      // An unconfirmed tag inside the estimated field is not evidence of an empty pen.
      if (blockInside(entry.x, entry.y)) unresolvedTags = true;
      Serial.print(F("No usable echo for ID ")); Serial.println(id);
      continue;
    }
    // A much nearer echo could belong to a different cube. Do not pick blindly.
    if (gap + max(12.0f, 0.5f * tag.range) < tag.range) {
      Serial.print(F("Range mismatch for ID ")); Serial.println(id);
      unresolvedTags = true; continue;
    }
    sonarBlockPosition(gap, entry.x, entry.y);
    fieldPosition(x, y);
    entry.distance = hypotf(entry.x - x, entry.y - y);
    entry.bearing = poseTheta;
    entry.confirmed = blockInside(entry.x, entry.y);
    Serial.print(F("ID ")); Serial.print(id);
    Serial.println(entry.confirmed ? F(" inside; eligible") : F(" outside; ignored"));
  }
  mapReady = true;
  return true;
}

/** Return nearest sonar-confirmed, unremoved ID, or zero if none. */
int nearestBlock() {
  int best = 0;
  for (int id = 1; id <= TAG_COUNT; ++id) {
    if (tagMap[id].confirmed && !tagMap[id].removed &&
        (!best || tagMap[id].distance < tagMap[best].distance)) best = id;
  }
  return best;
}

/** Print current scan results (field coordinates cm, range cm). */
void printMap() {
  Serial.println(F("ID,X_cm,Y_cm,range_cm,status"));
  for (int id = 1; id <= TAG_COUNT; ++id) {
    LearnedTag &e = tagMap[id];
    if (!e.seen && !e.removed) continue;
    Serial.print(id); Serial.print(','); Serial.print(e.x, 1); Serial.print(',');
    Serial.print(e.y, 1); Serial.print(','); Serial.print(e.distance, 1);
    Serial.println(e.removed ? F(",REMOVED") : e.confirmed ? F(",INSIDE") : F(",OUTSIDE/UNCONFIRMED"));
  }
  Serial.print(F("Nearest eligible ID=")); Serial.println(nearestBlock());
}
