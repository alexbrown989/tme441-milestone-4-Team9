/* M4: stationary 360-degree scans and field-coordinate block estimates. */
struct LearnedTag {
  bool seen, removed, confirmed;
  float x, y, bearing, quality, distance;
};
LearnedTag tagMap[TAG_COUNT + 1] = {}; // One entry per learned ID.
bool mapReady = false, motionFault = false, unresolvedTags = false;
// Keep recent obstacle observations across scans, separate from pickup candidates.
bool obstacleSeen[TAG_COUNT + 1] = {};
float obstacleX[TAG_COUNT + 1] = {}, obstacleY[TAG_COUNT + 1] = {};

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
    if (fabsf(tag.heading) <= ALIGN_TOL_DEG) return true;
    if (!faceHeading(poseTheta + constrain(tag.heading, -20.0f, 20.0f) * PI / 180.0f)) return false;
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

/** Project camera depth and bearing into field coordinates (cm).
 * tag is a camera measurement; x/y receive the estimated cube center.
 */
void cameraBlockPosition(const TagPose &tag, float &x, float &y) {
  fieldPosition(x, y);
  float f = CAMERA_FORWARD_CM + tag.range + BLOCK_WIDTH_CM / 2.0f;
  float l = CAMERA_LEFT_CM + tag.range * tanf(tag.heading * PI / 180.0f);
  x += f * cosf(poseTheta) - l * sinf(poseTheta);
  y += f * sinf(poseTheta) + l * cosf(poseTheta);
}

/** Read all visible IDs while stopped. Mark inside camera estimates eligible.
 * Return false on a camera communication fault. Removed IDs are ignored.
 */
bool observeTags() {
  if (!cam.requestBlocks()) { motionFault = true; return false; }
  while (cam.available()) {
    HUSKYLENSResult b = cam.read();
    if (b.ID < 1 || b.ID > TAG_COUNT || isLandmarkID(b.ID) || tagMap[b.ID].removed) continue;
    TagPose t = blockTagPose(b);
    if (t.status != 1 || !isfinite(t.range) || t.range <= 0) continue;
    LearnedTag &entry = tagMap[b.ID];
    float bx, by, x, y;
    cameraBlockPosition(t, bx, by); fieldPosition(x, y);
    bool eligible = blockInside(bx, by);
    if (eligible) { obstacleSeen[b.ID] = true; obstacleX[b.ID] = bx; obstacleY[b.ID] = by; }
    // Prefer an inside estimate and then the most centered view of this ID.
    if (entry.seen && entry.confirmed && !eligible) continue;
    if (entry.seen && entry.confirmed == eligible && fabsf(t.heading) >= entry.quality) continue;
    entry.x = bx; entry.y = by; entry.seen = true; entry.confirmed = eligible;
    entry.bearing = wrapAngle(poseTheta + t.heading * PI / 180.0f);
    entry.quality = fabsf(t.heading); entry.distance = hypotf(bx - x, by - y);
    Serial.print(F("ID ")); Serial.print(b.ID);
    Serial.print(eligible ? F(" eligible camera cm=") : F(" outside estimate cm="));
    Serial.print(t.range, 1); Serial.print(F(" X=")); Serial.print(bx, 1);
    Serial.print(F(" Y=")); Serial.println(by, 1);
  }
  return true;
}

/** Scan slowly until a camera-eligible block appears, or one full turn is empty.
 * Choose the nearest in the current view, not the nearest in an unseen field.
 * No sonar confirmation or camera request inside a PID loop.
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
  for (int i = 0; i < turns; ++i) {
    delay(SCAN_SETTLE_MS);
    if (!observeTags()) return false;
    int id = nearestBlock();
    if (id) {
      mapReady = true;
      Serial.print(F("Found eligible ID ")); Serial.print(id);
      Serial.println(F("; stop scanning and collect."));
      return true;
    }
    if (!faceHeading(initial + (i + 1) * 2.0f * PI / turns)) return false;
  }
  mapReady = true;
  Serial.println(F("Full scan: no eligible ID."));
  return true;
}

/** Return nearest eligible, unremoved ID from the current view, or zero. */
int nearestBlock() {
  int best = 0;
  for (int id = 1; id <= TAG_COUNT; ++id) {
    if (!isLandmarkID(id) && tagMap[id].confirmed && !tagMap[id].removed &&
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
