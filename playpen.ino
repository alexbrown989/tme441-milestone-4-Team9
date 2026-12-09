/* M4: center and inset corners, remove detected blocks, repeat, return home. */

/** Choose the nearest edge to block center x,y (cm). Return outward heading and drop point. */
ExitPlan nearestExit(float x, float y) {
  float d[4] = {x, FIELD_CM - x, y, FIELD_CM - y};
  int side = 0;
  for (int i = 1; i < 4; ++i) if (d[i] < d[side]) side = i;
  if (side == 0) return {PI, -DROP_OUTSIDE_CM, y, side};
  if (side == 1) return {0, FIELD_CM + DROP_OUTSIDE_CM, y, side};
  if (side == 2) return {-PI / 2, x, -DROP_OUTSIDE_CM, side};
  return {PI / 2, x, FIELD_CM + DROP_OUTSIDE_CM, side};
}

/** Recover a small estimated clearance overshoot without turning near an edge.
 * Try a short straight correction along the current heading. Stop if no safe correction.
 */
bool recoverClearance() {
  float x, y; fieldPosition(x, y);
  if (insideField(x, y)) return true;
  if (!blockInside(x, y) || x < BODY_CLEARANCE_CM - MAX_INSET_ERROR_CM ||
      y < BODY_CLEARANCE_CM - MAX_INSET_ERROR_CM ||
      x > FIELD_CM - BODY_CLEARANCE_CM + MAX_INSET_ERROR_CM ||
      y > FIELD_CM - BODY_CLEARANCE_CM + MAX_INSET_ERROR_CM) return false;
  for (int d = 1; d <= 10; ++d) {
    for (int sign = -1; sign <= 1; sign += 2) {
      float cm = d * sign;
      if (!insideField(x + cm * cosf(poseTheta), y + cm * sinf(poseTheta))) continue;
      // No rear sensor. Reverse only along the recently traversed, assumed clear path.
      if (cm > 0) {
        float gap = readSonarCm();
        if (gap >= 0 && gap < cm + STAGING_DEPTH_CM) continue;
      }
      Serial.println(F("Correcting small estimated boundary overshoot."));
      if (!driveDistance(cm)) { motionFault = true; return false; }
      fieldPosition(x, y); return insideField(x, y);
    }
  }
  return false;
}

/** Drive signed cm with endpoint checks, except during intentional removal.
 * outside=true permits the brief crossing needed for the two flips.
 */
bool checkedStraight(float cm, bool outside) {
  float x, y; fieldPosition(x, y);
  if (!outside && (!insideField(x, y) ||
      !insideField(x + cm * cosf(poseTheta), y + cm * sinf(poseTheta)))) {
    Serial.println(F("Drive would cross search clearance; stopped.")); return false;
  }
  if (!driveDistance(cm)) { motionFault = true; return false; }
  fieldPosition(x, y);
  if (!outside && !insideField(x, y)) {
    Serial.println(F("Estimated axle outside clearance."));
    // Correct the position, but the original requested move is not complete.
    recoverClearance(); return false;
  }
  return true;
}

/** Final straight grip movement (cm), after all alignment turns are complete.
 * Near an edge, the axle may enter the chassis-only clearance zone. No search
 * turns are allowed there. The claw points at a verified inside block.
 */
bool finalGripDrive(float cm, bool outside) {
  if (outside) return checkedStraight(cm, true);
  float x, y; fieldPosition(x, y);
  float nx = x + cm*cosf(poseTheta), ny = y + cm*sinf(poseTheta);
  float m = PICKUP_AXLE_CLEARANCE_CM;
  if (!insideField(x,y) || nx < m || ny < m || nx > FIELD_CM-m || ny > FIELD_CM-m) {
    Serial.println(F("Final grip exceeds chassis clearance.")); return false;
  }
  if (!driveDistance(cm)) { motionFault = true; return false; }
  fieldPosition(x,y);
  if (x < m || y < m || x > FIELD_CM-m || y > FIELD_CM-m) {
    motionFault = true; return false;
  }
  return true;
}

/** Go toward an interior waypoint x,y (cm). Return 1 reached, 0 obstacle, -1 fault.
 * Check sonar before the long straight drive; stop short of a detected obstacle.
 */
int goInterior(float x, float y) {
  float ax, ay; fieldPosition(ax, ay);
  // Only the configured launch corner may start outside the swept-radius inset.
  // The axle must still be in the actual field; all later search moves use the inset.
  bool launch = hypotf(ax - START_X_CM, ay - START_Y_CM) <= 2.0f &&
                blockInside(ax, ay) && !insideField(ax, ay);
  if (!insideField(x, y) || (!launch && !recoverClearance())) return -1;
  fieldPosition(ax, ay);
  float distance = hypotf(x - ax, y - ay);
  Serial.print(F("Waypoint X=")); Serial.print(x, 1);
  Serial.print(F(" Y=")); Serial.print(y, 1);
  Serial.print(F(" travel cm=")); Serial.println(distance, 1);
  if (distance <= 2.0f) return 1;
  if (!faceHeading(atan2f(y - ay, x - ax))) return -1;
  fieldPosition(ax, ay); distance = hypotf(x - ax, y - ay);
  float gap = readSonarCm();
  // If a block lies on the direct route, stop at M3 staging distance and scan there.
  bool blocked = gap >= 0 && gap < distance + STAGING_DEPTH_CM;
  if (blocked) distance = max(0.0f, gap - STAGING_DEPTH_CM);
  if (launch) {
    // Allow the one inward leg, not arbitrary motion outside the inset.
    float nx = ax + distance * cosf(poseTheta), ny = ay + distance * sinf(poseTheta);
    if (!insideField(nx, ny)) {
      Serial.println(F("Launch blocked before safe turning clearance; reposition robot/block."));
      return -1;
    }
    if (!driveDistance(distance)) { motionFault = true; return -1; }
  } else if (distance > 0.5f && !checkedStraight(distance, false)) return -1;
  fieldPosition(ax, ay);
  return !blocked && hypotf(x - ax, y - ay) <= 3.0f ? 1 : 0;
}

/** Go to the 75,75 cm center from the current pose. Return true if reached. */
bool goCenter() { invalidateMap(); return goInterior(CENTER_CM, CENTER_CM) == 1; }

/** Approach the identified block using M3's sonar staging and side-shift geometry.
 * id selects the block; outside permits regripping outside during removal.
 * Return true after commanding grip and lift; physical grip is not sensed.
 */
bool gripBlock(int id, bool outside) {
  if (!clawStateKnown || !setClawOpen(true)) return false;
  moveServo(SERVO_DOWN); delay(SERVO_SETTLE_MS);
  TagPose tag;
  float gap = -1, previousError = 1e6f;
  bool staged = false;
  for (int i = 0; i < 16; ++i) {
    // A close tag can disappear when the camera swings during centering.
    // Back straight away first, if the estimated field clearance allows it.
    TagPose near = readBlockTag(id);
    if (near.status == -2) { motionFault = true; return false; }
    if (near.status == 1 && near.range < 20.0f) {
      if (!checkedStraight(-min(15.0f, STAGING_DEPTH_CM - near.range), outside)) return false;
      delay(SCAN_SETTLE_MS);
    }
    if (!faceBlock(id, tag)) { Serial.println(F("Pickup: lost tag or alignment failed.")); return false; }
    float bx, by; cameraBlockPosition(tag, bx, by);
    if (!outside && !blockInside(bx, by)) {
      Serial.println(F("Pickup: camera places target outside playpen; check scale.")); return false;
    }
    float echo = readSonarCm();
    // A substantially nearer echo may be a different block. Do not drive through it.
    if (echo >= 0 && echo + max(12.0f, 0.35f * tag.range) < tag.range) {
      Serial.println(F("Pickup: nearer echo/scale mismatch; check calibration.")); return false;
    }
    bool useSonar = echo >= 0 && fabsf(echo - tag.range) <= max(8.0f, 0.25f * tag.range) &&
                    (tag.range <= SONAR_HANDOFF_CM || echo <= SONAR_HANDOFF_CM);
    gap = useSonar ? echo : tag.range;
    if (useSonar) {
      // Keep the camera's lateral bearing while refining the forward depth.
      TagPose refined = tag; refined.range = gap; cameraBlockPosition(refined, bx, by);
    }
    if (!outside && !blockInside(bx, by)) {
      Serial.println(F("Pickup: refined target outside playpen.")); return false;
    }
    tagMap[id].x = bx; tagMap[id].y = by;
    Serial.print(useSonar ? F("Pickup SONAR cm=") : F("Pickup CAMERA cm="));
    Serial.println(gap, 1);
    float error = gap - STAGING_DEPTH_CM;
    if (fabsf(error) <= (useSonar ? STAGING_TOL_CM : CAMERA_STAGING_TOL_CM)) {
      if (!useSonar && !ALLOW_CAMERA_FINAL) {
        Serial.println(F("Final echo missing; camera fallback disabled.")); return false;
      }
      if (!useSonar) {
        // Require a second stable view before committing to camera-only final travel.
        delay(SCAN_SETTLE_MS);
        TagPose confirm = readBlockTag(id);
        if (confirm.status != 1 || fabsf(confirm.range - gap) > 3.0f ||
            fabsf(confirm.heading) > ALIGN_TOL_DEG) return false;
        tag = confirm; gap = (gap + confirm.range) / 2.0f;
      }
      staged = true; break;
    }
    if (fabsf(error) >= previousError - 0.25f) {
      Serial.println(F("Pickup: range not improving.")); return false;
    }
    previousError = fabsf(error);
    // Camera approaches in short steps; keep the original M3 staging geometry.
    float limit = useSonar ? MAX_APPROACH_STEP_CM : CAMERA_APPROACH_STEP_CM;
    if (!checkedStraight(constrain(error, -limit, limit), outside)) return false;
  }
  if (!staged) return false;
  // Correct residual image bearing as well as the measured 5.5 cm claw offset.
  float x, y; fieldPosition(x, y);
  float shift = gap * tanf(tag.heading * PI / 180.0f) - CLAW_LEFT_OFFSET_CM;
  if (!outside && !insideField(x - shift * sinf(poseTheta), y + shift * cosf(poseTheta))) return false;
  if (!shiftSideways(shift)) { motionFault = true; return false; }
  if (!finalGripDrive(gap - GRIP_DEPTH_CM, outside)) return false;
  if (!setClawOpen(false)) return false;
  moveServo(SERVO_LIFT); delay(SERVO_SETTLE_MS);
  return true;
}

/** Estimate released cube center x,y (cm) using the lifted claw geometry. */
void dropPosition(float &x, float &y) {
  fieldPosition(x, y);
  x += LIFTED_CUBE_REACH_CM * cosf(poseTheta) - CLAW_LEFT_OFFSET_CM * sinf(poseTheta);
  y += LIFTED_CUBE_REACH_CM * sinf(poseTheta) + CLAW_LEFT_OFFSET_CM * cosf(poseTheta);
}

/** Carry directly toward the selected edge and release for the first tip.
 * exit supplies outward heading and target center; return true on completion.
 */
bool firstTip(const ExitPlan &exit) {
  if (!faceHeading(exit.heading)) return false;
  float x, y; dropPosition(x, y);
  float distance = (exit.x - x) * cosf(exit.heading) + (exit.y - y) * sinf(exit.heading);
  if (distance > 0 && !checkedStraight(distance, true)) return false;
  if (!setClawOpen(true)) return false;
  delay(FLIP_SETTLE_MS);
  Serial.println(F("First release complete; regrip same ID."));
  return true;
}

/** Back up, reacquire the same ID, lift and carry forward for the second tip.
 * id selects the original block; exit preserves the same outward direction.
 */
bool secondTip(int id, const ExitPlan &exit) {
  if (!checkedStraight(-FLIP_RETREAT_CM, true) || !shiftSideways(CLAW_LEFT_OFFSET_CM) ||
      !faceHeading(exit.heading)) return false;
  delay(SCAN_SETTLE_MS);
  if (!gripBlock(id, true)) return false;
  // Preserve the outward orientation so the second tip is in the same direction.
  if (!faceHeading(exit.heading) || !checkedStraight(SECOND_FLIP_FORWARD_CM, true)) return false;
  if (!setClawOpen(true)) return false;
  delay(FLIP_SETTLE_MS);
  Serial.println(F("Second release complete; inspect actual inversion."));
  return true;
}

/** Back along the outward approach until the axle is safely inside again. */
bool retreatInside() {
  for (int i = 0; i < 8; ++i) {
    if (!checkedStraight(-FLIP_RETREAT_CM, true)) return false;
    float x, y; fieldPosition(x, y);
    if (insideField(x, y)) return true;
  }
  return false;
}

/** Remove the nearest eligible block. Return false on any incomplete operation. */
bool removeOneBlock() {
  if (!mapReady || !clawStateKnown || !clawIsOpen) return false;
  int id = nearestBlock();
  if (!id) return false;
  Serial.print(F("Collecting nearest ID ")); Serial.println(id);
  // The scan stopped with this ID in view. Do not turn away unnecessarily.
  TagPose initial = readBlockTag(id);
  if (initial.status == -2) { motionFault = true; return false; }
  if (initial.status != 1 && !faceHeading(tagMap[id].bearing)) return false;
  delay(SCAN_SETTLE_MS);
  if (!gripBlock(id, false)) { Serial.println(F("Pickup failed; inspect staging/echo.")); return false; }
  // From here a failure may have left a held or partly flipped cube.
  mapReady = false;
  ExitPlan exit = nearestExit(tagMap[id].x, tagMap[id].y);
  if (!firstTip(exit) || !secondTip(id, exit)) {
    Serial.println(F("Removal incomplete; inspect cube before restart.")); return false;
  }
  float dx, dy; dropPosition(dx, dy);
  float half = BLOCK_WIDTH_CM / 2;
  bool outside = exit.side == 0 ? dx <= -half : exit.side == 1 ? dx >= FIELD_CM + half :
                 exit.side == 2 ? dy <= -half : dy >= FIELD_CM + half;
  if (!outside || !retreatInside()) return false;
  tagMap[id].removed = true; tagMap[id].x = dx; tagMap[id].y = dy;
  moveServo(SERVO_DOWN); delay(SERVO_SETTLE_MS);
  mapReady = false;
  return true;
}

/** Run M4 from the starting corner. Search center first, then inset corners.
 * Collect immediately on detection. Return home after an empty search; false
 * reports faults, incomplete coverage, or fewer blocks than required.
 */
bool runMilestone4() {
  stopDriving(); motionFault = false;
  if (!blockInside(START_X_CM, START_Y_CM) || !clawStateKnown || !prepareTagMode() ||
      CORNER_INSET_CM < BODY_CLEARANCE_CM || CORNER_INSET_CM >= CENTER_CM ||
      EXPECTED_BLOCKS < 0 || EXPECTED_BLOCKS == 1 || EXPECTED_BLOCKS > 4) return false;
  resetOdometry();
  for (int id = 1; id <= TAG_COUNT; ++id) tagMap[id] = LearnedTag{};
  if (!setClawOpen(true)) return false;
  moveServo(SERVO_DOWN); delay(SERVO_SETTLE_MS);
  const float lo = CORNER_INSET_CM, hi = FIELD_CM - lo;
  // Visit the four corners in order; midpoint fallback helps with blocked views.
  const float points[9][2] = {{CENTER_CM,CENTER_CM},{lo,lo},{hi,lo},{hi,hi},{lo,hi},
    {CENTER_CM,lo},{hi,CENTER_CM},{CENTER_CM,hi},{lo,CENTER_CM}};
  int removed = 0;
  // At most four collections plus a final empty search.
  for (int pass = 0; pass < 5; ++pass) {
    bool collected = false, incomplete = false, failedPickup = false;
    for (int station = 0; station < 9; ++station) {
      // Four corners plus center cover the nominal range; use edge midpoints
      // only if a viewpoint was blocked or a pickup failed.
      if (station >= 5 && !incomplete && !failedPickup &&
          removed >= 2 && (EXPECTED_BLOCKS == 0 || removed == EXPECTED_BLOCKS)) break;
      Serial.print(F("Search station ")); Serial.println(station + 1);
      int reached = goInterior(points[station][0], points[station][1]);
      if (reached < 0) return false;
      if (reached == 0) {
        incomplete = true;
        Serial.println(F("Viewpoint blocked; scan from safe stopping point."));
      }
      if (!learnMap()) return false;
      printMap();
      if (!nearestBlock()) continue;
      if (removed >= 4) { Serial.println(F("Unexpected fifth block; inspect field.")); return false; }
      if (removeOneBlock()) { ++removed; collected = true; break; }
      // Retry from another viewpoint only if the claw never closed.
      if (motionFault || !clawIsOpen || !mapReady) return false;
      failedPickup = true;
      Serial.println(F("Pickup not completed; try another viewpoint."));
    }
    if (collected) continue; // Restart at the center after each removal.
    // A blocked view or failed pickup is not proof the playpen is empty.
    if (!returnHome()) return false;
    stopDriving(); printPose();
    Serial.print(F("Blocks removed: ")); Serial.println(removed);
    bool countOK = removed >= 2 && (EXPECTED_BLOCKS == 0 || removed == EXPECTED_BLOCKS);
    if (incomplete || failedPickup || !countOK)
      Serial.println(F("Search incomplete; inspect playpen for missed blocks."));
    return !incomplete && !failedPickup && countOK &&
           hypotf(poseX, poseY) <= 5.0f && fabsf(poseTheta) <= 5.0f * PI / 180.0f;
  }
  stopDriving(); Serial.println(F("Search limit reached; inspect field.")); return false;
}
