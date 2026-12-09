/* M4: search at launch and center; remove blocks to the return zone or nearest edge. */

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

/** Advance for the mechanical flip, then retrace each wheel's measured travel.
 * Return false if either movement fails or the estimated starting pose is not recovered.
 * Called only with a held cube; no release until the return is complete.
 */
bool flipAssist() {
  if (FLIP_ASSIST_CM <= 0) return true;
  stopDriving(); updateOdometry();
  float x0=poseX, y0=poseY, h0=poseTheta;
  long l0=enc_l.read(), r0=enc_r.read();
  if (!driveDistance(FLIP_ASSIST_CM)) { motionFault=true; return false; }
  const float cmPerTick=PI*WHEEL_DIAMETER_CM/ENCODER_TICKS_PER_WHEEL_REV;
  float dl=(enc_l.read()-l0)*cmPerTick, dr=(enc_r.read()-r0)*cmPerTick;
  Serial.print(F("Flip assist measured L/R cm=")); Serial.print(dl,2); Serial.print('/'); Serial.println(dr,2);
  if (dl<=0 || dr<=0 || !moveWheels(-dl,-dr)) { motionFault=true; return false; }
  updateOdometry();
  float error=hypotf(poseX-x0,poseY-y0);
  Serial.print(F("Flip assist return error cm=")); Serial.println(error,2);
  if(error>FLIP_RETURN_TOL_CM || fabsf(wrapAngle(poseTheta-h0))>3.0f*PI/180.0f) {
    motionFault=true; return false;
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
  // Lift starts the quarter-turn; a short measured forward/reverse completes it.
  moveServo(SERVO_LIFT); delay(SERVO_SETTLE_MS);
  float ax,ay; fieldPosition(ax,ay);
  if (!outside && !blockInside(ax+FLIP_ASSIST_CM*cosf(poseTheta),ay+FLIP_ASSIST_CM*sinf(poseTheta))) return false;
  return flipAssist();
}

/** Estimate released cube center x,y (cm) using the lifted claw geometry. */
void dropPosition(float &x, float &y) {
  fieldPosition(x, y);
  x += LIFTED_CUBE_REACH_CM * cosf(poseTheta) - CLAW_LEFT_OFFSET_CM * sinf(poseTheta);
  y += LIFTED_CUBE_REACH_CM * sinf(poseTheta) + CLAW_LEFT_OFFSET_CM * cosf(poseTheta);
}

/** Carry the already flipped cube toward the selected edge and release.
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

/** Back up for pickup clearance, reacquire the same ID, lift and release.
 * id selects the original block; exit preserves the same outward direction.
 */
bool secondTip(int id, const ExitPlan &exit) {
  if (!checkedStraight(-FLIP_RETREAT_CM, true) || !shiftSideways(CLAW_LEFT_OFFSET_CM) ||
      !faceHeading(exit.heading)) return false;
  delay(SCAN_SETTLE_MS);
  if (!gripBlock(id, true)) return false;
  // The second lift flips the cube again; no additional push.
  float x,y; dropPosition(x,y);
  float half=BLOCK_WIDTH_CM/2;
  if (!(exit.side==0?x<=-half:exit.side==1?x>=FIELD_CM+half:exit.side==2?y<=-half:y>=FIELD_CM+half)) return false;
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

/** Count IDs already removed. Return number of occupied delivery slots. */
int removedCount() {
  int count = 0;
  for (int id = 1; id <= TAG_COUNT; ++id) if (tagMap[id].removed) ++count;
  return count;
}

/** Return the center X of slot 0..3, evenly spaced across the 50 cm rectangle. */
float returnSlotX(int slot) {
  return RETURN_MIN_X_CM + (slot + 0.5f) * (RETURN_MAX_X_CM - RETURN_MIN_X_CM) / 4.0f;
}

/** True when a cube center x,y leaves room for its full rotated footprint. */
bool cubeInReturnZone(float x, float y) {
  float r = BLOCK_WIDTH_CM * 0.707107f;
  return x >= RETURN_MIN_X_CM + r && x <= RETURN_MAX_X_CM - r &&
         y >= RETURN_MIN_Y_CM + r && y <= RETURN_MAX_Y_CM - r;
}

/** Distance from point px,py to the finite segment A-B (all cm). */
float pointSegmentDistance(float px, float py, float ax, float ay, float bx, float by) {
  float dx = bx-ax, dy = by-ay, dd = dx*dx+dy*dy;
  float u = dd > 0.001f ? constrain(((px-ax)*dx+(py-ay)*dy)/dd,0.0f,1.0f) : 0.0f;
  return hypotf(px-ax-u*dx,py-ay-u*dy);
}

/** Update nearby obstacle coordinates from visible tags, excluding held/removed IDs.
 * Return false on camera communication failure. Read only while stopped.
 */
bool checkCarryView(int held) {
  if (!cam.requestBlocks()) { motionFault = true; return false; }
  while (cam.available()) {
    HUSKYLENSResult b = cam.read();
    if (b.ID < 1 || b.ID > TAG_COUNT || isLandmarkID(b.ID) || b.ID == held || tagMap[b.ID].removed) continue;
    TagPose tag = blockTagPose(b);
    if (tag.status != 1) continue;
    float x,y; cameraBlockPosition(tag,x,y);
    if (blockInside(x,y)) { obstacleSeen[b.ID]=true; obstacleX[b.ID]=x; obstacleY[b.ID]=y; }
  }
  return true;
}

/** Check a straight loaded route from axle A to B, including forward claw reach.
 * id is the carried block. Known obstacles are inflated by the straight swept width.
 */
bool carryClear(float ax,float ay,float bx,float by,int id) {
  float d=hypotf(bx-ax,by-ay);
  if (d < 0.1f) return true;
  float ux=(bx-ax)/d,uy=(by-ay)/d;
  float reach=LIFTED_CUBE_REACH_CM + BLOCK_WIDTH_CM*0.707107f;
  for(int k=1;k<=TAG_COUNT;++k) {
    if(k==id || tagMap[k].removed || !obstacleSeen[k]) continue;
    if(pointSegmentDistance(obstacleX[k],obstacleY[k],ax,ay,bx+reach*ux,by+reach*uy)
       < CARRY_HALF_WIDTH_CM+BLOCK_WIDTH_CM/2) return false;
  }
  return true;
}

/** Check the estimated sweep before changing heading with a held cube. */
bool carryTurnClear(int id) {
  float x,y; fieldPosition(x,y);
  for(int k=1;k<=TAG_COUNT;++k) {
    if(k==id||tagMap[k].removed||!obstacleSeen[k]) continue;
    if(hypotf(obstacleX[k]-x,obstacleY[k]-y)<BODY_CLEARANCE_CM+BLOCK_WIDTH_CM/2) return false;
  }
  return true;
}

/** Back along the just-traversed pickup path to obtain turning clearance.
 * No rear sensor: stop if the known obstacle map blocks this short retreat.
 */
bool backForCarryTurn(int id) {
  for(int n=0;n<3;++n) {
    float x,y; fieldPosition(x,y);
    if(insideField(x,y)&&carryTurnClear(id)) return true;
    float nx=x-10.0f*cosf(poseTheta),ny=y-10.0f*sinf(poseTheta);
    if(!blockInside(nx,ny)) return false;
    for(int k=1;k<=TAG_COUNT;++k) {
      if(k==id||tagMap[k].removed||!obstacleSeen[k]) continue;
      if(pointSegmentDistance(obstacleX[k],obstacleY[k],x,y,nx,ny)<CARRY_HALF_WIDTH_CM+BLOCK_WIDTH_CM/2) return false;
    }
    if(!driveDistance(-10.0f)) { motionFault=true; return false; }
  }
  float x,y; fieldPosition(x,y);
  return insideField(x,y)&&carryTurnClear(id);
}

/** Move a loaded robot to an interior waypoint x,y (cm).
 * Return 1 reached, 0 blocked, -1 motor/camera failure. Check between short moves.
 */
int carryWaypoint(float x,float y,int id) {
  if (!insideField(x,y)) return 0;
  for (int n=0;n<20;++n) {
    float ax,ay; fieldPosition(ax,ay);
    float d=hypotf(x-ax,y-ay);
    if(d<=1.0f) return 1;
    if(!carryClear(ax,ay,x,y,id)) return 0;
    float heading=atan2f(y-ay,x-ax);
    if(fabsf(wrapAngle(heading-poseTheta))>5.0f*PI/180.0f&&!carryTurnClear(id)) return 0;
    // Skip tiny heading corrections that only cause extra braking.
    if(fabsf(wrapAngle(heading-poseTheta))>0.5f*PI/180.0f) {
      if(!faceHeading(heading)) return -1;
      delay(SCAN_SETTLE_MS);
    }
    if(!checkCarryView(id)) return -1;
    fieldPosition(ax,ay); d=hypotf(x-ax,y-ay);
    if(!carryClear(ax,ay,x,y,id)) return 0;
    float step=min(d,CARRY_STEP_CM);
    // An echo near the lifted payload may be the payload itself. A farther
    // obstruction shortens the next leg; stop if no useful clearance remains.
    float echo=readSonarCm();
    if(echo>=0 && echo<8.0f) return 0;
    if(echo>GRIP_DEPTH_CM+8.0f) step=min(step,echo-STAGING_DEPTH_CM);
    if(step<1.0f) return 0;
    Serial.print(F("Loaded leg cm=")); Serial.println(step,1);
    if(!checkedStraight(step,false)) return -1;
  }
  return 0;
}

/** Route to delivery staging x,y; try direct path then a small set of detours.
 * No corner search: these waypoints are only used if a loaded path is blocked.
 */
bool routeDelivery(float x,float y,int id) {
  int result=carryWaypoint(x,y,id);
  if(result!=0) return result==1;
  const float detour[5][2]={{75,75},{35,75},{115,75},{35,46},{115,46}};
  for(int i=0;i<5;++i) {
    float ax,ay; fieldPosition(ax,ay);
    float wx=detour[i][0],wy=detour[i][1];
    if(!carryClear(ax,ay,wx,wy,id)||!carryClear(wx,wy,x,y,id)) continue;
    result=carryWaypoint(wx,wy,id);
    if(result<0) return false;
    if(result==1) { result=carryWaypoint(x,y,id); if(result!=0) return result==1; }
  }
  Serial.println(F("Delivery route blocked; holding cube, inspect field."));
  return false;
}

/** Find an unoccupied slot with a clear approach, trying alternatives if blocked.
 * Return 0..3 on reaching staging and facing outward, -1 if none can be reached.
 */
int chooseReturnSlot(int id) {
  if(!checkCarryView(id)||!backForCarryTurn(id)) return -1;
  bool tried[4]={false,false,false,false};
  for(int attempt=0;attempt<4;++attempt) {
    int slot=-1; float best=1e9f, ax,ay; fieldPosition(ax,ay);
    for(int k=0;k<4;++k) {
      if(tried[k]) continue;
      float sx=returnSlotX(k), stageX=sx-CLAW_LEFT_OFFSET_CM;
      bool occupied=false;
      for(int j=1;j<=TAG_COUNT;++j) if(tagMap[j].removed&&fabsf(tagMap[j].x-sx)<6.25f) occupied=true;
      if(occupied||!carryClear(stageX,RETURN_STAGE_Y_CM,stageX,0,id)) continue;
      float d=hypotf(stageX-ax,RETURN_STAGE_Y_CM-ay);
      if(d<best) { best=d;slot=k; }
    }
    if(slot<0) return -1;
    tried[slot]=true;
    float stageX=returnSlotX(slot)-CLAW_LEFT_OFFSET_CM;
    if(!routeDelivery(stageX,RETURN_STAGE_Y_CM,id)) {
      if(motionFault) return -1;
      continue;
    }
    if(!carryTurnClear(id)) continue;
    if(!faceHeading(-PI/2)) return -1;
    delay(SCAN_SETTLE_MS);
    if(!checkCarryView(id)) return -1;
    fieldPosition(ax,ay);
    if(carryClear(ax,ay,ax,0,id)) return slot;
  }
  return -1;
}

/** True when the estimated cube fits the zone and clears prior drops. */
bool returnDropClear(float x,float y,float sx) {
  if (!cubeInReturnZone(x,y)||fabsf(x-sx)>RETURN_X_TOL_CM) return false;
  for(int k=1;k<=TAG_COUNT;++k) if(tagMap[k].removed &&
    hypotf(x-tagMap[k].x,y-tagMap[k].y)<BLOCK_WIDTH_CM*1.414214f) return false;
  return true;
}

/** Place one cube in a free return slot. Both lifts flip; the second release
 * normally happens in place. Return true on estimated placement, not inversion proof.
 */
bool organizedDelivery(int id) {
  int slot=chooseReturnSlot(id);
  if(slot<0) return false;
  float sx=returnSlotX(slot);
  float dx,dy; dropPosition(dx,dy);
  if(fabsf(dx-sx)>RETURN_X_TOL_CM) return false;
  // Deliver the first flipped cube. Aim nearer the center, not the outer edge.
  float travel=dy-RETURN_FIRST_Y_CM;
  if(travel<0||!checkedStraight(travel,true)||!setClawOpen(true)) return false;
  delay(FLIP_SETTLE_MS);
  Serial.println(F("Return zone: first release; regrip same ID."));
  if(!checkedStraight(-FLIP_RETREAT_CM,true)||!shiftSideways(CLAW_LEFT_OFFSET_CM)||!faceHeading(-PI/2)) return false;
  delay(SCAN_SETTLE_MS);
  if(!gripBlock(id,true)||!faceHeading(-PI/2)) return false;
  // The measured flip assist has already returned the chassis to its pickup pose.
  dropPosition(dx,dy);
  if(!returnDropClear(dx,dy,sx)) {
    Serial.print(F("Placement correction X=")); Serial.print(dx,2); Serial.print(F(" Y=")); Serial.print(dy,2); Serial.print(F(" slot=")); Serial.println(sx,2);
    // Only reposition if needed to fit the return rectangle, not to flip.
    travel=dy-RETURN_FINAL_Y_CM;
    float lateral=sx-dx;
    if(travel<0.5f || travel>18.0f || fabsf(lateral)>4.0f) return false;
    float correction=atan2f(lateral,travel);
    if(fabsf(correction)>35.0f*PI/180.0f) return false;
    if(!faceHeading(-PI/2+correction)||!checkedStraight(hypotf(travel,lateral),true)||!faceHeading(-PI/2)) return false;
    dropPosition(dx,dy);
    if(!returnDropClear(dx,dy,sx)) return false;
  } else {
    Serial.println(F("Second lift complete; release in place."));
  }
  if(!setClawOpen(true)) return false;
  delay(FLIP_SETTLE_MS);
  Serial.print(F("Return slot ")); Serial.print(slot+1); Serial.print(F(" estimated X="));
  Serial.print(dx,1); Serial.print(F(" Y=")); Serial.println(dy,1);
  if(!retreatInside()) return false;
  tagMap[id].x=dx; tagMap[id].y=dy;
  return true;
}

/** Remove the nearest visible eligible block. Return false on incomplete operation. */
bool removeOneBlock() {
  if (!mapReady || !clawStateKnown || !clawIsOpen) return false;
  int id=nearestBlock();
  if(!id || removedCount()>=4) return false;
  Serial.print(F("Collecting nearest ID ")); Serial.println(id);
  TagPose initial=readBlockTag(id);
  if(initial.status==-2) { motionFault=true; return false; }
  if(initial.status!=1&&!faceHeading(tagMap[id].bearing)) return false;
  delay(SCAN_SETTLE_MS);
  if(!gripBlock(id,false)) { Serial.println(F("Pickup failed; inspect staging/echo.")); return false; }
  // Never automatically retry a partly completed manipulation.
  mapReady=false;
  if(USE_RETURN_ZONE) {
    if(!organizedDelivery(id)) {
      Serial.println(F("Organized delivery incomplete; inspect cube before restart.")); return false;
    }
  } else {
    ExitPlan exit=nearestExit(tagMap[id].x,tagMap[id].y);
    if(!firstTip(exit)||!secondTip(id,exit)) return false;
    float dx,dy; dropPosition(dx,dy);
    float half=BLOCK_WIDTH_CM/2;
    bool outside=exit.side==0?dx<=-half:exit.side==1?dx>=FIELD_CM+half:exit.side==2?dy<=-half:dy>=FIELD_CM+half;
    if(!outside||!retreatInside()) return false;
    tagMap[id].x=dx; tagMap[id].y=dy;
  }
  tagMap[id].removed=true;
  obstacleSeen[id]=false;
  moveServo(SERVO_DOWN); delay(SERVO_SETTLE_MS);
  return true;
}

/** Search inward from the starting corner, stopping on the first eligible ID.
 * Do not spin toward the outside at the corner. Return false on camera/motor fault.
 */
bool launchSearch() {
  mapReady=false;
  Serial.println(F("Search at starting corner (inward views only)."));
  if(!prepareTagMode()) return false;
  for(int angle=0;angle<=90;angle+=15) {
    if(angle && !faceHeading(angle*PI/180.0f)) return false;
    delay(SCAN_SETTLE_MS);
    if(!observeTags()) return false;
    if(nearestBlock()) { mapReady=true; return true; }
  }
  return true;
}

/** Run the simplified mission: launch check, center search, collect, repeat, home.
 * Return false if counts are incomplete or a movement/manipulation fails.
 */
bool runMilestone4() {
  localizedMode=false;
  return runMissionCore(false);
}

/** Execute pickup/delivery from a known or localized field pose. */
bool runMissionCore(bool localized) {
  stopDriving(); motionFault=false;
  if(!blockInside(START_X_CM,START_Y_CM)||!clawStateKnown||!prepareTagMode()||
     EXPECTED_BLOCKS<0||EXPECTED_BLOCKS==1||EXPECTED_BLOCKS>4) return false;
  if(!localized) resetOdometry();
  for(int id=1;id<=TAG_COUNT;++id) { tagMap[id]=LearnedTag{}; obstacleSeen[id]=false; }
  if(!setClawOpen(true)) return false;
  moveServo(SERVO_DOWN); delay(SERVO_SETTLE_MS);
  if(localized) {
    // Start at the measured pose rather than pretending it is the home corner.
    if(!learnMap()) return false;
  } else if(!launchSearch()) return false;
  // If a tag was seen at launch, enter just far enough for a safe turn and
  // attempt it before proceeding to the center. Otherwise go directly to center.
  if(nearestBlock()) {
    float x,y; fieldPosition(x,y);
    if(!insideField(x,y)) {
      // Enter along the same diagonal used for the center trip. Do not turn
      // the claw toward a target until there is room for the M3 side shift.
      if(!faceHeading(atan2f(CENTER_CM-y,CENTER_CM-x))) return false;
      float d=24.0f;
      float echo=readSonarCm();
      if(echo>=0) d=min(d,max(0.0f,echo-STAGING_DEPTH_CM));
      float nx=x+d*cosf(poseTheta),ny=y+d*sinf(poseTheta);
      if(insideField(nx,ny) && d>0.5f && !driveDistance(d)) return false;
      fieldPosition(x,y);
    }
    if(insideField(x,y)) {
      if(!localized && !learnMap()) return false;
      if(nearestBlock()&&!removeOneBlock()) {
        if(motionFault||!clawIsOpen||!mapReady) return false;
        Serial.println(F("Launch pickup not staged; retry from center."));
      }
    } else {
      Serial.println(F("Launch target too close for safe turn; check center route."));
    }
  }
  for(int pass=0;pass<5;++pass) {
    Serial.println(F("Search at center."));
    int reached=goInterior(CENTER_CM,CENTER_CM);
    if(reached<0) return false;
    if(reached==0) Serial.println(F("Center route blocked; search from stopping point."));
    if(!learnMap()) return false;
    printMap();
    if(nearestBlock()) {
      if(removedCount()>=4||!removeOneBlock()) return false;
      continue;
    }
    // The requested two-view search cannot prove full coverage at 55 cm range.
    bool home=returnHome(); stopDriving(); printPose();
    int removed=removedCount();
    Serial.print(F("Blocks removed: ")); Serial.println(removed);
    bool countOK=removed>=2&&(EXPECTED_BLOCKS==0||removed==EXPECTED_BLOCKS);
    if(!countOK||reached==0) Serial.println(F("Search incomplete; inspect playpen for unseen blocks."));
    else Serial.println(F("No eligible tags at final viewpoint; inspect remaining field."));
    return home&&countOK&&reached==1;
  }
  stopDriving(); Serial.println(F("Search limit reached; inspect field.")); return false;
}
