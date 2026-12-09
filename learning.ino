/* M4: Learn block locations in field coordinates (+X forward, +Y left).
 * One ID = one block; all six faces share that ID. Removed IDs are ignored.
 */
struct LearnedTag {
  bool seen, removed; // Detection and completed removal flags.
  float x, y, quality; // Estimated center (cm); lower quality score is better.
  unsigned int observations; // Accepted camera observations.
};
LearnedTag tagMap[TAG_COUNT + 1] = {}; // Index by tag ID; index 0 is unused.
bool mapReady = false;
bool motionFault = false;
bool deferred[TAG_COUNT + 1] = {}; // Retry unreachable IDs on the next sweep.
int scanCursor = 0; // Resume the interrupted station after removing a block.
bool sweepIncomplete = false;
float recoveryTargetX = 0, recoveryTargetY = 0;

/** Clear map validity after a different mission changes the reference frame. */
void invalidateMap() { mapReady = false; scanCursor = 0; }

/** Select tag recognition; return true if communication succeeds. */
bool prepareTagMode() { return (cameraReady && tagMode) || initCamera(true); }

/** Return true if field coordinates x, y (cm) are inside the search inset. */
bool insideField(float x, float y) {
  return x >= BODY_CLEARANCE_CM && y >= BODY_CLEARANCE_CM &&
    x <= FIELD_CM-BODY_CLEARANCE_CM && y <= FIELD_CM-BODY_CLEARANCE_CM;
}

/** Update encoder pose and write current field coordinates (cm) to x and y. */
void fieldPosition(float &x, float &y) {
  updateOdometry(); x = START_X_CM + poseX; y = START_Y_CM + poseY;
}

/** Estimate a block center from the current pose and measured camera depth. */
bool rememberTag(int id, const TagPose &tag) {
  if (id<1 || id>TAG_COUNT || tag.status!=1 || !isfinite(tag.range) ||
      !isfinite(tag.heading) || tag.range<2 || tag.range>MAP_MAX_RANGE_CM ||
      fabsf(tag.heading)>30 || tagMap[id].removed) return false;
  float x,y; fieldPosition(x,y);
  float forward = CAMERA_FORWARD_CM + tag.range + BLOCK_WIDTH_CM/2;
  float left = CAMERA_LEFT_CM + tag.range*tanf(tag.heading*PI/180.0f);
  x += forward*cosf(poseTheta)-left*sinf(poseTheta);
  y += forward*sinf(poseTheta)+left*cosf(poseTheta);
  // A rough camera estimate near an edge is provisional; refine with sonar at pickup.
  if (x<-MAP_EDGE_TOL_CM || y<-MAP_EDGE_TOL_CM ||
      x>FIELD_CM+MAP_EDGE_TOL_CM || y>FIELD_CM+MAP_EDGE_TOL_CM) return false;
  float quality=tag.range+2*fabsf(tag.heading);
  LearnedTag &entry=tagMap[id];
  if (!entry.seen || quality<entry.quality) {
    entry.x=constrain(x,BLOCK_WIDTH_CM/2,FIELD_CM-BLOCK_WIDTH_CM/2);
    entry.y=constrain(y,BLOCK_WIDTH_CM/2,FIELD_CM-BLOCK_WIDTH_CM/2);
    entry.quality=quality;
  }
  entry.seen=true; ++entry.observations; return true;
}

/** Read all visible IDs in one frame; no sonar while wheels are moving.
 * When searching, choose the largest visible unfinished tag even if mapping fails.
 */
bool observeTags() {
  if (!cameraReady || !tagMode || !cam.requestBlocks()) {
    Serial.println(F("Camera scan request failed.")); return false;
  }
  TagPose tags[TAG_COUNT+1] = {};
  while (cam.available()) {
    HUSKYLENSResult b=cam.read();
    if (b.ID<1 || b.ID>TAG_COUNT || tagMap[b.ID].removed || deferred[b.ID]) continue;
    TagPose t=blockTagPose(b);
    if(t.status==1 && t.height>tags[b.ID].height) tags[b.ID]=t;
  }
  int best=0;
  for(int id=1;id<=TAG_COUNT;++id) {
    TagPose t=tags[id];
    if(t.status!=1) continue;
    rememberTag(id,t);
    if(!best || t.height>tags[best].height) best=id;
  }
  if(searchActive && best) {
    searchHitId=best;
    searchStopReason=1;
    Serial.print(F("Found ID ")); Serial.print(best);
    Serial.println(F(" - interrupt search now."));
  }
  return true;
}

/** Called at every wheel-control update. False means brake immediately.
 * Search polls the camera periodically; the field guard runs even between frames.
 */
bool checkM4Motion() {
  if(!guardField && !searchActive && !recoveringField) return true;
  float x,y; fieldPosition(x,y);
  if(recoveringField) {
    // Recovery is allowed only near the field and moves toward the safe inset.
    if(x<-MAX_RECOVERY_OUTSIDE_CM || y<-MAX_RECOVERY_OUTSIDE_CM ||
       x>FIELD_CM+MAX_RECOVERY_OUTSIDE_CM || y>FIELD_CM+MAX_RECOVERY_OUTSIDE_CM) return false;
    return true;
  }
  if(!insideField(x,y)) {
    searchStopReason=2; Serial.println(F("Boundary guard: braking.")); return false;
  }
  if(searchActive && millis()-lastSearchPoll>=SEARCH_POLL_MS) {
    lastSearchPoll=millis();
    if(!observeTags()) {searchStopReason=3;return false;}
    // Camera requests may consume time. Update pose again before continuing.
    fieldPosition(x,y);
    if(!insideField(x,y)){searchStopReason=2;return false;}
    if(searchHitId)return false;
  }
  return true;
}

/** Count discovered blocks not yet removed. */
int remainingBlocks() {
  int n=0; for(int id=1;id<=TAG_COUNT;++id) if(tagMap[id].seen&&!tagMap[id].removed) ++n;
  return n;
}

/** Print map coordinates and removal status without moving. */
void printMap() {
  Serial.println(F("ID,X_cm,Y_cm,observations,status"));
  for(int id=1;id<=TAG_COUNT;++id) {
    if(!tagMap[id].seen) continue;
    Serial.print(id);Serial.print(',');Serial.print(tagMap[id].x,1);Serial.print(',');
    Serial.print(tagMap[id].y,1);Serial.print(',');Serial.print(tagMap[id].observations);
    Serial.println(tagMap[id].removed?F(",REMOVED"):F(",PENDING"));
  }
}

/** Return distance (cm) from point (px, py) to segment (ax, ay)-(bx, by). */
float segmentDistance(float px,float py,float ax,float ay,float bx,float by) {
  float dx=bx-ax,dy=by-ay,den=dx*dx+dy*dy;
  float t=den>0?constrain(((px-ax)*dx+(py-ay)*dy)/den,0.0f,1.0f):0;
  return hypotf(px-ax-t*dx,py-ay-t*dy);
}

/** Return true if segment A-B clears mapped blocks; ignore is the target ID (0 = none). */
bool clearSegment(float ax,float ay,float bx,float by,int ignore) {
  for(int id=1;id<=TAG_COUNT;++id) {
    if(id==ignore || !tagMap[id].seen) continue;
    if(segmentDistance(tagMap[id].x,tagMap[id].y,ax,ay,bx,by)<BODY_CLEARANCE_CM+BLOCK_WIDTH_CM/2) return false;
  }
  return true;
}

/** Turn to absolute field heading in radians. Return motion success. */
bool faceHeading(float heading) {
  updateOdometry(); return rotateCCW(wrapAngle(heading-poseTheta)*180.0f/PI);
}

/** Recover a slightly out-of-inset axle estimate toward the safe interior.
 * Stop for large estimated overshoots or a blocked recovery route.
 * Returns true when back inside. Encoder-only estimate, not a wall sensor.
 */
bool recoverInside() {
  float x,y;fieldPosition(x,y);
  if(insideField(x,y))return true;
  if(x<-MAX_RECOVERY_OUTSIDE_CM||y<-MAX_RECOVERY_OUTSIDE_CM||
     x>FIELD_CM+MAX_RECOVERY_OUTSIDE_CM||y>FIELD_CM+MAX_RECOVERY_OUTSIDE_CM)return false;
  recoveryTargetX=constrain(x,BODY_CLEARANCE_CM+SEARCH_RECOVERY_PAD_CM,FIELD_CM-BODY_CLEARANCE_CM-SEARCH_RECOVERY_PAD_CM);
  recoveryTargetY=constrain(y,BODY_CLEARANCE_CM+SEARCH_RECOVERY_PAD_CM,FIELD_CM-BODY_CLEARANCE_CM-SEARCH_RECOVERY_PAD_CM);
  if(!clearSegment(x,y,recoveryTargetX,recoveryTargetY,0))return false;
  Serial.println(F("Correcting position toward playpen interior."));
  bool savedSearch=searchActive,savedGuard=guardField;
  searchActive=false;guardField=false;recoveringField=true;
  bool ok=faceHeading(atan2f(recoveryTargetY-y,recoveryTargetX-x));
  float gap=ok?readSonarCm():-1;
  float d=hypotf(recoveryTargetX-x,recoveryTargetY-y);
  if(ok && (gap<0 || gap>d+BODY_CLEARANCE_CM-SONAR_FORWARD_CM))ok=driveDistance(d);
  else ok=false;
  recoveringField=false;searchActive=savedSearch;guardField=savedGuard;
  fieldPosition(x,y);return ok&&insideField(x,y);
}

/** Move to a waypoint (field cm). Return 1 arrived, 0 blocked, -1 stopped/fault.
 * Recheck pose, route and sonar after each segment. Search detects tags during motion.
 */
int directWaypoint(float x,float y,int ignore,bool outside,bool sonar) {
  if(!isfinite(x)||!isfinite(y)||(!outside&&!insideField(x,y)))return 0;
  for(int attempt=0;attempt<20;++attempt){
    float ax,ay;fieldPosition(ax,ay);
    if(!outside&&!insideField(ax,ay))return 0;
    float d=hypotf(x-ax,y-ay);
    if(d<0.8f)return 1;
    if(!clearSegment(ax,ay,x,y,ignore))return 0;
    if(!faceHeading(atan2f(y-ay,x-ax))){if(!searchStopReason)motionFault=true;return -1;}
    // A tag may become visible at the end of a turn, before the next drive.
    if(searchActive){
      if(!observeTags()){searchStopReason=3;return -1;}
      if(searchHitId)return -1;
    }
    fieldPosition(ax,ay);d=hypotf(x-ax,y-ay);
    float step=min(d,MAP_DRIVE_STEP_CM);
    if(sonar){float gap=readSonarCm();if(gap>=0&&gap<step+BODY_CLEARANCE_CM-SONAR_FORWARD_CM)return 0;}
    if(!driveDistance(step)){if(!searchStopReason)motionFault=true;return -1;}
  }
  return 0;
}

/** Route to an interior waypoint, trying intermediate grid points if blocked. */
bool routeInside(float x,float y,int ignore) {
  float ax,ay;fieldPosition(ax,ay);
  int result=directWaypoint(x,y,ignore,false,true);
  if(result!=0)return result==1;
  for(int row=0;row<SCAN_ROWS;++row) for(int col=0;col<SCAN_ROWS;++col){
    float gx=SCAN_INSET_CM+col*(FIELD_CM-2*SCAN_INSET_CM)/(SCAN_ROWS-1);
    float gy=SCAN_INSET_CM+row*(FIELD_CM-2*SCAN_INSET_CM)/(SCAN_ROWS-1);
    fieldPosition(ax,ay);
    if(!clearSegment(ax,ay,gx,gy,ignore)||!clearSegment(gx,gy,x,y,ignore))continue;
    result=directWaypoint(gx,gy,ignore,false,true);if(result<0)return false;
    if(result==1){result=directWaypoint(x,y,ignore,false,true);if(result!=0)return result==1;}
  }
  return false;
}

/** Scan a full circle in small turns, interrupting for new tags when enabled. */
bool scanStation(bool stopOnDetection) {
  float x,y;fieldPosition(x,y);if(!insideField(x,y))return false;
  float initial=poseTheta;
  // Short turns allow fresh observations and reduce heading overshoot.
  int count=(int)ceilf(360.0f/MAP_SCAN_ANGLE_DEG);
  for(int i=0;i<count;++i){
    if(!observeTags()){searchStopReason=3;return false;}
    if(stopOnDetection&&searchHitId)return false;
    if(!faceHeading(initial+(i+1)*2*PI/count))return false;
    delay(100);
  }
  return true;
}

/** Follow the inset S-grid and watch the camera during every search movement.
 * Return true only for a complete, unblocked sweep. A detection pauses at the
 * current cursor, so the next call resumes that part of the route.
 */
bool learnMap(bool stopOnDetection) {
  mapReady=false;motionFault=false;searchHitId=0;searchStopReason=0;
  if(!prepareTagMode()||!clawStateKnown||!clawIsOpen||SCAN_ROWS<2||MAP_SCAN_ANGLE_DEG<=0)return false;
  moveServo(SERVO_LIFT);delay(SERVO_SETTLE_MS);
  guardField=true;
  if(!recoverInside()){guardField=false;return false;}
  searchActive=stopOnDetection;lastSearchPoll=millis();
  // Check the current view before driving or turning.
  if(!observeTags())searchStopReason=3;
  while(!searchStopReason && scanCursor<SCAN_ROWS*SCAN_ROWS){
    int row=scanCursor/SCAN_ROWS,j=scanCursor%SCAN_ROWS;
    int col=row%2?SCAN_ROWS-1-j:j;
    float x=SCAN_INSET_CM+col*(FIELD_CM-2*SCAN_INSET_CM)/(SCAN_ROWS-1);
    float y=SCAN_INSET_CM+row*(FIELD_CM-2*SCAN_INSET_CM)/(SCAN_ROWS-1);
    if(!routeInside(x,y,0)){
      if(searchStopReason||motionFault)break;
      sweepIncomplete=true;++scanCursor;continue;
    }
    if(!scanStation(stopOnDetection)){
      if(!searchStopReason)motionFault=true;
      break;
    }
    ++scanCursor;
  }
  searchActive=false;guardField=false;stopDriving();
  if(searchStopReason==2){
    // A boundary interruption never counts as reaching the waypoint.
    if(!recoverInside())motionFault=true;
    else sweepIncomplete=true;
  }
  if(motionFault||searchStopReason==3)return false;
  mapReady=true;
  if(searchHitId){printMap();return false;}
  if(scanCursor<SCAN_ROWS*SCAN_ROWS)return false;
  bool complete=!sweepIncomplete;
  scanCursor=0;sweepIncomplete=false;
  printMap();return complete;
}
