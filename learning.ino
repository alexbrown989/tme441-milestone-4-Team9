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

/** Clear map validity after a different mission changes the reference frame. */
void invalidateMap() { mapReady = false; }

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

/** Map tag ID and camera measurement to a block center; return true if accepted. */
bool rememberTag(int id, const TagPose &tag) {
  if (id<1 || id>TAG_COUNT || tag.status!=1 || !isfinite(tag.range) ||
      !isfinite(tag.heading) || tag.range<10 || tag.range>MAP_MAX_RANGE_CM ||
      fabsf(tag.heading)>25 || tagMap[id].removed) return false;
  float x,y; fieldPosition(x,y);
  // Approximate center from front face: half a cube farther along the viewing ray.
  float forward = CAMERA_FORWARD_CM + tag.range + BLOCK_WIDTH_CM/2;
  float left = CAMERA_LEFT_CM + tag.range*tanf(tag.heading*PI/180.0f);
  x += forward*cosf(poseTheta)-left*sinf(poseTheta);
  y += forward*sinf(poseTheta)+left*cosf(poseTheta);
  if (x<0 || y<0 || x>FIELD_CM || y>FIELD_CM) return false;
  LearnedTag &entry=tagMap[id];
  // Prefer close, centered observations to reduce perspective error.
  float quality=tag.range+2*fabsf(tag.heading);
  if (!entry.seen || quality<entry.quality) { entry.x=x; entry.y=y; entry.quality=quality; }
  entry.seen=true; ++entry.observations; return true;
}

/** Read all 12 possible IDs at a stationary viewpoint. False on camera error. */
bool observeTags() {
  for (int id=1;id<=TAG_COUNT;++id) {
    if (tagMap[id].removed) continue;
    TagPose tag=rangeAndHeadingToTag(id);
    if (tag.status==-2) return false;
    rememberTag(id,tag);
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

/** Move to field coordinates x, y (cm), ignoring the selected block ID.
 * Return -1 on motion failure, 0 if blocked, 1 if arrived.
 * outside permits brief boundary crossing; sonar enables forward range checks. Sonar is disabled
 * while carrying because it may see the payload. No echo does not prove clearance.
 */
int directWaypoint(float x,float y,int ignore,bool outside,bool sonar) {
  float ax,ay;fieldPosition(ax,ay);
  if(!isfinite(x)||!isfinite(y)||(!outside&&(!insideField(ax,ay)||!insideField(x,y)))||
      !clearSegment(ax,ay,x,y,ignore)) return 0;
  float d=hypotf(x-ax,y-ay);
  if(d<0.5f)return 1;
  if(!faceHeading(atan2f(y-ay,x-ax))){motionFault=true;return -1;}
  while(d>0.5f) {
    float step=min(d,MAP_DRIVE_STEP_CM);
    if(sonar){float gap=readSonarCm();if(gap>=0&&gap<step+BODY_CLEARANCE_CM-SONAR_FORWARD_CM)return 0;}
    if(!driveDistance(step)){motionFault=true;return -1;}
    d-=step;
  }
  return 1;
}

/** Route to an in-field waypoint, trying one intermediate grid point if blocked.
 * x, y are field coordinates in cm; ignore is the current block ID (0 = none).
 * Return false on blocked route or motion failure.
 */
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

/** Scan 360 degrees from a safe station. Returns false on motion/camera failure. */
bool scanStation() {
  float x,y;fieldPosition(x,y);
  if(!insideField(x,y))return false;
  float initial=poseTheta;
  int count=(int)ceilf(360.0f/MAP_SCAN_ANGLE_DEG);
  for(int i=0;i<count;++i){
    if(!observeTags()||!faceHeading(initial+(i+1)*2*PI/count))return false;
    delay(100);
  }
  return true;
}

/** Scan an inset 3x3 grid, retaining active IDs. Blocked stations are skipped.
 * Returns true only for a completed sweep; a skipped station prevents a clear claim.
 */
bool learnMap() {
  mapReady=false; motionFault=false;
  if(!prepareTagMode()||!clawStateKnown||!clawIsOpen||SCAN_ROWS<2||MAP_SCAN_ANGLE_DEG<=0)return false;
  moveServo(SERVO_LIFT);delay(SERVO_SETTLE_MS);
  // Retain prior observations until removed, even if occluded on this sweep.
  bool complete=true;
  for(int row=0;row<SCAN_ROWS;++row){
    for(int j=0;j<SCAN_ROWS;++j){
      int col=row%2?SCAN_ROWS-1-j:j;
      float x=SCAN_INSET_CM+col*(FIELD_CM-2*SCAN_INSET_CM)/(SCAN_ROWS-1);
      float y=SCAN_INSET_CM+row*(FIELD_CM-2*SCAN_INSET_CM)/(SCAN_ROWS-1);
      if(!routeInside(x,y,0)){if(motionFault){stopDriving();return false;}complete=false;continue;}
      if(!scanStation()){stopDriving();mapReady=false;return false;}
    }
  }
  stopDriving();mapReady=true;printMap();
  if(!complete)Serial.println(F("Some scan stations blocked; coverage incomplete."));
  return complete;
}
