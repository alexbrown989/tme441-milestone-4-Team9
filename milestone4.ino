/* M4: remove each block via its closest boundary, then repeat the M3 tip.
 * Two same-axis, same-direction quarter turns should invert the cube.
 * Identical tags on all faces cannot confirm actual orientation.
 */

/** Choose nearest edge to a block center. x/y in field cm; ties deterministic. */
ExitPlan nearestExit(float x,float y){
  float distances[4]={x,FIELD_CM-x,y,FIELD_CM-y};
  int side=0;for(int i=1;i<4;++i)if(distances[i]<distances[side])side=i;
  if(side==0)return {PI,-DROP_OUTSIDE_CM,y,side};
  if(side==1)return {0,FIELD_CM+DROP_OUTSIDE_CM,y,side};
  if(side==2)return {-PI/2,x,-DROP_OUTSIDE_CM,side};
  return {PI/2,x,FIELD_CM+DROP_OUTSIDE_CM,side};
}

/** Center block id by turning; write the latest measurement to tag. Return success. */
bool faceBlock(int id,TagPose &tag){
  for(int attempt=0;attempt<8;++attempt){
    tag=rangeAndHeadingToTag(id);
    if(tag.status!=1)return false;
    if(fabsf(tag.heading)<=2.0f)return true;
    if(!rotateCCW(constrain(tag.heading,-10.0f,10.0f)))return false;
    delay(100);
  }
  return false;
}

/** Predict endpoint and check field limits + mapped obstacles before straight motion.
 * cm is signed travel; id is the ignored target; outside permits boundary crossing.
 * Return true on completed motion.
 */
bool checkedStraight(float cm,int id,bool outside){
  float x,y;fieldPosition(x,y);
  float nx=x+cm*cosf(poseTheta),ny=y+cm*sinf(poseTheta);
  if((!outside&&!insideField(nx,ny))||!clearSegment(x,y,nx,ny,id))return false;
  return driveDistance(cm);
}

/** Sonar approach from a centered tag. Reuses M3 staging and offset geometry.
 * id selects the block; outside permits boundary crossing during regrip.
 * Return true when grip/lift commands finish. Camera and sonar ranges must agree.
 */
bool gripBlock(int id,bool outside){
  if(!clawStateKnown||!setClawOpen(true))return false;
  moveServo(SERVO_DOWN);delay(SERVO_SETTLE_MS);
  TagPose tag;
  if(!faceBlock(id,tag))return false;
  float gap=readSonarCm();
  float predicted=tag.range+CAMERA_FORWARD_CM-SONAR_FORWARD_CM;
  if(gap<0||fabsf(gap-predicted)>TAG_SONAR_MATCH_CM)return false;
  for(int i=0;i<8&&fabsf(gap-STAGING_DEPTH_CM)>STAGING_TOL_CM;++i){
    float step=constrain(gap-STAGING_DEPTH_CM,-MAX_APPROACH_STEP_CM,MAX_APPROACH_STEP_CM);
    if(!checkedStraight(step,id,outside))return false;
    float next=readSonarCm();
    if(next<0||fabsf(next-STAGING_DEPTH_CM)>=fabsf(gap-STAGING_DEPTH_CM)-0.25f)return false;
    gap=next;
  }
  if(fabsf(gap-STAGING_DEPTH_CM)>STAGING_TOL_CM)return false;
  // M3 rightward shift: check the lateral endpoint before rotating.
  float x,y;fieldPosition(x,y);float shift=-CLAW_LEFT_OFFSET_CM;
  float nx=x-shift*sinf(poseTheta),ny=y+shift*cosf(poseTheta);
  if((!outside&&!insideField(nx,ny))||!clearSegment(x,y,nx,ny,id))return false;
  if(!shiftSideways(shift)||!checkedStraight(gap-GRIP_DEPTH_CM,id,outside))return false;
  if(!setClawOpen(false))return false;
  moveServo(SERVO_LIFT);delay(SERVO_SETTLE_MS);
  return true;
}

/** Find an interior staging pose for block id; return true if reached and visible. */
bool stageForBlock(int id){
  float bx=tagMap[id].x,by=tagMap[id].y;
  float d=SONAR_FORWARD_CM+STAGING_DEPTH_CM+BLOCK_WIDTH_CM/2;
  float x,y;fieldPosition(x,y);
  float preferred=atan2f(by-y,bx-x);
  // Try the direct approach first, then alternate angles around the block.
  const int offsets[8]={0,1,-1,2,-2,3,-3,4};
  for(int i=0;i<8;++i){
    float h=preferred+offsets[i]*PI/4;
    float sx=bx-d*cosf(h),sy=by-d*sinf(h);
    if(!insideField(sx,sy)||!insideField(sx+12*cosf(h)+CLAW_LEFT_OFFSET_CM*sinf(h),sy+12*sinf(h)-CLAW_LEFT_OFFSET_CM*cosf(h)))continue;
    if(!routeInside(sx,sy,id)){if(motionFault)return false;continue;}
    if(!faceHeading(h))return false;
    TagPose tag=rangeAndHeadingToTag(id);
    if(tag.status==1)return true;
    if(tag.status==-2)return false;
  }
  return false;
}

/** Carry block id toward exit and release once. Write estimated dropX/Y (cm).
 * Return true on command completion. No sonar while loaded (payload may block it).
 */
bool firstTip(int id,const ExitPlan &exit,float &dropX,float &dropY){
  // Turn at the pickup position and take the direct outward route.
  float ax,ay;fieldPosition(ax,ay);
  if(!insideField(ax,ay)||!clearSegment(ax,ay,ax,ay,id)||!faceHeading(exit.heading))return false;
  float x,y;fieldPosition(x,y);
  float reach=LIFTED_CUBE_REACH_CM;
  // Axle stop so the lifted block center is outside the nearest edge.
  float distance=(exit.x-x)*cosf(exit.heading)+(exit.y-y)*sinf(exit.heading)-reach;
  if(distance<0)distance=0;
  if(!checkedStraight(distance,id,true))return false;
  if(!setClawOpen(true))return false;
  delay(FLIP_SETTLE_MS);
  fieldPosition(x,y);
  dropX=x+reach*cosf(poseTheta)-CLAW_LEFT_OFFSET_CM*sinf(poseTheta);
  dropY=y+reach*sinf(poseTheta)+CLAW_LEFT_OFFSET_CM*cosf(poseTheta);
  Serial.println(F("Tip 1 commanded; reacquire same block."));
  return true;
}

/** Reacquire released block from the same outward direction and tip again.
 * id selects the block; exit gives the outward heading; dropX/Y receive estimated cm.
 * Return true on command completion, not proof of the second physical tip.
 */
bool secondTip(int id,const ExitPlan &exit,float &dropX,float &dropY){
  if(!checkedStraight(-FLIP_RETREAT_CM,id,true))return false;
  // Camera/sonar centerline is right of claw; undo shift at safe distance.
  float x0,y0;fieldPosition(x0,y0);
  float sx=x0-CLAW_LEFT_OFFSET_CM*sinf(poseTheta),sy=y0+CLAW_LEFT_OFFSET_CM*cosf(poseTheta);
  if(!clearSegment(x0,y0,sx,sy,id)||!shiftSideways(CLAW_LEFT_OFFSET_CM)||!faceHeading(exit.heading))return false;
  if(!gripBlock(id,true))return false;
  if(!checkedStraight(SECOND_FLIP_FORWARD_CM,id,true))return false;
  if(!setClawOpen(true))return false;
  delay(FLIP_SETTLE_MS);
  float x,y;fieldPosition(x,y);
  float reach=LIFTED_CUBE_REACH_CM;
  dropX=x+reach*cosf(poseTheta)-CLAW_LEFT_OFFSET_CM*sinf(poseTheta);
  dropY=y+reach*sinf(poseTheta)+CLAW_LEFT_OFFSET_CM*cosf(poseTheta);
  Serial.println(F("Tip 2 commanded; physical inversion not sensed."));
  return true;
}

/** Return true if cube center x,y (cm) clears edge side (0=left,1=right,2=bottom,3=top). */
bool outsideEdge(float x,float y,int side){
  float half=BLOCK_WIDTH_CM/2;
  if(side==0)return x<=-half;
  if(side==1)return x>=FIELD_CM+half;
  if(side==2)return y<=-half;
  return y>=FIELD_CM+half;
}

/** Reverse inward after releasing block id; return true once inside the search inset. */
bool retreatInside(int id){
  for(int i=0;i<8;++i){
    float x,y;fieldPosition(x,y);
    if(insideField(x,y)&&i>0)return true;
    if(!checkedStraight(-FLIP_RETREAT_CM,id,true))return false;
  }
  return false;
}

/** Remove nearest learned pending block; mark removed only after both tips.
 * On failure, stop and preserve any grip. Return command completion, not proof.
 */
bool removeOneBlock(){
  if(!mapReady||!prepareTagMode()||!clawStateKnown||!clawIsOpen)return false;
  float x,y;fieldPosition(x,y);
  int id=0;float best=1e9;
  for(int k=1;k<=TAG_COUNT;++k){
    if(!tagMap[k].seen||tagMap[k].removed)continue;
    float d=hypotf(tagMap[k].x-x,tagMap[k].y-y);
    if(d<best){id=k;best=d;}
  }
  if(!id)return false;
  ExitPlan exit=nearestExit(tagMap[id].x,tagMap[id].y);
  Serial.print(F("Removing ID "));Serial.println(id);
  float dx,dy;
  bool ok=stageForBlock(id);
  if(!ok)Serial.println(F("No safe staging route or target not visible."));
  if(ok){ok=gripBlock(id,false);if(!ok)Serial.println(F("Pickup approach failed."));}
  if(ok){ok=firstTip(id,exit,dx,dy);if(!ok)Serial.println(F("First extraction/tip failed."));}
  if(ok){ok=secondTip(id,exit,dx,dy);if(!ok)Serial.println(F("Second pickup/tip failed."));}
  if(ok){ok=outsideEdge(dx,dy,exit.side)&&retreatInside(id);if(!ok)Serial.println(F("Outside drop estimate or retreat failed."));}
  if(!ok){
    stopDriving();Serial.println(F("Removal stopped; inspect cube and grip before reset."));return false;
  }
  tagMap[id].removed=true;tagMap[id].x=dx;tagMap[id].y=dy;
  moveServo(SERVO_LIFT);delay(SERVO_SETTLE_MS);
  return true;
}

/** Run full M4 from the physical start; return true if the estimated mission finishes. */
bool runMilestone4(){
  stopDriving();
  if(!clawStateKnown||!insideField(START_X_CM,START_Y_CM)||SCAN_INSET_CM<BODY_CLEARANCE_CM||
     SCAN_INSET_CM>=FIELD_CM/2||fabsf(CAMERA_LEFT_CM-SONAR_LEFT_CM)>2.0f||
     EXPECTED_BLOCKS<0||EXPECTED_BLOCKS==1||EXPECTED_BLOCKS>4||FLIPS_REQUIRED!=2)return false;
  resetOdometry();for(int id=1;id<=TAG_COUNT;++id)tagMap[id]=LearnedTag{};
  if(!setClawOpen(true))return false;
  int removed=0; // Count completed two-tip removals, not physically verified inversions.
  for(int pass=0;pass<5;++pass){
    int removedBeforePass=removed;
    // Re-scan after removals to find blocks that may have been hidden earlier.
    bool coverage=learnMap();
    if(!mapReady)return false;
    while(remainingBlocks()>0&&removed<4){if(!removeOneBlock())return false;++removed;}
    if(remainingBlocks()>0)return false;
    if(removed>=2 && ((EXPECTED_BLOCKS>0&&removed==EXPECTED_BLOCKS)||
        (EXPECTED_BLOCKS==0&&coverage&&pass>0&&removed==removedBeforePass))){
      if(!routeInside(START_X_CM,START_Y_CM,0)||!faceHeading(0))return false;
      moveServo(SERVO_DOWN);delay(SERVO_SETTLE_MS);stopDriving();printPose();
      Serial.print(F("Removal sequences completed: "));Serial.println(removed);
      return true;
    }
    if(EXPECTED_BLOCKS>0&&removed>EXPECTED_BLOCKS)return false;
  }
  stopDriving();Serial.println(F("Coverage/count incomplete; inspect playpen."));return false;
}
