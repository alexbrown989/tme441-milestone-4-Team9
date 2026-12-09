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
    tag=readBlockTag(id);
    if(tag.status!=1){if(tag.status==-2)motionFault=true;return false;}
    if(fabsf(tag.heading)<=3.0f)return true;
    if(!rotateCCW(constrain(0.75f*tag.heading,-10.0f,10.0f))){if(searchStopReason!=2)motionFault=true;return false;}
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
  bool previousGuard=guardField;
  guardField=!outside;
  bool ok=driveDistance(cm);
  guardField=previousGuard;
  if(!ok && searchStopReason!=2) motionFault=true;
  return ok;
}

/** Sonar approach from a centered tag. Reuses M3 staging and offset geometry.
 * id selects the block; outside permits boundary crossing during regrip.
 * Return true when grip/lift commands finish. Camera and sonar ranges must agree.
 */
bool gripBlock(int id,bool outside){
  if(!clawStateKnown||!setClawOpen(true))return false;
  moveServo(SERVO_DOWN);delay(SERVO_SETTLE_MS);
  TagPose tag;
  if(!faceBlock(id,tag)){Serial.println(F("Pickup: cannot center tag."));return false;}
  float gap=-1;
  // Centered camera identifies the block; ultrasound sets actual gripping distance.
  // For a distant visible tag, advance in short steps until the echo is usable.
  for(int i=0;i<10;++i){
    if(!faceBlock(id,tag)){Serial.println(F("Pickup: cannot center tag."));return false;}
    gap=readSonarCm();
    Serial.print(F("Pickup echo cm="));Serial.print(gap,1);Serial.print(F(" camera cm="));Serial.println(tag.range,1);
    if(gap>=2){
      // Reject a much closer echo (likely a different obstruction).
      if(gap+max(TAG_SONAR_MATCH_CM,0.50f*tag.range)<tag.range){Serial.println(F("Pickup: echo may be another obstacle."));return false;}
      // Use the echo to refine the block center, not the tag-size estimate.
      float x,y;fieldPosition(x,y);
      float forward=SONAR_FORWARD_CM+gap+BLOCK_WIDTH_CM/2;
      float bx=x+forward*cosf(poseTheta)-SONAR_LEFT_CM*sinf(poseTheta);
      float by=y+forward*sinf(poseTheta)+SONAR_LEFT_CM*cosf(poseTheta);
      if(!outside&&(bx<-BLOCK_WIDTH_CM/2||by<-BLOCK_WIDTH_CM/2||bx>FIELD_CM+BLOCK_WIDTH_CM/2||by>FIELD_CM+BLOCK_WIDTH_CM/2)){
        Serial.println(F("Centered sonar places target outside playpen."));return false;
      }
      tagMap[id].seen=true;tagMap[id].x=bx;tagMap[id].y=by;tagMap[id].quality=0;
      if(fabsf(gap-STAGING_DEPTH_CM)<=STAGING_TOL_CM)break;
      float step=constrain(gap-STAGING_DEPTH_CM,-MAX_APPROACH_STEP_CM,MAX_APPROACH_STEP_CM);
      if(!checkedStraight(step,id,outside)){Serial.println(F("Pickup: approach blocked."));return false;}
      float next=readSonarCm();
      if(next<0||fabsf(next-STAGING_DEPTH_CM)>=fabsf(gap-STAGING_DEPTH_CM)-0.25f){Serial.println(F("Pickup: echo lost or no progress."));return false;}
    } else {
      if(tag.range<70.0f){Serial.println(F("Pickup: nearby echo missing."));return false;} // Nearby lost echo is not permission to drive.
      if(!checkedStraight(15.0f,id,outside))return false;
    }
  }
  if(gap<0||fabsf(gap-STAGING_DEPTH_CM)>STAGING_TOL_CM)return false;
  // M3 rightward shift: check the lateral endpoint before rotating.
  float x,y;fieldPosition(x,y);float shift=-CLAW_LEFT_OFFSET_CM;
  float nx=x-shift*sinf(poseTheta),ny=y+shift*cosf(poseTheta);
  if((!outside&&!insideField(nx,ny))||!clearSegment(x,y,nx,ny,id))return false;
  bool oldGuard=guardField;guardField=!outside;
  bool shifted=shiftSideways(shift);guardField=oldGuard;
  if(!shifted){if(searchStopReason!=2)motionFault=true;return false;}
  if(!checkedStraight(gap-GRIP_DEPTH_CM,id,outside))return false;
  if(!setClawOpen(false))return false;
  moveServo(SERVO_LIFT);delay(SERVO_SETTLE_MS);
  return true;
}

/** Find an interior staging pose for block id; return true if reached and visible. */
bool stageForBlock(int id){
  if(!tagMap[id].seen)return false;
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
    if(!faceHeading(h)){if(searchStopReason!=2)motionFault=true;return false;}
    TagPose tag=readBlockTag(id);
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
  if(!insideField(ax,ay)||!clearSegment(ax,ay,ax,ay,id))return false;
  guardField=true;
  bool turned=faceHeading(exit.heading);guardField=false;
  if(!turned)return false;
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

/** Remove the detected ID first, or the nearest pending ID for manual T.
 * Retry safe staging approaches only before closing. Never retry a partly tipped cube.
 */
bool removeOneBlock(){
  if(!mapReady||!prepareTagMode()||!clawStateKnown||!clawIsOpen)return false;
  float x,y;fieldPosition(x,y);
  int id=searchHitId;float best=1e9;
  if(!id)for(int k=1;k<=TAG_COUNT;++k){
    if(!tagMap[k].seen||tagMap[k].removed||deferred[k])continue;
    float d=hypotf(tagMap[k].x-x,tagMap[k].y-y);
    if(d<best){id=k;best=d;}
  }
  if(!id)return false;
  searchActive=false;searchStopReason=0;motionFault=false;searchHitId=0;
  guardField=true;
  Serial.print(F("Collecting ID "));Serial.println(id);
  // Try direct visual alignment before relying on approximate learned coordinates.
  TagPose tag=readBlockTag(id);
  if(tag.status==-2)motionFault=true;
  bool ok=tag.status==1&&gripBlock(id,false);
  if(!ok&&clawIsOpen&&!motionFault){
    guardField=false;
    if(searchStopReason==2&&!recoverInside()){motionFault=true;return false;}
    searchStopReason=0;guardField=true;
    moveServo(SERVO_LIFT);delay(SERVO_SETTLE_MS);
    ok=stageForBlock(id)&&gripBlock(id,false);
  }
  guardField=false;
  if(!ok){
    stopDriving();
    if(clawIsOpen&&!motionFault){
      if(!recoverInside())motionFault=true;
      deferred[id]=true;
      Serial.println(F("Pickup blocked or range invalid; defer ID for next sweep."));
    }
    return false;
  }
  // Sonar-refined block position is used to select the nearest edge.
  ExitPlan exit=nearestExit(tagMap[id].x,tagMap[id].y);
  float dx,dy;
  ok=firstTip(id,exit,dx,dy);
  if(!ok)Serial.println(F("First extraction/tip failed."));
  if(ok){ok=secondTip(id,exit,dx,dy);if(!ok)Serial.println(F("Second pickup/tip failed."));}
  if(ok){ok=outsideEdge(dx,dy,exit.side)&&retreatInside(id);if(!ok)Serial.println(F("Outside drop estimate or retreat failed."));}
  if(!ok){
    stopDriving();motionFault=true;
    Serial.println(F("Removal stopped; inspect cube and grip before reset."));return false;
  }
  tagMap[id].removed=true;tagMap[id].x=dx;tagMap[id].y=dy;
  moveServo(SERVO_LIFT);delay(SERVO_SETTLE_MS);
  return true;
}

/** Run adaptive M4 from the physical start. Return true on estimated completion. */
bool runMilestone4(){
  stopDriving();
  if(!clawStateKnown||!insideField(START_X_CM,START_Y_CM)||SCAN_INSET_CM<BODY_CLEARANCE_CM||
     SCAN_INSET_CM>=FIELD_CM/2||fabsf(CAMERA_LEFT_CM-SONAR_LEFT_CM)>2.0f||
     EXPECTED_BLOCKS<0||EXPECTED_BLOCKS==1||EXPECTED_BLOCKS>4||FLIPS_REQUIRED!=2)return false;
  resetOdometry();scanCursor=0;sweepIncomplete=false;
  for(int id=1;id<=TAG_COUNT;++id){tagMap[id]=LearnedTag{};deferred[id]=false;}
  if(!setClawOpen(true))return false;
  int removed=0;
  for(int pass=0;pass<MAX_SEARCH_PASSES;++pass){
    int removedBeforePass=removed;
    bool coverage=false,hadDeferral=false;
    // A detection interrupts the sweep; collect now and then resume its cursor.
    // Limit interruptions per pass so faults cannot create endless retries.
    for(int interruption=0;interruption<2*TAG_COUNT+SCAN_ROWS*SCAN_ROWS;++interruption){
      coverage=learnMap(true);
      if(!mapReady||motionFault)return false;
      if(searchHitId){
        if(removed>=4){Serial.println(F("Unexpected additional tag; inspect field."));return false;}
        if(removeOneBlock())++removed;
        else if(motionFault||!clawIsOpen)return false;
        else hadDeferral=true;
        continue;
      }
      if(searchStopReason==2)continue;
      break;
    }
    for(int id=1;id<=TAG_COUNT;++id)if(deferred[id])hadDeferral=true;
    if(removed>=2 && !hadDeferral && remainingBlocks()==0 &&
       ((EXPECTED_BLOCKS>0&&removed==EXPECTED_BLOCKS)||(EXPECTED_BLOCKS==0&&coverage&&removed==removedBeforePass))){
      guardField=true;searchStopReason=0;
      bool home=routeInside(START_X_CM,START_Y_CM,0)&&faceHeading(0);
      guardField=false;stopDriving();
      updateOdometry();
      if(!home||hypotf(poseX,poseY)>5.0f||fabsf(poseTheta*180.0f/PI)>5.0f)return false;
      moveServo(SERVO_DOWN);delay(SERVO_SETTLE_MS);printPose();
      Serial.print(F("Removal sequences completed: "));Serial.println(removed);
      return true;
    }
    // Failed, ungripped IDs get another opportunity from a different viewpoint.
    for(int id=1;id<=TAG_COUNT;++id)deferred[id]=false;
    scanCursor=0;sweepIncomplete=false;
  }
  stopDriving();Serial.println(F("Coverage/count incomplete; inspect playpen."));return false;
}
