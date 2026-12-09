/* Option 2: fit a field pose from the three larger M2 corner AprilTags.
 * The scan uses local encoder odometry. The fit maps that frame into field axes.
 */

/** Return true for reserved wall IDs when localization mode is enabled. */
bool isLandmarkID(int id) { return localizedMode && id>=1 && id<=3; }

/** Observe all three landmarks during a stationary-step revolution. Fit a rigid
 * transform from measured local landmark coordinates to their known field positions.
 * Return true after seeding field odometry, or false without starting the mission.
 */
bool localizeFromCorners() {
  stopDriving(); localizedMode=true; invalidateMap(); motionFault=false;
  if(!clawStateKnown || !clawIsOpen || !prepareTagMode()) return false;
  resetOdometry();
  moveServo(SERVO_DOWN); delay(SERVO_SETTLE_MS);
  float px[3]={},py[3]={},quality[3]={999,999,999};
  bool seen[3]={false,false,false};
  const int turns=(int)ceilf(360.0f/SCAN_ANGLE_DEG);
  for(int i=0;i<turns;++i) {
    delay(SCAN_SETTLE_MS); updateOdometry();
    if(!cam.requestBlocks()) return false;
    while(cam.available()) {
      HUSKYLENSResult b=cam.read();
      if(b.command!=COMMAND_RETURN_BLOCK || b.ID<1 || b.ID>3 || b.height<=0) continue;
      int k=b.ID-1;
      float depth=RANGE_SCALE/b.height-RANGE_OFFSET_CM; // Original M2 wall-tag calibration.
      float bearing=atan2f(CAMERA_CENTER_X-b.xCenter,CAMERA_FOCAL_PIXELS)+CAMERA_YAW_OFFSET_DEG*PI/180.0f;
      // Near-centered observations reduce foreshortening and range bias.
      if(depth<10 || depth>LOCALIZE_MAX_RANGE_CM || fabsf(bearing)>20.0f*PI/180.0f || fabsf(bearing)>=quality[k]) continue;
      float f=CAMERA_FORWARD_CM+depth, l=CAMERA_LEFT_CM+depth*tanf(bearing);
      px[k]=poseX+f*cosf(poseTheta)-l*sinf(poseTheta);
      py[k]=poseY+f*sinf(poseTheta)+l*cosf(poseTheta);
      quality[k]=fabsf(bearing); seen[k]=true;
      Serial.print(F("Wall ID=")); Serial.print(b.ID); Serial.print(F(" height_px=")); Serial.print(b.height); Serial.print(F(" depth_cm=")); Serial.println(depth,1);
    }
    if(i+1<turns && !faceHeading((i+1)*2.0f*PI/turns)) return false;
  }
  if(!seen[0]||!seen[1]||!seen[2]) {
    Serial.println(F("Localization needs all three wall IDs; check visibility/training.")); return false;
  }
  // Least-squares 2-D rotation and translation from three corresponding points.
  float cx=0,cy=0,gx=0,gy=0;
  for(int k=0;k<3;++k){cx+=px[k]/3;cy+=py[k]/3;gx+=LANDMARK_X[k]/3;gy+=LANDMARK_Y[k]/3;}
  float dot=0,cross=0;
  for(int k=0;k<3;++k){
    float u=px[k]-cx,v=py[k]-cy,a=LANDMARK_X[k]-gx,b=LANDMARK_Y[k]-gy;
    dot+=u*a+v*b;cross+=u*b-v*a;
  }
  if(hypotf(dot,cross)<100.0f) return false;
  float rot=atan2f(cross,dot), c=cosf(rot),s=sinf(rot);
  float tx=gx-c*cx+s*cy,ty=gy-s*cx-c*cy;
  float residual=0;
  for(int k=0;k<3;++k) residual=max(residual,hypotf(tx+c*px[k]-s*py[k]-LANDMARK_X[k],ty+s*px[k]+c*py[k]-LANDMARK_Y[k]));
  float x=tx+c*poseX-s*poseY,y=ty+s*poseX+c*poseY;
  float h=wrapAngle(poseTheta+rot);
  Serial.print(F("Landmark max residual cm=")); Serial.println(residual,2);
  if(residual>LOCALIZE_MAX_RESIDUAL_CM || !insideField(x,y)) {
    Serial.println(F("Localization inconsistent or outside turning inset; inspect placement.")); return false;
  }
  // Keep the established home axle offset: pose (0,0,0) is the physical home corner.
  resetOdometry(); poseX=x-START_X_CM; poseY=y-START_Y_CM; poseTheta=h;
  Serial.print(F("Localized axle X="));Serial.print(x,2);Serial.print(F(" Y="));Serial.print(y,2);
  Serial.print(F(" heading deg="));Serial.println(h*180.0f/PI,2);
  return true;
}

/** Localize from a random safe start, then run the same organized removal mission. */
bool runLocalizedMission() {
  if(!localizeFromCorners()) {stopDriving();return false;}
  return runMissionCore(true);
}
