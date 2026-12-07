/* HuskyLens UART on Mega Serial3. Tag and cube modes intentionally separate. */

/** Connect to the camera and select Object Tracking (false) or Tag Recognition (true).
 * @param useTags True selects M2 tag mode; false selects M3 cube tracking.
 * @return True if both communication and algorithm selection succeed.
 */
bool initCamera(bool useTags) {
  cameraReady = false;
  if (!cam.begin(Serial3) ||
      !cam.writeAlgorithm(useTags ? ALGORITHM_TAG_RECOGNITION : ALGORITHM_OBJECT_TRACKING)) {
    Serial.println(F("Camera unavailable. Check UART/power; retry i or k."));
    return false;
  }
  tagMode = useTags;
  cameraReady = true;
  delay(500);
  Serial.println(useTags ? F("Tag Recognition ready.") : F("Object Tracking ready."));
  return true;
}

/** Read one learned cube. Return status: 1 valid, 0 absent, -2 camera error,
 * -3 clipped/invalid. Depth is lens-to-front-face cm; left is lateral cm.
 * Assumes the learned bounding box covers the full front face of the cube.
 */
CubePose readCube() {
  CubePose cube = {0, 0, 0, 0, 0};
  if (!cameraReady || tagMode || !cam.requestBlocks(CUBE_ID)) {
    cube.status = -2; return cube;
  }
  while (cam.available()) {
    HUSKYLENSResult b = cam.read();
    if (b.command != COMMAND_RETURN_BLOCK || b.ID != CUBE_ID) continue;
    cube.x = b.xCenter; cube.height = b.height;
    if (b.height <= 0 || b.width <= 0 || b.xCenter - b.width/2 <= 2 ||
        b.xCenter + b.width/2 >= 318 || b.yCenter - b.height/2 <= 2 ||
        b.yCenter + b.height/2 >= 238) { cube.status = -3; continue; }
    cube.depth = CUBE_RANGE_SCALE / b.height;
    cube.left = (CAMERA_CENTER_X - b.xCenter) * cube.depth / CAMERA_FOCAL_PIXELS;
    cube.status = 1; return cube;
  }
  return cube;
}

/** Print stationary cube pixels and estimated depth/lateral offset. */
void printCubeReading() {
  CubePose cube = readCube();
  Serial.print(F("Cube status=")); Serial.print(cube.status);
  Serial.print(F(" x=")); Serial.print(cube.x);
  Serial.print(F(" height=")); Serial.print(cube.height);
  if (cube.status == 1) {
    Serial.print(F(" depth_cm=")); Serial.print(cube.depth, 2);
    Serial.print(F(" left_cm=")); Serial.print(cube.left, 2);
  }
  Serial.println();
}

/* HC-SR04 distance sensing. Only sampled while the wheels are stopped. */

/** Return median of three consistent echo distances in cm, or -1 on failure. */
float readSonarCm() {
  float d[3];
  for (int i = 0; i < 3; ++i) {
    digitalWrite(SONAR_TRIG, LOW); delayMicroseconds(2);
    digitalWrite(SONAR_TRIG, HIGH); delayMicroseconds(10);
    digitalWrite(SONAR_TRIG, LOW);
    unsigned long echo = pulseIn(SONAR_ECHO, HIGH, 12000UL);
    if (!echo) return -1.0f; // Missing echo is not zero distance.
    d[i] = echo / 58.0f + SONAR_OFFSET_CM;
    if (d[i] < 2.0f || d[i] > 100.0f) return -1.0f;
    delay(60); // Allow previous echoes to decay.
  }
  if (d[0] > d[1]) { float t = d[0]; d[0] = d[1]; d[1] = t; }
  if (d[1] > d[2]) { float t = d[1]; d[1] = d[2]; d[2] = t; }
  if (d[0] > d[1]) { float t = d[0]; d[0] = d[1]; d[1] = t; }
  if (d[2] - d[0] > 3.0f) return -1.0f; // Unstable echo: stop and inspect.
  return d[1];
}

/** Print range without moving any motor. */
void printSonarReading() {
  float cm = readSonarCm();
  if (cm < 0) Serial.println(F("Sonar invalid: check wiring, target and alignment."));
  else { Serial.print(F("Sonar distance cm: ")); Serial.println(cm, 2); }
}
