/* TME 441 | AC-Team 9 | Milestone 4 learning, navigation and manipulation
 * Ultrasonic autonomous cube mission and reusable AprilTag navigation.
 * Arduino Mega 2560. Serial Monitor: 115200 baud, one command at a time.
 */
#include <Encoder.h>
#include <HUSKYLENS.h>
#include <Servo.h>
#include <Stepper.h>
#include <math.h>
#include "config.h"
#include "motor_control.h"


// Library objects shared by the supporting .ino files.
HUSKYLENS cam;
Servo testServo;
// Arduino Stepper library needs the IN1, IN3, IN2, IN4 coil order.
// Physical wires go from A0-A3 to IN1-IN4 in numerical order.
Stepper testMotor(STEPS_PER_REV, IN1, IN3, IN2, IN4);
bool cameraReady = false, tagMode = false;

// M2 camera measurement structure. Range is cm; heading is degrees.
struct TagPose { int status; float range, heading; int xCenter, height; };
struct CubePose { int status; float depth, left; int x, height; };
int servoAngle = 90; // Last commanded angle, not a measured position.
bool clawIsOpen = CLAW_STARTS_OPEN; // Last commanded position, not sensor feedback.
bool clawStateKnown = true; // False after releasing coils; reset with known position.

// Function declarations let the main sketch call the supporting files.

bool initCamera(bool useTags);
TagPose rangeAndHeadingToTag(int tagID);
float distanceFromFront(TagPose tag);
void verifyTag(int tagID);
int driveToTag(int tagID);
int stopTagWithError(int status);
bool tagCentered(const TagPose &tag);
int alignTagToCenter(int tagID, TagPose &tag);
int liveDriveToTag(int tagID, TagPose &tag);
bool returnHome();
bool runMilestone2();
void printCubeReading();
void moveServo(int angle);
void readServoAngle();
CubePose readCube();
float readSonarCm();
void printSonarReading();
bool shiftSideways(float leftCm);
bool approachCube(float &shiftCm, float &finalCm);
bool testCubeApproach();
bool runCubeMission();
void testServoMotor();
void releaseStepper();
void jogStepper(int steps);
bool setClawOpen(bool open);
void testStepperMotor();
bool driveDistance(float distanceCm);
bool rotateCCW(float angleDegrees);
void stopDriving();
void resetOdometry();
void updateOdometry();
void printPose();
void testDrive(float distanceCm);
void testTurn(float degrees);
void printMenu();
bool learnMap();
bool launchSearch();
void cameraBlockPosition(const TagPose &tag, float &x, float &y);
TagPose blockTagPose(const HUSKYLENSResult &b);
TagPose readBlockTag(int id);
void diagnoseBlockTags();
bool prepareTagMode();
void invalidateMap();
void printMap();
bool goCenter();
void fieldPosition(float &x, float &y);
bool insideField(float x, float y);
bool blockInside(float x, float y);
bool faceHeading(float heading);
bool faceBlock(int id, TagPose &tag);
void sonarBlockPosition(float gap, float &x, float &y);
int nearestBlock();
bool removeOneBlock();
bool runMilestone4();
bool runLocalizedMission();
bool localizeFromCorners();
bool runMissionCore(bool localized);
bool isLandmarkID(int id);
bool flipAssist();
bool moveWheels(float leftCm, float rightCm);
bool localizedMode = false; // IDs 1–3 are reserved for wall tags in this mode.

void printEncoders();
void testEncoders();
float wrapAngle(float angle);
struct RobotPose { float x, y, theta, s; };
RobotPose robot_pose = {0,0,0,0};
float &poseX=robot_pose.x, &poseY=robot_pose.y, &poseTheta=robot_pose.theta;
/** Initialize electronics, then run M4 once if automatic startup is enabled. */
void setup() {
  Serial.begin(115200); // USB Serial Monitor.

  // Initialize the existing M2 motor drivers and keep the wheels stopped.
  initMotors();
  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
  // Treat the starting chassis position and heading as the odometry origin.
  resetOdometry();
  resetPID();
  // Prepare stepper speed, but leave its coils off. Servo attaches on command only.
  testMotor.setSpeed(STEPPER_RPM);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  releaseStepper();
  pinMode(SONAR_TRIG, OUTPUT);
  pinMode(SONAR_ECHO, INPUT);
  digitalWrite(SONAR_TRIG, LOW);
  // Camera communication uses the existing Mega Serial3 wiring.
  Serial3.begin(9600);
  initCamera(true);
  printMenu();

  // Run only once per power-on/reset, never repeatedly in loop().
  if (AUTO_RUN_M4) {
    Serial.println(F("M4 starts after startup delay. Keep clear."));
    delay(START_DELAY_MS);
    bool success = AUTO_LOCALIZE_M4 ? runLocalizedMission() : runMilestone4();
    stopDriving();
    Serial.println(success ? F("M4 commands complete; inspect result.") : F("M4 stopped."));
  }
}

/** Run one explicitly requested test or mission. */
void loop() {
  if (!Serial.available()) return;
  const char cmd = Serial.read();
  // Manual commands remain available after startup mission completes.
  switch (cmd) {
    case 'C': Serial.println(goCenter() ? F("Center reached.") : F("Center blocked or drive failed.")); break;
    case 'F': Serial.println(launchSearch() ? F("Launch scan complete; P shows map.") : F("Launch scan failed.")); break;
    case 'L': Serial.println(learnMap() ? F("Scan paused at eligible tag or complete; P shows map.") : F("Scan stopped.")); break;
    case 'E': printEncoders(); break;
    case 'J': testEncoders(); break;
    case 'P': printMap(); break;
    case 'D': diagnoseBlockTags(); break;
    case 'T': Serial.println(removeOneBlock() ? F("Removal commands complete; inspect cube.") : F("Removal stopped.")); break;
    case 'Q': Serial.println(localizeFromCorners() ? F("Localization complete; inspect field pose.") : F("Localization failed; stopped.")); break;
    case 'Z': Serial.println(runLocalizedMission() ? F("Combined M4 complete; inspect result.") : F("Combined M4 stopped.")); break;
    case 'M': Serial.println(runMilestone4() ? F("M4 commands complete; inspect result.") : F("M4 stopped.")); break;
    case 'B': invalidateMap(); if (prepareTagMode()) Serial.println(runMilestone2()); break;
    case 't': testStepperMotor(); break;
    case '+': setClawOpen(false); break;
    case '-': setClawOpen(true); break;
    case 'x': releaseStepper(); clawStateKnown = false;
      Serial.println(F("Coils released. Reset with claw in its configured starting position.")); break;
    case 's': testServoMotor(); break;
    case '[': moveServo(0); break;
    case ']': moveServo(180); break;
    case 'n': moveServo(90); break;
    case 'g': readServoAngle(); break;
    case 'a': invalidateMap(); Serial.println(testCubeApproach() ? F("Approach complete.") : F("Approach failed.")); break;
    case 'm': invalidateMap(); Serial.println(runCubeMission() ? F("M3 sequence complete; inspect cube.") : F("M3 stopped.")); break;
    case 'u': printSonarReading(); break;
    case 'c': printCubeReading(); break;
    case 'i': initCamera(false); break;
    case 'k': initCamera(true); break;
    case 'v': verifyTag(VERIFY_TAG_ID); break;
    case '1': case '2': case '3': case 'h':
      if (!ENABLE_LEGACY_MOTION) {
        Serial.println(F("M2 motion disabled. See config.h.")); break;
      }
      if (cmd == 'h') { invalidateMap(); Serial.println(returnHome() ? F("Home complete.") : F("Home failed.")); }
      else if (!cameraReady || !tagMode) Serial.println(F("Select tag mode with k first."));
      else { invalidateMap(); Serial.println(driveToTag(cmd - '0')); }
      stopDriving(); break;
    case 'w': invalidateMap(); testDrive(DRIVE_TEST_CM); break;
    case 'd': invalidateMap(); testDrive(-DRIVE_TEST_CM); break;
    case 'l': invalidateMap(); testTurn(TURN_TEST_DEG); break;
    case 'r': invalidateMap(); testTurn(-TURN_TEST_DEG); break;
    case 'p': printPose(); break;
    case '?': printMenu(); break;
    case '\r': case '\n': break;
    default: Serial.println(F("Unknown command. Enter ? for menu.")); break;
  }
  // Ignore queued characters rather than unexpectedly starting another test.
  while (Serial.available()) Serial.read();
}

/** Print the available tests and remind the operator about safety. */
void printMenu() {
  Serial.println(F("\n=== MILESTONE 4 TESTS ==="));
  Serial.println(F("t: close/open test; +: close; -: open; x: release coils (reset needed)"));
  Serial.println(F("Servo signal: see config.h."));
  Serial.println(F("s: servo sweep; [: 0 deg; ]: 180 deg; n: center; g135: exact angle"));
  Serial.println(F("c: cube pixels; i: cube mode/reconnect; k: tag mode; v: tag verification"));
  Serial.println(F("u: ultrasonic range; a: ultrasonic+encoder approach; m: full cube mission"));
  Serial.println(F("w: drive forward; d: drive backward; l/r: turn left/right"));
  Serial.println(F("p: print odometry; ?: menu"));
  Serial.println(F("Q: localize from wall IDs 1-3; Z: both bonuses from random start."));
  Serial.println(AUTO_RUN_M4 ? F("Automatic M4 on boot/reset. Match physical claw to CLAW_STARTS_OPEN; clear floor.") : F("Manual mode. Match physical claw to CLAW_STARTS_OPEN; clear floor before M."));
  Serial.println(F("E: encoder counts; J: PWM test (wheels lifted); C: go center."));
  Serial.println(F("D: tags/sonar; F: launch scan; L: scan; P: map; T: remove nearest; M: full M4.\nB: original M2 mission; k then 1/2/3: individual old tag tests; h: home."));
  Serial.println(F("Test actuators unloaded. Tests block; physical power cutoff is the emergency stop."));
}
