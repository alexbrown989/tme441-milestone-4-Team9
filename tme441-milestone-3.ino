/* TME 441 | AC-Team 9 | Milestone 3 hardware test platform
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

/** Set up electronics; do not move the wheels, servo or stepper at startup. */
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
  initCamera(false);
  printMenu();

  delay(3000);       // Wait 3 seconds before starting
  runCubeMission();  // Automatically run Milestone 3
  
}

/** Run one explicitly requested test or mission. */
void loop() {
  if (!Serial.available()) return;
  const char cmd = Serial.read();
  // One command at a time; no motion automatically at startup.
  switch (cmd) {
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
    case 'a': Serial.println(testCubeApproach() ? F("Approach complete.") : F("Approach failed.")); break;
    case 'm': Serial.println(runCubeMission() ? F("M3 sequence complete; inspect cube.") : F("M3 stopped.")); break;
    case 'u': printSonarReading(); break;
    case 'c': printCubeReading(); break;
    case 'i': initCamera(false); break;
    case 'k': initCamera(true); break;
    case 'v': verifyTag(VERIFY_TAG_ID); break;
    case '1': case '2': case '3': case 'h': case 'M':
      if (!ENABLE_LEGACY_MOTION) {
        Serial.println(F("M2 motion disabled. See config.h.")); break;
      }
      if (cmd == 'h') Serial.println(returnHome() ? F("Home complete.") : F("Home failed."));
      else if (!cameraReady || !tagMode) Serial.println(F("Select tag mode with k first."));
      else if (cmd == 'M') Serial.println(runMilestone2() ? F("M2 complete.") : F("M2 failed."));
      else Serial.println(driveToTag(cmd - '0'));
      stopDriving(); break;
    case 'w': testDrive(DRIVE_TEST_CM); break;
    case 'd': testDrive(-DRIVE_TEST_CM); break;
    case 'l': testTurn(TURN_TEST_DEG); break;
    case 'r': testTurn(-TURN_TEST_DEG); break;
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
  Serial.println(F("\n=== MILESTONE 3 HARDWARE TESTS ==="));
  Serial.println(F("t: close/open test; +: close; -: open; x: release coils (reset needed)"));
  Serial.println(F("Servo signal: see config.h."));
  Serial.println(F("s: servo sweep; [: 0 deg; ]: 180 deg; n: center; g135: exact angle"));
  Serial.println(F("c: cube pixels; i: cube mode/reconnect; k: tag mode; v: tag verification"));
  Serial.println(F("u: ultrasonic range; a: ultrasonic+encoder approach; m: full cube mission"));
  Serial.println(F("w: drive forward; d: drive backward; l/r: turn left/right"));
  Serial.println(F("p: print odometry; ?: menu"));
  Serial.println(F("No motion on boot. Match CLAW_STARTS_OPEN to physical claw; clear floor before m."));
  Serial.println(F("M2/M4: k then 1/2/3 approach tag; M old mission; h return home."));
  Serial.println(F("Test actuators unloaded. Tests block; physical power cutoff is the emergency stop."));
}
