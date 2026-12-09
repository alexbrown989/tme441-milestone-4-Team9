/* TME 441 | AC-Team 9 | Adjust the robot here. */
#ifndef M4_CONFIG_H
#define M4_CONFIG_H
#include <Arduino.h>

// 1. HARDWARE PINS (Arduino Mega 2560)
const uint8_t IN1 = A0, IN2 = A1, IN3 = A2, IN4 = A3;
const uint8_t SERVO_PIN = A8;
const uint8_t SONAR_TRIG = 22, SONAR_ECHO = 23; // HC-SR04; confirm wiring.

// 2. MANIPULATION: change these first.
const int CLOSE_STEPS = -4000; // Negative closes; 4000 steps is Team 9's selected travel.
const bool CLAW_STARTS_OPEN = true; // Match physical claw at power-on; false if known closed.
const int STEPPER_RPM = 15;   // Claw speed; start at 10-15 RPM. Reduce if it stalls.
const int SERVO_LIFT = 180;   // Pivot lift / gravity-flip angle, 0-180 degrees.
const int SERVO_DOWN = 0;     // Lowered pivot reference, 0-180 degrees; verify.
const unsigned long SERVO_SETTLE_MS = 1000; // Wait for pivot, NOT servo speed.

// Derived motor settings: normally leave these alone.
const int STEPS_PER_REV = 2048; // Nominal motor output shaft steps/revolution.
const int OPEN_STEPS = -CLOSE_STEPS; // Automatically reverse the closing travel.
const int SERVO_MIN_US = 500, SERVO_MAX_US = 2500; // Dr. Ford's example pulse limits.
const unsigned long FLIP_SETTLE_MS = 1000; // Wait for cube to settle after release.

// 3. ULTRASONIC CUBE APPROACH (no camera calibration required).
// All depth measurements are from the ultrasonic sensor FACE to the cube FACE.
const float GRIP_DEPTH_CM = 18.0f; // Team 9 updated gripping distance.
const float STAGING_DEPTH_CM = 30.0f; // Clearance for sideways alignment turns.
// Positive means claw is LEFT of sonar. Assumes sonar is in line with camera.
const float CLAW_LEFT_OFFSET_CM = 5.5f; // Measured camera-to-claw; assumes sonar aligns with camera.
const float SONAR_OFFSET_CM = 0.0f; // Add measured ruler minus reported distance.
const float STAGING_TOL_CM = 1.0f; // Distance tolerance for staging / direct approach.
const float MAX_APPROACH_STEP_CM = 25.0f; // Remeasure after each bounded drive.
const float MAX_APPROACH_TRAVEL_CM = 85.0f; // Total stage travel safety bound.
const bool ALLOW_INITIAL_RETREAT = true; // Clear rear path required for near starts.
const long DRIVE_SPEED_TICKS = 1100L; // Normal M2 speed limit (encoder ticks/sec).

// Optional cube-camera diagnostics ONLY. Not used by ultrasonic approach.
const int CUBE_ID = 1;
const float CUBE_RANGE_SCALE = 2289.048f; // Approximate cube range; not mission-critical.

// 4. MANUAL DRIVE TESTS
const float DRIVE_TEST_CM = 5.0f;
const float TURN_TEST_DEG = 15.0f;

// 5. MILESTONE 2 / FUTURE MILESTONE 4: existing measured calibration
const float WHEEL_DIAMETER_CM = 8.0f;
const float TRACK_WIDTH_CM = 17.85f;
const float ENCODER_TICKS_PER_WHEEL_REV = 1632.67f;
const float CAMERA_CENTER_X = 165.5f;
const float CAMERA_FOCAL_PIXELS = 300.4f;
const float RANGE_SCALE = 3360.0f; // AprilTags ONLY; do not use for the cube.
const float RANGE_OFFSET_CM = 0.0f;
const float CAMERA_YAW_OFFSET_DEG = 0.0f;
const float CAMERA_TO_FRONT_CM = 0.0f;
const bool ENABLE_LEGACY_MOTION = true; // Only explicit tag commands move the robot.
const int VERIFY_TAG_ID = 1;
const float ACTUAL_DISTANCE_CM = -1.0f; // Optional ruler reference; negative disables.
const float ACTUAL_ANGLE_DEG = 999.0f;  // Optional angle reference; 999 disables.

// 6. MILESTONE 4: START + CENTER SEARCH (cm and degrees).
const bool AUTO_RUN_M4 = false; // Enable after testing on the floor.
const unsigned long START_DELAY_MS = 3000;
const int TAG_COUNT = 12;
const int EXPECTED_BLOCKS = 0; // 0 = unknown; otherwise 2, 3 or 4.
const float FIELD_CM = 150.0f;
const float CENTER_CM = FIELD_CM / 2.0f;
// Measure axle midpoint from each field edge at the starting corner.
// Initial heading must point along +X, with +Y on the robot's left.
// Estimate inferred from reported 15 cm center undershoot; measure actual axle.
const float START_X_CM = 19.4f, START_Y_CM = 19.4f;
const float BODY_CLEARANCE_CM = 28.0f; // Estimated swept radius; measure.
const float PICKUP_AXLE_CLEARANCE_CM = 20.0f; // Estimated chassis clearance for straight final pickup only; verify.
const float MAX_INSET_ERROR_CM = 5.0f; // Small odometry overshoot only.
const float SCAN_ANGLE_DEG = 15.0f; // Turn, stop, settle, read all IDs.
const unsigned long SCAN_SETTLE_MS = 250;
// Option 1 (+0.2): use the designated return rectangle instead of nearest edge.
const bool USE_RETURN_ZONE = true; // false restores the normal nearest-edge removal.
const float RETURN_MIN_X_CM = 50.0f, RETURN_MAX_X_CM = 100.0f;
const float RETURN_MIN_Y_CM = -25.0f, RETURN_MAX_Y_CM = 0.0f;
const float RETURN_FIRST_Y_CM = -12.0f, RETURN_FINAL_Y_CM = -17.0f; // Second target only if repositioning is required.
const float RETURN_STAGE_Y_CM = 46.0f; // Turn inside before approaching the return zone.
const float CARRY_STEP_CM = 18.0f; // Longer loaded legs; check sensors before each leg.
const float CARRY_HALF_WIDTH_CM = 15.0f; // Estimated straight swept half-width; measure.
const float RETURN_X_TOL_CM = 2.0f; // Estimated placement tolerance, not a measured accuracy.
const float M4_TAG_RANGE_SCALE = 1383.3f; // Mean of 30*44, 50*28, 55*26 (measured).
const float CAMERA_RELIABLE_RANGE_CM = 55.0f; // Observed recognition limit; planning reference, not a cutoff.
const float ALIGN_TOL_DEG = 5.0f; // Avoid tiny oscillating turns.
const float CAMERA_APPROACH_STEP_CM = 15.0f; // Remeasure tag between short moves.
const float SONAR_HANDOFF_CM = 40.0f; // Use echo for final staging if consistent.
const bool ALLOW_CAMERA_FINAL = true; // Disable until camera scale is calibrated if needed.
const float CAMERA_STAGING_TOL_CM = 1.5f; // Camera-only staging tolerance.
const float BLOCK_WIDTH_CM = 7.62f; // Confirm cube width.
const float SENSOR_FORWARD_CM = 8.0f; // Estimate; camera above sonar.
const float SENSOR_LEFT_CM = 0.0f;
const float CAMERA_FORWARD_CM = SENSOR_FORWARD_CM;
const float CAMERA_LEFT_CM = SENSOR_LEFT_CM;
const float SONAR_FORWARD_CM = SENSOR_FORWARD_CM;
const float SONAR_LEFT_CM = SENSOR_LEFT_CM;
const float DROP_OUTSIDE_CM = 14.0f;
const float FLIP_RETREAT_CM = 15.0f;
const float FLIP_ASSIST_CM = 5.0f; // Forward while holding, then undo actual encoder travel.
const float FLIP_RETURN_TOL_CM = 1.0f;
// Option 2: landmark centers from the assignment diagram; measure real mounting offsets.
const float LANDMARK_X[3] = {150.0f,150.0f,0.0f};
const float LANDMARK_Y[3] = {0.0f,150.0f,150.0f};
const float LOCALIZE_MAX_RESIDUAL_CM = 12.0f;
const float LOCALIZE_MAX_RANGE_CM = 230.0f;
const bool AUTO_LOCALIZE_M4 = false; // When autostart enabled, true selects both bonuses.

const float LIFTED_CUBE_REACH_CM = SONAR_FORWARD_CM + GRIP_DEPTH_CM + BLOCK_WIDTH_CM/2;
const int ENCODER_TEST_PWM = 110; // Wheels off the ground only.
const unsigned long ENCODER_TEST_MS = 500;
struct ExitPlan { float heading; float x, y; int side; };
#endif
