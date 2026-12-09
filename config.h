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
const float CARRY_DISTANCE_CM = 15.0f; // Drive back and forward with cube lifted.

// Derived motor settings: normally leave these alone.
const int STEPS_PER_REV = 2048; // Nominal motor output shaft steps/revolution.
const int OPEN_STEPS = -CLOSE_STEPS; // Automatically reverse the closing travel.
const int SERVO_MIN_US = 500, SERVO_MAX_US = 2500; // Dr. Ford's example pulse limits.
const unsigned long FLIP_SETTLE_MS = 1000; // Wait for cube to settle after release.

// 3. ULTRASONIC CUBE APPROACH (no camera calibration required).
// All depth measurements are from the ultrasonic sensor FACE to the cube FACE.
const float GRIP_DEPTH_CM = 18.5f; // Team 9 successful M3 gripping distance.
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

// 6. MILESTONE 4: PLAY PEN (all distances cm, angles degrees).
const bool AUTO_RUN_M4 = false; // true starts mission once after reset; test manually first.
const unsigned long START_DELAY_MS = 3000; // Startup wait in milliseconds.
const int TAG_COUNT = 12; // Possible IDs, NOT the number of blocks present.
const int EXPECTED_BLOCKS = 0; // 0 = unknown (2-4); optional known count 2-4.
const float FIELD_CM = 150.0f; // Square playpen side length.
// Field frame: +X along initial heading, +Y left. Origin is the starting corner.
// Measure actual axle midpoint position inside corner; odometry still starts at zero.
const float START_X_CM = 30.0f, START_Y_CM = 30.0f; // EXAMPLE, measure both.
const float BODY_CLEARANCE_CM = 28.0f; // Prior example only; measure actual swept radius, including held cube.
const float SCAN_INSET_CM = 30.0f; // Scan grid inset, must exceed BODY_CLEARANCE_CM.
const int SCAN_ROWS = 3; // 3 x 3 stations, interruptible 360 sweep at each.
const float MAP_SCAN_ANGLE_DEG = 15.0f; // Search sweep angle; camera also polls during each turn.
// M4 tags are smaller than M2 wall tags. Start with a 6 cm printed tag estimate.
// If needed, measure tag pixel height at a known gap and set scale = cm * pixels.
const float M4_TAG_RANGE_SCALE = 1800.0f;
const unsigned long SEARCH_POLL_MS = 140; // Camera checks during forward motion and turns.
const float MAX_RECOVERY_OUTSIDE_CM = 5.0f; // Small estimated overshoot only.
const float SEARCH_RECOVERY_PAD_CM = 3.0f; // Extra inset when recovering from drift.
const int MAX_SEARCH_PASSES = 8; // Bound retries if a block cannot be reached.
const float MAP_EDGE_TOL_CM = 25.0f; // Camera estimates near an edge are provisional.
const float MAP_MAX_RANGE_CM = 155.0f; // Reject distant tag estimates.
const float BLOCK_WIDTH_CM = 7.62f; // Verify M4 cube size.
// Camera and sonar are stacked vertically, so use the same top-view position.
// Estimated, not measured: 8 cm forward of axle midpoint, centered left/right.
// Change these two values if the sensor mounting position is measured later.
const float SENSOR_FORWARD_CM = 8.0f;
const float SENSOR_LEFT_CM = 0.0f;
const float CAMERA_FORWARD_CM = SENSOR_FORWARD_CM; // Axle midpoint to lens.
const float CAMERA_LEFT_CM = SENSOR_LEFT_CM;
const float SONAR_FORWARD_CM = SENSOR_FORWARD_CM; // Axle midpoint to sonar face.
const float SONAR_LEFT_CM = SENSOR_LEFT_CM;
const float TAG_SONAR_MATCH_CM = 12.0f; // Reject echo inconsistent with camera depth.
const float MAP_DRIVE_STEP_CM = 25.0f; // Normal speed with stationary safety checks.
const float DROP_OUTSIDE_CM = 14.0f; // Cube center beyond edge; allows room to tip.
const float FLIP_RETREAT_CM = 15.0f; // Back off after each gravity release.
// Estimated axle-to-cube-center reach; the pivot may shorten it when raised.
const float LIFTED_CUBE_REACH_CM = SONAR_FORWARD_CM + GRIP_DEPTH_CM + BLOCK_WIDTH_CM/2;
const float SECOND_FLIP_FORWARD_CM = 10.0f; // Forward carry on second tip; keep outside clear.
const int FLIPS_REQUIRED = 2; // Two physically validated same-axis quarter turns = 180 deg.
// Selected boundary: heading (rad), target center (cm), and edge index.
struct ExitPlan {float heading; float x,y; int side;};
#endif
