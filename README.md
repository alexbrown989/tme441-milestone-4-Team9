<div align="center">

# TME 441 Milestone 4: Tidy the Play Pen
### AC-Team 9: Alex Brown, Danielle Platt, Nathan Huynh

![Board](https://img.shields.io/badge/Board-Arduino%20Mega%202560-00979D?logo=arduino&logoColor=white)
![Vision](https://img.shields.io/badge/HuskyLens-AprilTags-orange)
![Option 1](https://img.shields.io/badge/Option%201-Return%20Zone%20%28%2B0.2%29-purple)
![Option 2](https://img.shields.io/badge/Option%202-Localization%20%28%2B0.2%29-0e9ab8)

</div>

## Overview

The robot clears 2 to 4 AprilTag blocks from a 150 × 150 cm play pen. It finds each block, carries it out, flips it upside down, and finishes at its home position and heading.

We implemented **both extra labor options**:

| | Requirement | Our approach |
|---|---|---|
| **Base** | Remove blocks, flip them, return home | Scan, select the nearest eligible block in view, deliver, repeat |
| **Option 1** | All blocks end in the 50 × 25 cm return zone without collisions | Four assigned slots, obstacle detection, route planning |
| **Option 2** | Random starting pose, localize from the corner tags | 360° scan of wall tags 1 to 3, least-squares pose fit |

**Coordinate frame:** the origin is the home corner, +x is the home heading, and +y is to the left.

## Mission Flow

```mermaid
flowchart TD
    S{"Start"} -- "M: home corner" --> A["Scan from corner, 0° to 90°"]
    S -- "Z: random start" --> L["Localize from wall tags 1 to 3"]
    L -- "Pose found" --> B["Scan 360° from start position"]
    L -- "Tags missing or residual > 12 cm" --> X["Stop mission"]
    A --> R1{"Block?"}
    B --> R1
    R1 -- Yes --> P1["Pick up, deliver, flip"]
    R1 -- No --> C
    P1 --> C["Drive to center, scan 360°"]
    C --> R2{"Block?"}
    R2 -- Yes --> P2["Pick up, deliver, flip"]
    P2 --> C
    R2 -- No --> H["Return home, face +x"]
```

The scan stops at the first camera view that contains an eligible block, and the robot goes for the nearest block in that view.

| Command | Mode | Main function |
|:---:|---|---|
| `M` | Mission from the home corner (Option 1 if enabled) | `runMilestone4()` |
| `Z` | Random start: localize, then the full mission (both options) | `runLocalizedMission()` |
| `Q` | Localize only and print the pose | `localizeFromCorners()` |

Both modes share `runMissionCore()`. The only difference is how the robot learns where it is.

## Block Acquisition

1. Turn until the tag is within ±5° of center.
2. Drive to the 30 cm staging distance.
3. Side-shift so the claw (5.5 cm left of the sensors) lines up with the block.
4. Drive straight to 18 cm, close the claw, lift.

The camera identifies the block and its bearing. The sonar refines the distance only when it agrees with the camera:

| Sonar reading | Distance source | Staging tolerance |
|---|---|:---:|
| Agrees with camera, under 40 cm | Sonar | ±1 cm |
| Missing or disagrees | Camera, read twice | ±1.5 cm |
| Much closer than camera | Stop: another block may be in the way | n/a |

## Block Inversion

Each lift, together with a short assisted movement, is designed to produce a **90°** rotation. Two cycles give **180°**.

```
  start        cycle 1      cycle 2
 ┌─────┐      ┌─────┐      ┌─────┐
 │  ▲  │  ->  │  ►  │  ->  │  ▼  │
 └─────┘      └─────┘      └─────┘
```

**Flip assist** (`flipAssist()`):

1. Lift the block on the claw pivot.
2. Drive 5 cm forward while holding it.
3. Record each wheel's actual encoder travel.
4. Command each wheel to reverse its measured travel.
5. Continue only if the estimated pose recovers within **1 cm and 3°**.

Reversing the measured travel, rather than a fixed distance, reduces accumulated displacement error before the block is released.

## Extra Labor Option 1: Organized Return

Blocks go into the required return zone, bounded by **x = 50 to 100 cm** and **y = −25 to 0 cm** (50 × 25 cm, just outside the y = 0 edge). It is divided into four slots centered at x = 56, 69, 81 and 94 cm.

**Delivery** (`organizedDelivery()`):

1. Pick up the block (first flip).
2. Carry it to the nearest free slot's lane at y = 46 and face −y.
3. Drive out and release at y = −12.
4. Back up 15 cm and regrip the same tag (second flip).
5. Release in place if the estimated cube position is inside the zone, within 2 cm of the slot center, and clear of earlier cubes.
6. Otherwise, make one small correction move (at most 18 cm forward, 4 cm sideways), check again, then release.

**Obstacle detection and route planning:**

- Every visible block is stored with its estimated position.
- Before each loaded leg (up to 18 cm), the camera and sonar check ahead. A sonar echo shortens the leg.
- A route is rejected if a known block is within 18.8 cm of its centerline. The robot then tries detours at (75, 75), (35, 75), (115, 75), (35, 46) or (115, 46).
- Turning with a held block requires 31.8 cm of clearance from known blocks.

Set `USE_RETURN_ZONE = false` for the base nearest-edge removal.

## Extra Labor Option 2: Localization

The robot starts at a random position and heading, at least 28 cm from every edge. That 28 cm is our estimated turning clearance for the robot body and held block. The three large Milestone 2 tags at the corners are the landmarks.

| Wall tag | Position (cm) |
|:---:|:---:|
| 1 | (150, 0) |
| 2 | (150, 150) |
| 3 | (0, 150) |

**Procedure** (`localization.ino`):

1. Sample 24 headings at 15° intervals, stopping to read the camera at each one.
2. For each wall tag, keep the most centered sighting within ±20° of the camera axis. The software accepts readings from 10 to 230 cm; the long end of that range has not been physically validated.
3. Convert each sighting to a point in the robot's starting frame using encoder odometry.
4. Find the rotation and translation that best align the three measured points with their known positions (2D least squares).
5. Accept the pose only if every landmark lands within **12 cm** of its known position and the robot is inside the turning clearance.

**The fit.** With measured points p_k, known points g_k, and their means p̄ and ḡ:

```
θ = atan2( Σ (p_k − p̄) × (g_k − ḡ),  Σ (p_k − p̄) · (g_k − ḡ) )
t = ḡ − R(θ) · p̄
field pose = R(θ) · (x, y) + t,   heading = ψ + θ
```

Using three landmarks reduces sensitivity to any single measurement error. The residual check rejects an inconsistent pose before block removal begins.

In this mode, IDs 1 to 3 are treated as walls and are never picked up.

## Calibration

Camera distance follows **d = K / h**, where h is the tag height in pixels.

### Block tags (Milestone 4)

| Actual distance (cm) | Height (px) | K = d × h | Predicted (cm) | Error (cm) |
|---:|---:|---:|---:|---:|
| 30 | 44 | 1320 | 31.44 | 1.44 |
| 50 | 28 | 1400 | 49.40 | 0.60 |
| 55 | 26 | 1430 | 53.21 | 1.79 |
| | | **1383.3** | | |

| Fit error | Value |
|---|:---:|
| Mean absolute | 1.28 cm |
| Root mean square | 1.37 cm |
| Maximum | 1.79 cm |
| Mean absolute percentage | 3.08% |

These errors come from the calibration points themselves, so they show model fit, not independent validation. Block tags were not reliably recognized beyond about **55 cm**.

### Wall tags (Milestone 2)

| Actual distance (cm) | Height (px) | K = d × h |
|---:|---:|---:|
| 40 | 84 | 3360 |
| 70 | 48 | 3360 |

The larger wall tags and the smaller block tags keep separate constants.

### Home position

| Parameter | Initial | Revised |
|---|:---:|:---:|
| Home axle x, y | 30 cm | 19.4 cm |
| Distance to center | 63.64 cm | 78.63 cm |

The robot stopped about 15 cm short of center, so the home axle offset was estimated as 30 − 15/√2 = 19.4 cm.

### Drive and encoder values

Wheel diameter 8.0 cm, track width 17.85 cm, 1632.67 ticks per wheel revolution:

```
ticks/cm = 1632.67 / (π × 8) = 64.96
```

| Movement | Per wheel | Expected ticks |
|---|---:|---:|
| Flip assist | 5.0 cm | 325 |
| Claw alignment shift | 5.5 cm | 357 |
| Reacquisition retreat | 15.0 cm | 974 |
| Loaded leg | 18.0 cm | 1169 |
| Home to center | 78.63 cm | 5108 |
| 15° scan turn | 2.34 cm | 152 |
| 90° turn | 14.02 cm | 911 |

These targets are reference values for troubleshooting commanded moves. At the 1100 ticks/s speed limit, the top linear speed is 16.93 cm/s; the actual average is lower because of acceleration, turning and stops for sensor readings.

| Mechanism | Setting |
|---|:---:|
| Claw travel / speed | 4000 steps / 15 RPM |
| Grip distance | 18 cm |
| Claw offset from sensors | 5.5 cm |

## Hardware and Wiring (Mega 2560)

| Device | Pins |
|---|---|
| HuskyLens | Serial3 (`D14`, `D15`), 9600 baud |
| HC-SR04 sonar | TRIG `D22`, ECHO `D23` |
| Claw stepper (ULN2003) | `A0` to `A3` |
| Lift servo | `A8` |
| Right motor / encoder | DIR `D8` `D7`, PWM `D9` / `D18` `D2` |
| Left motor / encoder | DIR `D11` `D12`, PWM `D10` / `D3` `D19` |

## Software Architecture

| File | Purpose |
|---|---|
| `tme441-milestone-4.ino` | Main sketch, setup, serial menu |
| `config.h` | All tunable values |
| `playpen.ino` | **New.** Mission, pickup, flip assist, delivery, route planning |
| `localization.ino` | **New.** Option 2 wall-tag localization |
| `learning.ino` | **New.** Scanning and block positions |
| `camera.ino` / `sensors.ino` | Tag distance and bearing, sonar |
| `driving.ino` / `motor_control.h` | PID speed control, straight moves and turns |
| `odometry.ino` | Dead reckoning, return home |
| `mission.ino` / `manipulation.ino` | Milestone 3 approach, claw and servo |
| `navigation.ino` / `verification.ino` | Milestone 2 tools kept for testing |


## Running the Robot

1. Install libraries: `Encoder`, `Servo`, `Stepper`, `HUSKYLENS`.
2. Teach the HuskyLens tags 1 to 12 in order (Tag Recognition mode).
3. Upload and open Serial Monitor at **115200 baud**.
4. Open the claw, place the robot, and send a command:
   - **Base / Option 1:** home corner facing +x, send `M`.
   - **Both options:** any pose at least 28 cm (estimated turning clearance) from every edge, send `Z`.

| Key | Action |
|:---:|---|
| `M` / `Z` | Full mission from home / from a random start |
| `F` / `C` | Initial corner search / drive to center |
| `Q` | Localize only |
| `L` / `T` | Scan once / remove nearest block |
| `D` | Show visible tags and distances (calibration) |
| `P` / `p` | Print block map / robot pose |
| `E` / `J` | Encoder counts / motor test (wheels lifted) |
| `?` | Full command menu |

| Setting in `config.h` | Effect |
|---|---|
| `AUTO_RUN_M4 = true` | Start automatically 3 s after power-on |
| `AUTO_LOCALIZE_M4 = true` | With `AUTO_RUN_M4 = true`, auto-start runs the random-start mission (`Z`) |
| `USE_RETURN_ZONE = false` | Nearest-edge removal instead of Option 1 |
| `EXPECTED_BLOCKS` | 0 = unknown, otherwise 2 to 4 |

## Development Challenges

Milestone 4 combined the navigation, feedback control, dead reckoning, and mechanical manipulation developed throughout the previous three milestones. Although these systems worked independently, integrating them into a fully autonomous robot introduced several challenges.

### Search and Navigation

Our initial approach used an S-pattern to search the playpen and record the locations of detected AprilTags. However, the robot often continued its predetermined search pattern rather than immediately approaching a recognized block. Continuous camera monitoring during movement added complexity and made driving inconsistent. Because block tags are only readable at short range, we moved to stationary scans at the start position and the center, and the robot now acts on the first eligible block it sees.

### Motor Control and Encoders

During integration, we encountered inconsistent forward movement and instances where the encoders were not registering progress. Rather than redesigning the entire motor-control system, we restored the PID and encoder-based driving functions that worked in previous milestones. Camera reads were moved out of the wheel-control loop, and diagnostic commands (`E`, `J`) were added to isolate motor and encoder problems.

### Camera and Sensor Integration

The Milestone 2 calibration did not fit the smaller block tags, and our first estimate overestimated distance, so eligible blocks looked like they were outside the pen. Requiring the sonar to confirm every block also caused failures, because a small cube is a weak ultrasonic target. We recalibrated the camera from measured distances and made the sonar a refinement rather than a requirement.

### Mechanical Manipulation

The Milestone 3 claw and lift were kept to minimize redesign. In early delivery tests, a fixed forward push for the second flip carried blocks about 10 cm beyond the return zone. Tightening the lift gear and revising the flip sequence to use encoder-measured forward and reverse travel addressed this issue without adding another actuator.

### Design Changes

| Parameter | Original | Revised | Reason |
|---|---:|---:|---|
| Block-tag calibration constant | 1800 | 1383.3 | Distances were overestimated (23% reduction) |
| Home axle offset | 30 cm | 19.4 cm | Robot stopped short of center |
| Gripping distance | 18.5 cm | 18.0 cm | More reliable claw engagement |
| Tag alignment tolerance | ±3° | ±5° | Small turns overshot repeatedly |
| Loaded leg length | 12 cm | 18 cm | Fewer stops: a 90 cm path drops from 8 legs to 5 |
| Forward flip assist | 10 cm push | 5 cm out and back | Blocks overshot the return zone |
| Sonar role | Required | Refinement only | Missed echoes blocked approaches |

Rather than replacing previously successful subsystems, we concentrated on finding the source of each problem and making targeted changes.

## Verification and Validation

### Physical verification (Milestone 4)

| Component | Method | Result |
|---|---|---|
| Block-tag recognition | Presented trained tags to the HuskyLens | Trained block IDs recognized |
| Camera distance and range | Tape-measured distances vs. pixel heights | See [Calibration](#calibration) |
| Center navigation | Observed travel from home to center | Home offset revised (see Calibration) |
| Claw alignment | Measured sensor-to-claw lateral offset | About 5.5 cm |
| Grip and stepper | Tested engagement distance, travel and speed | 18 cm, 4000 steps, 15 RPM |
| Block inversion | Ran consecutive pickup and lift cycles | Two quarter-turn cycles selected |
| Return-zone placement | Observed final block positions | Flip sequence revised (see Development Challenges) |
| Integrated removal | Ran the robot with blocks in the pen | Successful operation; placement improvements required |

### Subsystems carried over from Milestone 2

Milestone 4 reuses the camera navigation and dead reckoning that were physically tested in Milestone 2. Data in this section comes from the Milestone 2 Report, pages 3 to 4.

**Wall-tag distance:** six stationary trials with driving disabled, compared against a tape measure.

| Trial | Calculated (cm) | Measured (cm) | Error (cm) | Error (%) |
|:---:|---:|---:|---:|---:|
| 1 | 93.30 | 94.00 | 0.70 | 0.74 |
| 2 | 84.00 | 84.50 | 0.50 | 0.59 |
| 3 | 70.00 | 70.90 | 0.90 | 1.27 |
| 4 | 60.00 | 58.75 | 1.25 | 2.13 |
| 5 | 40.00 | 38.50 | 1.50 | 3.90 |
| 6 | 30.00 | 28.50 | 1.50 | 5.26 |

Mean absolute error 1.06 cm, RMS 1.13 cm, maximum 1.50 cm, mean percentage 2.32%. This supported keeping K = 3360 for localization, though range accuracy alone does not establish the accuracy of the full localization.

**Dead reckoning:** four complete navigation trials, measured at the front caster contact point.

| Trial | X error (cm) | Y error (cm) | Total (cm) |
|:---:|---:|---:|---:|
| 1 | +2.0 | 0.0 | 2.0 |
| 2 | +2.0 | 0.0 | 2.0 |
| 3 | +1.8 | 0.0 | 1.8 |
| 4 | +1.8 | 0.0 | 1.8 |
| **Mean** | **+1.9** | **0.0** | **1.9** |

Earlier trials also showed about a 10° finishing-heading error, so rotation remains the weaker part of encoder navigation.

**Camera heading:** one stationary angle test.

| Reference | Calculated | Error |
|:---:|:---:|:---:|
| 15.00° | 13.54° | 1.46° (9.73%) |

During Milestone 2 testing, tag recognition became unreliable when the tag face was oriented more than approximately 30° relative to the camera's line of sight. This is why Milestone 4 reads the camera only while stopped and prefers centered landmark sightings.

### Software acceptance criteria

The code checks these tolerances before continuing. They are programmed limits, not measured physical accuracy.

| Parameter | Criterion |
|---|:---:|
| Tag alignment | ±5° |
| Sonar / camera staging | ±1 cm / ±1.5 cm |
| Flip-assist position / heading recovery | 1 cm / 3° |
| Return-slot lateral alignment | 2 cm |
| Localization landmark residual | 12 cm max |

### Validation against requirements

| Requirement | Validation method |
|---|---|
| Remove all blocks | Count blocks left inside the pen |
| Invert each block | Mark the original top face and check its final orientation |
| Respect boundaries | Observe the robot while searching |
| Avoid collisions | Observe the robot while carrying |
| Return home | Measure final position and heading against the home mark |
| Option 1 | Check every block lies fully inside the return rectangle |
| Option 2 | Compare the computed start pose to a measured position and heading |

## Known Limitations

- Some regions of the pen, mainly near the far corners, may remain outside the camera's detection range from both scan positions.
- In localization mode, blocks must use IDs 4 to 12; IDs 1 to 3 are reserved for the walls.
- All three wall tags must be observed during the localization scan, and the start needs about 28 cm (estimated) of clearance from every edge.
- The 2 cm placement check uses the estimated cube position, so actual placement error may be larger.
- All faces of a block share one tag, so the robot can't sense which side is up.
- Following initial landmark-based localization, the robot relies on encoder-based dead reckoning. Position and heading errors may accumulate throughout the mission (about 10° heading error was observed in Milestone 2 trials).

## Conclusion

Milestone 4 brought together the feedback control, computer vision, dead reckoning, and mechanical manipulation developed throughout the course. Our final solution prioritizes simplicity and reliability by reusing previously tested subsystems while adding autonomous block acquisition, organized delivery, and landmark-based localization.

The most significant lesson was that a successful mechatronic system depends on the integration of mechanical design, electronics, sensing, and control rather than the performance of any single component. Increasing software complexity did not necessarily improve performance; several of our most useful improvements came from simplifying decisions, recalibrating sensors, and reusing tested functions.

Future improvements would focus on expanding search coverage, reducing accumulated odometry error through repeated landmark localization, and improving block placement accuracy.nd control rather than the performance of any single component. Increasing software complexity did not necessarily improve performance; several of our most useful improvements came from simplifying decisions, recalibrating sensors, and reusing tested functions.

Future improvements would focus on expanding search coverage, reducing accumulated odometry error through repeated landmark localization, and improving block placement accuracy.
