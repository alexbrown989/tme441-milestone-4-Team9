<div align="center">

# 🤖 TME 441 Milestone 4: Tidy the Play Pen
### AC-Team 9

![Board](https://img.shields.io/badge/Board-Arduino%20Mega%202560-00979D?logo=arduino&logoColor=white)
![Vision](https://img.shields.io/badge/HuskyLens-AprilTags-orange)
![Option 1](https://img.shields.io/badge/Option%201-Return%20Zone%20%28%2B0.2%29-purple)
![Option 2](https://img.shields.io/badge/Option%202-Localization%20%28%2B0.2%29-0e9ab8)

</div>

## 📌 Overview

The robot clears 2 to 4 AprilTag blocks from a 150 × 150 cm play pen. It finds each block, carries it out, flips it upside down, and finishes at its home position and heading.

We completed **both extra labor options**:

| | Requirement | Our solution |
|---|---|---|
| **Base** | Remove blocks, flip them, return home | Scan, grab the first block seen, deliver, repeat |
| **Option 1** | All blocks end in the 50 × 25 cm return zone without hitting other blocks | Four assigned slots, path checking, detours |
| **Option 2** | Start anywhere and find your own position from the corner tags | 360° scan of wall tags 1 to 3, best-fit pose |

**Strategy:** look, grab the first block you see, deliver it, repeat.

## 🗺️ Field Layout

Origin is the home corner. +x is the home heading, +y is to the left.

<p align="center">
  <img src="docs/field-layout.svg" alt="To-scale play pen layout with scan areas, return zone and corner wall tags" width="900">
</p>

## 🧭 Mission Flow

```mermaid
flowchart TD
    S{"Start"} -- "M: home corner" --> A["Scan from corner, 0° to 90°"]
    S -- "Z: random spot" --> L["Localize from wall tags 1 to 3"]
    L --> B["Scan 360° from start spot"]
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

| Command | Mode | Main function |
|:---:|---|---|
| `M` | Base mission from the home corner (Option 1 if enabled) | `runMilestone4()` |
| `Z` | Random start: localize, then the full mission (both options) | `runLocalizedMission()` |
| `Q` | Localize only and print the pose | `localizeFromCorners()` |

Both modes share the same mission code (`runMissionCore()`). The only difference is how the robot learns where it is.

## 📍 Option 2: Localization

The robot is placed anywhere inside the pen at any heading. It uses the three large Milestone 2 tags at the corners as landmarks.

| Wall tag | Position (cm) |
|:---:|:---:|
| 1 | (150, 0) |
| 2 | (150, 150) |
| 3 | (0, 150) |

**Steps** (`localization.ino`):

1. Turn a full 360° in 15° steps, stopping to read the camera at each step.
2. For each wall tag, keep the most centered sighting (within ±20° of center and 10 to 230 cm away). Centered readings are the most accurate.
3. Convert each sighting to a point in the robot's own starting frame using encoder odometry.
4. Find the rotation and offset that best line up the three measured points with their known positions (a 2D least-squares fit).
5. Accept the result only if every tag lands within **12 cm** of where it should be and the robot is inside the turning clearance. Otherwise stop.

**The fit:** with measured points **p**ₖ, known points **g**ₖ, and their averages p̄ and ḡ:

$$
\phi = \operatorname{atan2}\Big(\sum_k (\mathbf{p}_k-\bar{p}) \times (\mathbf{g}_k-\bar{g}),\ \sum_k (\mathbf{p}_k-\bar{p}) \cdot (\mathbf{g}_k-\bar{g})\Big), \qquad \mathbf{t} = \bar{g} - R(\phi)\,\bar{p}
$$

The robot's field pose is then **R**(φ)·(x, y) + **t**, with heading ψ + φ. This needs no starting guess, and it uses all three tags, so one slightly bad reading doesn't throw off the result.

In this mode, IDs 1 to 3 are treated as walls and are never picked up.

## 🦾 Picking Up a Block

1. Turn until the tag is within ±5° of center.
2. Drive to 30 cm from the block.
3. Side-shift so the claw (5.5 cm left of the sensors) lines up with the block.
4. Drive straight to 18 cm, close the claw, lift.

| Sonar reading | Distance used |
|---|---|
| Agrees with camera, under 40 cm | Sonar (±1 cm) |
| Missing or disagrees | Camera, read twice (±1.5 cm) |
| Much closer than camera | Stop: another block may be in the way |

## 🔄 Flipping the Block

Each lift rotates the held cube **90°** on the claw pivot. Two lifts make **180°**.

```
  start        lift 1       lift 2
 ┌─────┐      ┌─────┐      ┌─────┐
 │  ▲  │  ->  │  ►  │  ->  │  ▼  │
 └─────┘      └─────┘      └─────┘
```

**Flip assist:** after each lift, the robot drives 5 cm forward to finish the quarter turn. It then reverses each wheel by exactly the encoder distance it just traveled. If it doesn't end up within **1 cm and 3°** of where it started, it stops (`flipAssist()`).

## ⭐ Option 1: Return Zone

Blocks are lined up in the 50 × 25 cm zone outside the y = 0 edge, in four slots at x = 56, 69, 81 and 94 cm.

**Delivery** (`organizedDelivery()`):

1. Pick up the block. This is the first flip.
2. Carry it to the nearest free slot's lane at y = 46 and face −y.
3. Drive out and release at y = −12.
4. Back up 15 cm and regrip the same tag. This is the second flip.
5. Release in place if the cube fits: inside the zone, within 2 cm of the slot center, and clear of earlier cubes.
6. If it doesn't fit, make one small correction move (at most 18 cm forward and 4 cm sideways), check again, then release.

**Avoiding other blocks while carrying:**

- Every visible block is remembered with its estimated position.
- Before each leg (up to 18 cm), the camera and sonar check for blocks ahead. A sonar echo ahead shortens the leg.
- If another block is within 18.8 cm of the carrying path's centerline, the robot tries detours at (75, 75), (35, 75), (115, 75), (35, 46) or (115, 46).
- Turning while holding a block needs 31.8 cm of clearance from known blocks.

Set `USE_RETURN_ZONE = false` to use the base nearest-edge removal instead.

## 📐 Calibration

Distance from the camera follows **d = K / h**, where h is the tag height in pixels.

**Block tags** (measured for Milestone 4):

| Distance (cm) | Tag height (px) | K = d × h | Predicted (cm) |
|---:|---:|---:|---:|
| 30 | 44 | 1320 | 31.4 |
| 50 | 28 | 1400 | 49.4 |
| 55 | 26 | 1430 | 53.2 |
| | **Mean** | **1383.3** | max error 1.8 |

**Wall tags:** K = 3360, carried over from the Milestone 2 calibration. These tags are larger, so they're readable out to 230 cm.

- The first block-tag guess (K = 1800) read distances 30% too long, so blocks inside the pen looked like they were outside.
- Block tags stop being recognized past about 55 cm.
- **Home position:** the robot stopped 15 cm short of center, so home was corrected to 30 − 15/√2 = **19.4 cm** from each edge.

| Value | Setting |
|---|:---:|
| Claw travel | 4000 steps |
| Grip distance | 18 cm |
| Wheel diameter / track width | 8.0 / 17.85 cm |
| Encoder resolution | 65 ticks/cm |

## 🔌 Wiring (Mega 2560)

| Device | Pins |
|---|---|
| HuskyLens | Serial3 (`D14`, `D15`), 9600 baud |
| HC-SR04 sonar | TRIG `D22`, ECHO `D23` |
| Claw stepper (ULN2003) | `A0` to `A3` |
| Lift servo | `A8` |
| Right motor / encoder | DIR `D8` `D7`, PWM `D9` / `D18` `D2` |
| Left motor / encoder | DIR `D11` `D12`, PWM `D10` / `D3` `D19` |

## 📁 Files

| File | Purpose |
|---|---|
| `tme441-milestone-4.ino` | Main sketch, setup, serial menu |
| `config.h` | All tunable values |
| `playpen.ino` ⭐ | Mission, pickup, flip assist, delivery, path checks |
| `localization.ino` ⭐ | Option 2 wall-tag localization |
| `learning.ino` ⭐ | Scanning and block positions |
| `camera.ino` / `sensors.ino` | Tag distance and bearing, sonar |
| `driving.ino` / `motor_control.h` | PID speed control, straight moves and turns |
| `odometry.ino` | Dead reckoning, return home |
| `mission.ino` / `manipulation.ino` | Milestone 3 approach, claw and servo |
| `navigation.ino` / `verification.ino` | Milestone 2 tools kept for testing |

⭐ = new for Milestone 4

## 🚀 Running It

1. Install libraries: `Encoder`, `Servo`, `Stepper`, `HUSKYLENS`.
2. Teach the HuskyLens tags 1 to 12 in order (Tag Recognition mode).
3. Upload and open Serial Monitor at **115200 baud**.
4. Open the claw, place the robot, and send a command:
   - **Base / Option 1:** home corner facing +x, send `M`.
   - **Both options:** anywhere at least 28 cm from every edge, send `Z`.

| Key | Action |
|:---:|---|
| `M` / `Z` | Full mission from home / from a random start |
| `Q` | Localize only |
| `L` / `T` | Scan once / remove nearest block |
| `D` | Show visible tags and distances (calibration) |
| `P` / `p` | Print block map / robot pose |
| `E` / `J` | Encoder counts / motor test (wheels lifted) |
| `?` | Full command menu |

| Setting in `config.h` | Effect |
|---|---|
| `AUTO_RUN_M4 = true` | Start automatically 3 s after power-on |
| `AUTO_LOCALIZE_M4 = true` | Auto-start uses the random-start mission (`Z`) |
| `USE_RETURN_ZONE = false` | Nearest-edge removal instead of Option 1 |
| `EXPECTED_BLOCKS` | 0 = unknown, otherwise 2 to 4 |

## 🧱 Development Challenges and Lessons Learned

Milestone 4 combined the navigation, feedback control, dead reckoning, and mechanical manipulation developed throughout the previous three milestones. Although these systems worked independently, integrating them into a fully autonomous robot introduced several challenges.

### Search and Navigation

Our initial approach used an S-pattern to search the playpen and record the locations of detected AprilTags. However, the robot often continued its predetermined search pattern rather than immediately approaching a recognized block. We experimented with continuous camera monitoring during movement, but this introduced additional complexity and inconsistent driving behavior.

We eventually simplified the search strategy to check for blocks at the starting position before moving toward the center of the playpen. The robot now stops searching when an eligible block is detected and attempts to collect it immediately.

### Motor Control and Encoders

During integration, we encountered inconsistent forward movement and instances where the encoders were not registering progress. Rather than redesigning the entire motor-control system, we restored the PID and encoder-based driving functions that worked in previous milestones. Camera measurements were separated from the wheel-control loop, and additional diagnostic commands were introduced to help isolate motor and encoder problems.

### Camera Calibration and Sensor Integration

The original camera calibration from Milestone 2 was not suitable for the smaller AprilTags used in Milestone 4. We recalibrated the HuskyLens using physical distance measurements, giving an average calibration constant of 1383.3. Testing also revealed a practical tag recognition limit of approximately 55 cm. The Milestone 2 calibration is still used for the larger wall tags during localization.

Our final approach combines camera-based identification, distance and heading estimation with ultrasonic measurements for more accurate positioning near the block.

### Mechanical Manipulation

The claw and lifting mechanism developed in Milestone 3 were retained to minimize mechanical redesign. Through testing, we adjusted the stepper motor travel to 4000 steps and reduced the gripping distance to 18 cm.

To achieve the required 180° inversion, each lift rotates the cube 90°, so the robot grips and lifts each block twice. A short forward-and-back move after each lift completes the turn. The return move uses the measured encoder travel, so the robot ends up back where it started instead of drifting. This approach utilizes gravity and our existing mechanism rather than introducing another actuator.

### Extra Labor Option 1: Better Block Organization (+0.2)

For the additional challenge, we implemented a designated return area measuring 50 × 25 cm. The program assigns available placement locations, remembers previously removed blocks, and checks estimated travel paths for obstructions. The original nearest-boundary removal strategy remains available through a configuration setting.

### Extra Labor Option 2: On-Line Localization (+0.2)

The robot can also start at a random position and heading. It scans for the three corner wall tags and computes its pose with a least-squares fit, then runs the same mission. Requiring all three tags and checking the fit error lets the robot refuse to start from a bad position estimate instead of driving blind.

### What We Simplified

| Before | Problem | Now |
|---|---|---|
| 3 × 3 grid of 360° scans | Ignored blocks it had already seen | Scan from start and center, stop at first block |
| Camera reads while driving | Jerky, inconsistent moves | Stop, read, then move |
| Sonar had to confirm every block | Missed echoes stopped the mission | Camera confirms, sonar refines |
| ±3° aiming | Small turns overshot back and forth | ±5° |
| Camera constant 1800 (guess) | Distances 30% too long | Measured 1383.3 |
| Fixed 10 cm push for the second flip | Pushed cubes past the narrow zone | Measured forward-and-back flip assist, release in place |

### Lessons Learned

The largest lesson from this milestone was that increasing software complexity does not necessarily improve robot performance. Several of our most useful improvements came from simplifying the decision-making process, recalibrating sensors, and reusing previously tested functions.

This project demonstrated the importance of iterative testing, modular programming, sensor integration, and understanding the physical limitations of a mechatronic system. Although simulation helped evaluate our decision-making and navigation algorithms, physical testing remains necessary to verify complete search coverage, collision avoidance, block inversion, and placement accuracy.

## ⚠️ Known Limitations

- The far corners of the pen (hatched in the diagram) are beyond the 55 cm block-tag range.
- In localization mode, blocks must use IDs 4 to 12, because IDs 1 to 3 are reserved for the walls.
- Localization needs all three wall tags in view, and the random start must be at least 28 cm from every edge.
- All faces of a block share one tag, so the robot can't confirm which side is up.
- Position comes from wheel encoders between camera fixes and drifts with wheel slip.
