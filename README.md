<div align="center">

# 🤖 TME 441 Milestone 4
### AC-Team 9 · Map the Play Pen, Remove Every Block, Flip It Over

![Board](https://img.shields.io/badge/Board-Arduino%20Mega%202560-00979D?logo=arduino&logoColor=white)
![Vision](https://img.shields.io/badge/HuskyLens-AprilTag%20Mapping-orange)
![Sonar](https://img.shields.io/badge/HC--SR04-Approach%20%2B%20Clearance-green)
![Baud](https://img.shields.io/badge/Serial-115200%20baud-blue)

</div>

---

## 📌 Overview

The robot clears a **150 cm square play pen** of 2 to 4 cubes. Each cube has one AprilTag ID (1 to 12) on all six faces.

1. 🗺️ **Learn:** drive a 3 × 3 grid of scan stations, spin 360° at each, and build a map of block centers from AprilTag range and heading.
2. 🎯 **Pick:** go to the nearest pending block, stage in front of it, and grip it using the Milestone 3 sonar approach.
3. 🚚 **Extract:** carry it to the nearest pen edge and release it outside the boundary (tip 1).
4. 🔄 **Invert:** back off, regrip the same block, push 10 cm further, and release again (tip 2). Two same-axis quarter turns = 180°.
5. 🔁 **Repeat:** re-scan, remove anything left, then drive back to the start and lower the pivot.

Builds on [Milestone 3](https://github.com/alexbrown989/tme441-milestone-3): same claw, pivot, sonar approach, drive PID and odometry.

### Mission Flow (`M`)

```mermaid
flowchart TD
    S[Reset odometry · clear map · open claw] --> L[🗺️ learnMap<br/>3×3 stations, 360° sweeps]
    L --> Q{Pending blocks?}
    Q -- Yes --> R[removeOneBlock<br/>nearest pending ID]
    R --> Q
    Q -- No --> D{Done?<br/>≥2 removed and count matches,<br/>or a re-scan found nothing new}
    D -- No, passes left --> L
    D -- Yes --> H[🏠 Route to start · face 0° · lower pivot]
    R -. any step fails .-> X[⛔ Stop, grip preserved]
```

### One Block Removal (`T`)

```mermaid
flowchart LR
    A[Stage<br/>try 8 headings] --> B[Face tag<br/>±2°]
    B --> C[Sonar ↔ camera<br/>range check]
    C --> D[M3 approach<br/>shift · grip · lift]
    D --> E[Turn to nearest edge<br/>drive out · release]
    E --> F[Back 15 · unshift<br/>regrip outside]
    F --> G[Forward 10<br/>release]
    G --> H[Check drop is past edge<br/>reverse back inside]
    H --> I[✅ Mark REMOVED]
```

---

## 🗺️ Field Frame

Origin is the starting corner. **+X** is the robot's initial heading, **+Y** is to its left. The robot starts at (`START_X_CM`, `START_Y_CM`) = (30, 30).

```
  Y (cm)
 150 ┌─────────────────────────┐
     │                         │
 120 │   ●───────●───────●     │   ● scan station
     │   │                     │   ─ serpentine order
  75 │   ●───────●───────●     │
     │                   │     │
  30 │   ●───────●───────●     │
     │   ▲ start               │
   0 └─────────────────────────┘
     0   30      75     120  150  X (cm)
```

Stations sit at `SCAN_INSET_CM` (30) from each wall. The robot only drives where it stays `BODY_CLEARANCE_CM` (28) from the walls, except when it deliberately crosses an edge to drop a block.

---

## 🧰 Hardware

| | Part | Role |
|:---:|---|---|
| <img src="imgs/hc_sr04_ultrasonic_128w.png" width="80"> | **HC-SR04** ultrasonic | Grip approach, range cross-check, forward clearance while routing |
| <img src="imgs/stepper_motor_128w.png" width="80"> | **Geared stepper** (2048 steps/rev) | Opens / closes the claw |
| <img src="imgs/uln2003_driver_board_128w.png" width="80"> | **ULN2003** driver board | Drives the stepper coils |
| <img src="imgs/micro_servo_128w.png" width="80"> | **Micro servo** | Pulls the lift string around the pivot |
| <img src="imgs/to220_regulator_128w.png" width="80"> | **TO-220 regulator** | Actuator power |

Plus the M2 chassis: two encoder DC drive motors and a HuskyLens in **Tag Recognition** mode on Serial3.

---

## 🔌 Wiring (Mega 2560)

| Device | Pins |
|---|---|
| ULN2003 IN1 / IN2 / IN3 / IN4 | `A0` / `A1` / `A2` / `A3` |
| Servo signal | `A8` |
| HC-SR04 TRIG / ECHO | `D22` / `D23` |
| Right motor | DIR `D8` / `D7`, PWM `D9` |
| Left motor | DIR `D11` / `D12`, PWM `D10` |
| Right encoder | `D18` / `D2` |
| Left encoder | `D3` / `D19` |
| HuskyLens (Serial3, 9600) | Camera TX → `D15` (RX3), Camera RX → `D14` (TX3) |

> [!NOTE]
> The stepper is built as `Stepper(2048, IN1, IN3, IN2, IN4)` because the Arduino `Stepper` library needs that coil sequence. Physical wires still go IN1 to IN4 → `A0` to `A3` in order.

> [!WARNING]
> The physical power cutoff is the only emergency stop. Support the cube before cutting power or sending `x`, since releasing the coils drops the grip.

---

## 📁 Code Layout

```
tme441-milestone-4-Team9/
├── tme441-milestone-4.ino   # ★ main sketch: setup(), serial menu, optional auto-run
├── milestone4.ino           # ★ M4: exit choice, staging, grip, two tips, full mission
├── learning.ino             # ★ M4: tag map, scan grid, collision-checked routing
├── config.h                 # all tunables, incl. new M4 play pen section
├── mission.ino              # M3 sonar approach, side shift, single cube mission
├── manipulation.ino         # servo + stepper claw control
├── sensors.ino              # HC-SR04, HuskyLens init, cube diagnostics
├── camera.ino               # AprilTag range + heading
├── navigation.ino           # M2 tag search / live approach, test drives
├── driving.ino              # encoder drive / turn with accel + decel
├── odometry.ino             # dead reckoning (now also tracks signed travel s)
├── motor_control.h          # motor driver + wheel PID
├── verification.ino         # tag measurement CSV
├── tme441-milestone-3.ino   # old M3 main sketch (see caution)
├── claw_test.ino            # standalone actuator test (see caution)
├── team_9_test.ino          # standalone actuator test (see caution)
└── imgs/
```

> [!CAUTION]
> **Only one file can have `setup()` and `loop()`.** Arduino IDE merges every `.ino` in the folder into one sketch. `tme441-milestone-3.ino`, `claw_test.ino` and `team_9_test.ino` each define their own, and `tme441-milestone-3.ino` also redeclares the shared globals. Move those three into their own folders before compiling `tme441-milestone-4.ino`.

---

## 🚀 Getting Started

1. Clone into a folder that matches the main sketch name:
   ```bash
   git clone https://github.com/alexbrown989/tme441-milestone-4-Team9 tme441-milestone-4
   ```
2. Move the three extra sketches out (see above).
3. Open `tme441-milestone-4.ino`, select **Arduino Mega or Mega 2560**.
4. Install libraries: `Encoder`, `Servo`, `Stepper`, `HUSKYLENS`.
5. Upload, open Serial Monitor at **115200 baud**, send `?`.

> [!NOTE]
> With `AUTO_RUN_M4 = false` (default) nothing moves at boot. Set it to `true` to run M4 once, `START_DELAY_MS` (3 s) after each power-on or reset. Manual commands still work afterward.

---

## ⌨️ Serial Commands

### 🗺️ Milestone 4

| Key | Action |
|:---:|---|
| `L` | Learn map (scan all stations) |
| `P` | Print map as CSV: `ID, X_cm, Y_cm, observations, PENDING/REMOVED` |
| `T` | Remove the nearest pending block (needs a map from `L`) |
| `M` | **Full M4 mission** |

### 🦾 Claw & 🪢 Pivot

| Key | Action |
|:---:|---|
| `t` | Close / open test |
| `+` / `-` | Close / open claw |
| `x` | Release coils (claw position becomes unknown, reset needed) |
| `s` | Servo sweep down → lift → down |
| `[` / `n` / `]` | Servo 0° / 90° / 180° |
| `g###` | Exact servo angle, e.g. `g135` |

### 📏 Sensing

| Key | Action |
|:---:|---|
| `u` | Ultrasonic range |
| `c` | Cube pixels (object tracking diagnostics) |
| `i` / `k` | Camera to Object Tracking / Tag Recognition |
| `v` | Tag verification CSV for `VERIFY_TAG_ID` |

### 🚗 Drive & Older Missions

| Key | Action |
|:---:|---|
| `w` / `d` | Drive forward / back 5 cm |
| `l` / `r` | Turn left / right 15° |
| `p` | Print odometry pose |
| `a` | M3 approach only |
| `m` | M3 single cube mission |
| `B` | Original M2 three-tag mission |
| `1` `2` `3` | Drive to that tag (send `k` first) |
| `h` | Return to odometry origin |

> [!NOTE]
> `a`, `m` and `B` clear the learned map, since they move the robot outside the M4 frame. Run `L` again before `T`.

---

## 🧠 How It Works

### Learning the map (`learning.ino`)
- At each station the robot reads all 12 tag IDs, turns `MAP_SCAN_ANGLE_DEG` (30°), and repeats for a full circle.
- A sighting counts only if range is 10 to 155 cm, heading is within ±25°, and the estimated center lands inside the pen.
- The block center is placed half a cube behind the tag face, along the camera's line of sight.
- Each ID keeps its **best** sighting, scored by `range + 2 × |heading|`, so close and centered views win.
- Sightings carry over between scans until the block is removed, so a block hidden on one pass isn't lost.

### Moving safely
- **Collision check:** every straight move is rejected if its path passes within `BODY_CLEARANCE_CM` + half a cube of any other mapped block.
- **Boundary check:** start and end points must stay `BODY_CLEARANCE_CM` inside the walls, unless the move is a deliberate drop.
- **Routing:** try a direct line first; if blocked, try going through one scan station.
- **Step and check:** long moves are split into 25 cm steps. Before each step the sonar must not see anything inside the step plus clearance. Sonar is skipped while carrying, since the cube can block it.

### Removing a block (`milestone4.ino`)
1. **Pick target:** nearest pending block to the robot.
2. **Pick exit:** nearest of the four walls. Drop target is `DROP_OUTSIDE_CM` (14) past that wall.
3. **Stage:** try 8 headings around the block (direct first, then ±45°, ±90°, ...) until one has a safe route, room for the claw, and the tag in view.
4. **Grip:** turn until the tag is within ±2°. Sonar range must agree with the camera within `TAG_SONAR_MATCH_CM` (12). Then the M3 sequence: sonar to 30 cm staging, side shift, encoder drive to `GRIP_DEPTH_CM`, close, lift.
5. **Tip 1:** turn to the exit heading, drive until the lifted cube is over the drop target, open the claw.
6. **Tip 2:** back 15 cm, undo the side shift, regrip from the same direction, drive 10 cm further out, open again.
7. **Confirm and retreat:** the estimated drop center must be at least half a cube past the wall. Then reverse in 15 cm steps until back inside.

### Ending the mission
- Up to **5** learn / remove passes, at most **4** removals total.
- Finishes when at least 2 blocks are removed **and** either the count equals `EXPECTED_BLOCKS`, or (with an unknown count) a full-coverage re-scan found nothing new.
- Then routes back to the start, faces the original heading, and lowers the pivot.

### Startup checks
`runMilestone4()` refuses to start if the claw state is unknown, the start point is outside the safe area, `SCAN_INSET_CM` < `BODY_CLEARANCE_CM`, camera and sonar are more than 2 cm apart sideways, `EXPECTED_BLOCKS` isn't 0 or 2 to 4, or `FLIPS_REQUIRED` isn't 2.

---

## ⚙️ Configuration (`config.h`)

### Section 6: Milestone 4 play pen

| Constant | Default | Meaning |
|---|:---:|---|
| `AUTO_RUN_M4` | `false` | Run M4 once at boot |
| `START_DELAY_MS` | `3000` | Wait before auto-run |
| `TAG_COUNT` | `12` | Possible tag IDs (not blocks present) |
| `EXPECTED_BLOCKS` | `0` | 0 = unknown, else 2 to 4 |
| `FIELD_CM` | `150` | Pen side length |
| `START_X_CM` / `START_Y_CM` | `30` / `30` | Axle midpoint at start, field frame |
| `BODY_CLEARANCE_CM` | `28` | Robot swept radius incl. held cube |
| `SCAN_INSET_CM` | `30` | Scan grid inset from walls |
| `SCAN_ROWS` | `3` | Grid is `SCAN_ROWS × SCAN_ROWS` |
| `MAP_SCAN_ANGLE_DEG` | `30` | Turn between reads (12 headings) |
| `MAP_MAX_RANGE_CM` | `155` | Ignore tags farther than this |
| `BLOCK_WIDTH_CM` | `7.62` | Cube side (3 in) |
| `SENSOR_FORWARD_CM` | `8` | Axle midpoint to camera / sonar |
| `SENSOR_LEFT_CM` | `0` | Sideways offset of camera / sonar |
| `TAG_SONAR_MATCH_CM` | `12` | Max camera vs sonar disagreement |
| `MAP_DRIVE_STEP_CM` | `25` | Max step between sonar checks |
| `DROP_OUTSIDE_CM` | `14` | Drop point past the wall |
| `FLIP_RETREAT_CM` | `15` | Back-off after each release |
| `SECOND_FLIP_FORWARD_CM` | `10` | Extra push on tip 2 |
| `FLIPS_REQUIRED` | `2` | Quarter turns per block |

`LIFTED_CUBE_REACH_CM` is derived: `SONAR_FORWARD_CM + GRIP_DEPTH_CM + BLOCK_WIDTH_CM / 2`.

### Changed from M3

| Constant | M3 | M4 |
|---|:---:|:---:|
| `CLOSE_STEPS` | `-2048` | `-4000` |
| `GRIP_DEPTH_CM` | `20` | `18.5` |

Claw, servo, approach and M2 calibration values are otherwise the same as Milestone 3.

---

## ⚠️ Known Limitations

- Every face of a cube has the same tag, so the code can't tell which face is up. It counts **completed two-tip sequences**, not confirmed inversions.
- Drop positions and the robot's own position come from encoder odometry, which drifts with wheel slip.
- Sonar is off while carrying, and no echo does not prove the path is clear.
- Claw and pivot positions are commanded, not sensed.
- A failed step stops the robot with the grip held. Support the cube before recovering.

---

## 🔗 References

- [Team 9 Milestone 3](https://github.com/alexbrown989/tme441-milestone-3)
- [Team 9 Milestone 2](https://github.com/Kayakgirl365/team9-milestone-2)
- [HuskyLens wiki](https://wiki.dfrobot.com/sen0305/docs/22634)
