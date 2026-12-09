<div align="center">

# 🤖 TME 441 Milestone 4: Tidy the Play Pen
### AC-Team 9 · Find every block, remove it from the pen, flip it upside down, return home

![Board](https://img.shields.io/badge/Board-Arduino%20Mega%202560-00979D?logo=arduino&logoColor=white)
![Vision](https://img.shields.io/badge/HuskyLens-AprilTag%20Recognition-orange)
![Sonar](https://img.shields.io/badge/HC--SR04-Final%20Approach-green)
![Extra](https://img.shields.io/badge/Extra%20Labor-Organized%20Return%20Zone%20%28%2B0.2%29-purple)
![Baud](https://img.shields.io/badge/Serial-115200%20baud-blue)

</div>

---

## 📌 Overview

Two to four 7.62 cm cubes, each printed with a single AprilTag ID on all six faces, are placed randomly inside a **150 × 150 cm play pen**. Starting from the corner, the robot must find each block, carry it out of the pen, turn it upside down, and finally return to its starting position and heading.

Our solution in one sentence: **look, grab the first block you see, deliver it, repeat.**

| Step | What the robot does | Main function |
|:---:|---|---|
| 1 | 🔭 **Launch scan:** look inward from the starting corner (0° to 90°, 15° steps) | `launchSearch()` |
| 2 | 🎯 **Center scan:** drive to (75, 75) and turn in 15° steps until an eligible tag appears | `goInterior()`, `learnMap()` |
| 3 | 🦾 **Pick up:** center the tag, stage at 30 cm, side-shift for the claw, grip at 18 cm, lift | `gripBlock()` |
| 4 | 🚚 **Deliver:** carry the block to a free slot in the return zone, checking the path for other blocks | `organizedDelivery()` |
| 5 | 🔄 **Invert:** release (tip 1), back off, regrip, release again (tip 2) = 180° | `organizedDelivery()` |
| 6 | 🔁 **Repeat** from the center until a full scan finds nothing, then 🏠 **return home** | `runMilestone4()`, `returnHome()` |

The original requirement (shortest path to the nearest boundary) is still fully implemented and can be selected with one setting: `USE_RETURN_ZONE = false`.

---

## 🗺️ Field Frame and Layout

The origin is the starting corner. **+X** points along the robot's initial heading, **+Y** is to its left. Drawn to scale below (1 column = 5 cm, 1 row = 7.5 cm).

```
150 ┌─────────────────────────────┐
    │                             │
    │                             │
    │         ...........         │      S   start (axle at 19.4, 19.4)
    │       ...         ...       │      C   center scan point (75, 75)
    │      ..             ..      │      .   55 cm camera range from center
    │     .                 .     │      *   55 cm camera range from start
    │    .                   .    │          (launch scan, 0° to 90° only)
    │   .                     .   │      v   delivery staging points (y = 46)
    │   .                     .   │      1-4 return zone slots
 75 │   ****       C          .   │
    │   .   ***               .   │
    │   .      **             .   │
    │    .      **           .    │
 45 │     .   v--v-v--v     .     │
    │      ..     *       ..      │
    │       ..     *    ...       │
    │   S     .....*.....         │
    │                             │
    │                             │
  0 └─────────┬─────────┬─────────┘
              │         │
              │1  2 3  4│          Return zone: 50 × 25 cm, outside the y = 0 edge
-25           └─────────┘
    0         50   75   100       150   X (cm)
```

### Safety margins

| Margin | Value | Applies to |
|---|:---:|---|
| `BODY_CLEARANCE_CM` | 28 cm | Axle distance from every edge for any **turn** (swept radius incl. held cube) |
| `PICKUP_AXLE_CLEARANCE_CM` | 20 cm | Final **straight** grip move only, so blocks near an edge can still be reached |
| Launch exception | 19.4 cm | Only at the starting corner, and only for the first inward leg |
| Removal exception | outside allowed | Brief boundary crossing while delivering and flipping a block |

---

## 🧭 Mission Flow (`M`)

```mermaid
flowchart TD
    A["Reset odometry · clear map<br/>open claw · lower pivot"] --> B["🔭 launchSearch<br/>inward views 0° to 90°"]
    B --> C{"Block seen<br/>at launch?"}
    C -- Yes --> D["Drive 24 cm inward on the diagonal<br/>(stops early if sonar sees something)"]
    D --> E["learnMap + removeOneBlock"]
    E --> F
    C -- No --> F["🎯 goInterior to center (75, 75)<br/>stop 30 cm short if sonar sees an obstacle"]
    F --> G["learnMap<br/>turn 15° at a time, stop at first eligible tag"]
    G --> H{"Eligible<br/>block?"}
    H -- Yes --> I["removeOneBlock<br/>pick up · deliver · invert"]
    I --> J{"Pass < 5 and<br/>removed < 4?"}
    J -- Yes --> F
    J -- No --> X["⛔ Stop, report"]
    H -- No --> K["🏠 returnHome<br/>drive to origin · restore 0° heading"]
    K --> L["Report blocks removed<br/>✅ success if ≥ 2 and count matches"]
    I -. any step fails .-> X
```

**Key design decision:** the scan stops the moment one eligible block is visible. The robot never tries to map the whole pen before acting. This removed the "sees the block but keeps spinning" failure we fought during integration (see [Development Challenges](#-development-challenges-and-lessons-learned)).

---

## 🦾 Picking Up a Block (`gripBlock`)

```mermaid
stateDiagram-v2
    [*] --> Prepare: open claw, pivot down
    Prepare --> TooClose: tag range < 20 cm
    TooClose --> Center: back straight up to 15 cm
    Prepare --> Center
    Center --> Measure: tag heading within ±5°
    Measure --> Approach: gap outside staging tolerance
    Approach --> Prepare: step ≤ 25 cm (sonar) or ≤ 15 cm (camera)
    Measure --> Confirm: within tolerance, camera only
    Confirm --> Shift: second camera read agrees within 3 cm
    Measure --> Shift: within ±1 cm, sonar
    Shift --> Grip: side shift = gap·tan(heading) − 5.5 cm
    Grip --> Lift: straight to 18 cm, close claw (4000 steps)
    Lift --> [*]: servo to 180°
```

### Which sensor sets the distance?

The camera identifies the block and gives its bearing. The sonar is more precise up close, but it is a wide-beam sensor that can't tell which object it is hearing. So the code only trusts the sonar when it agrees with the camera:

| Condition | Distance source | Staging tolerance |
|---|---|:---:|
| Sonar valid, within max(8 cm, 25%) of camera range, and either reading ≤ 40 cm | **Sonar** | ±1.0 cm |
| Sonar missing, unstable, or disagrees | **Camera** (two matching reads required) | ±1.5 cm |
| Sonar much **nearer** than camera (by > max(12 cm, 35%)) | **Abort:** another block may be in the way | n/a |

### Final approach geometry (top view)

```
                 sonar + camera (8 cm ahead of axle)
                 │
   ┌────────┐    │◄──────── 30 cm staging gap ────────►┌─────┐
   │ robot ●├────┤                                     │ cube│  tag
   └────────┘    │                                     └─────┘
        axle         1. turn until tag heading ≤ 5°
                     2. side-shift (two 90° turns) so the claw,
                        mounted 5.5 cm left of the sensors, lines up
                     3. drive straight until gap = 18 cm, close, lift
```

The side shift also removes any leftover aiming error: `shift = gap × tan(heading) − CLAW_LEFT_OFFSET_CM`.

---

## 🔄 Inverting the Block

The Milestone 3 claw lifts a cube on a string-driven pivot. Releasing it at full lift tips it forward **90°** about its bottom edge. Doing that twice in the same direction turns it **upside down**:

```
     before            after tip 1          after tip 2
     ┌─────┐            ┌─────┐              ┌─────┐
     │  ▲  │    ──►     │  ►  │     ──►      │  ▼  │
     └─────┘            └─────┘              └─────┘
    top face up       rotated 90°        rotated 180° ✅
```

Between tips the robot backs up 15 cm, undoes its side shift, faces the same direction, and regrips the same tag ID. The flip axis therefore stays the same for both tips.

---

## ⭐ Extra Labor: Organized Return Zone (+0.2)

Instead of dropping blocks at the nearest edge, the robot lines them up in a **50 × 25 cm return zone** just outside the y = 0 edge (x = 50 to 100 cm).

### Slot layout

| Slot | Cube center X (cm) | Staging X (cm) | Tip 1 release Y | Tip 2 release Y |
|:---:|:---:|:---:|:---:|:---:|
| 1 | 56.25 | 50.75 | −7 cm | −17 cm |
| 2 | 68.75 | 63.25 | −7 cm | −17 cm |
| 3 | 81.25 | 75.75 | −7 cm | −17 cm |
| 4 | 93.75 | 88.25 | −7 cm | −17 cm |

Staging X is offset 5.5 cm from the slot center because the claw sits left of the robot centerline. A slot counts as occupied if any delivered cube is within 6.25 cm (half a slot) of its center.

### Delivery logic

```mermaid
flowchart LR
    A["Cube held"] --> B["checkCarryView<br/>update positions of<br/>other visible blocks"]
    B --> C["backForCarryTurn<br/>reverse ≤ 30 cm if too<br/>close to turn safely"]
    C --> D["Pick nearest free slot<br/>with a clear approach"]
    D --> E{"Direct route<br/>clear?"}
    E -- Yes --> G["Carry in 12 cm steps<br/>re-check camera + sonar<br/>between steps"]
    E -- No --> F["Try detours:<br/>(75,75) (35,75) (115,75)<br/>(35,46) (115,46)"]
    F --> G
    G --> H["Face −Y at y = 46<br/>drive out · tip 1 at y = −7"]
    H --> I["Back 15 · regrip<br/>small heading correction<br/>tip 2 at y = −17"]
    I --> J["Check cube is fully inside zone<br/>and not touching earlier cubes"]
    J --> K["Retreat inside · mark slot used"]
```

### How the path check works

Every block the camera has seen (other than the one being carried) is stored with its estimated position. A carry move from A to B is rejected if any stored block lies within the robot's **swept corridor**:

$$
d_{\perp}(\text{block},\ \overline{AB'}) < w_{\text{half}} + \tfrac{1}{2}s_{\text{cube}} = 15 + 3.81 = 18.8 \text{ cm}
$$

where B′ extends B forward by the lifted-cube reach plus the cube's half-diagonal (29.8 + 5.4 = 35.2 cm), so the carried cube can't be swung into a neighbor. Turning in place with a held cube requires 28 + 3.81 = 31.8 cm from any known block.

Before the second release the code also checks that the predicted cube footprint, rotated in the worst case, fits entirely inside the zone and is at least one cube diagonal (10.8 cm) from every earlier cube.

---

## 📐 Calibration

### Camera distance (AprilTag range)

The HuskyLens reports a bounding box in pixels. For a tag of fixed printed size, the pixel height is inversely proportional to distance (pinhole model):

$$
d = \frac{K}{h_{\text{px}}}, \qquad K = f_{\text{px}} \cdot s_{\text{tag}}
$$

The Milestone 2 constant (`RANGE_SCALE = 3360`) was for the large wall tags and the first Milestone 4 guess (1800) assumed a 6 cm tag. Both overestimated distance for the block tags, which caused blocks inside the pen to be estimated as **outside** it and ignored. We recalibrated with a tape measure, measuring from the camera lens to the tag face:

| Actual distance (cm) | Tag height (px) | K = d · h | Predicted d = 1383.3 / h | Error |
|---:|---:|---:|---:|---:|
| 30 | 44 | 1320 | 31.4 cm | +1.4 cm |
| 50 | 28 | 1400 | 49.4 cm | −0.6 cm |
| 55 | 26 | 1430 | 53.2 cm | −1.8 cm |
| **Mean** | | **1383.3** | | **max 1.8 cm** |

**Sanity check:** with the measured focal length `CAMERA_FOCAL_PIXELS = 300.4`, K = 1383.3 implies a printed tag size of 1383.3 / 300.4 = **4.6 cm**, which should match the black square printed on each block. The old value of 1800 overestimated every range by **30%**.

**Resolution limit:** one pixel of tag height is worth Δd ≈ d² / K. At 30 cm that is 0.65 cm per pixel; at 55 cm it is 2.2 cm per pixel. This is why the code hands off to the sonar for the final approach (≤ 40 cm) whenever the two agree. We also observed a practical recognition limit of about **55 cm**, which set the scan strategy.

### Camera bearing

$$
\theta_{\text{tag}} = \arctan\!\left(\frac{165.5 - x_{\text{center}}}{300.4}\right)
$$

Positive is left. With a 320 px image this gives a horizontal field of view of about 2·atan(160 / 300.4) ≈ **56°**, so 15° scan steps overlap by roughly 40°.

### Block position from one camera reading

$$
\begin{aligned}
f &= 8 + d + 3.81 \quad &&\text{(sensor offset + range + half cube)}\\
\ell &= d \tan\theta_{\text{tag}} \quad &&\text{(lateral offset)}\\
x_b &= x + f\cos\psi - \ell\sin\psi\\
y_b &= y + f\sin\psi + \ell\cos\psi
\end{aligned}
$$

where (x, y, ψ) is the robot pose from dead reckoning. A block is eligible only if (x_b, y_b) lands inside the 150 cm square.

### Starting position

The robot originally assumed its axle started 30 cm from each edge, and it consistently stopped about **15 cm short** of the center along the 45° diagonal. Correcting for that:

$$
x_0 = y_0 = 30 - \frac{15}{\sqrt{2}} = 19.4 \text{ cm}
$$

### Other calibrated values

| Quantity | Value | Source |
|---|:---:|---|
| Wheel diameter | 8.0 cm | Milestone 2 |
| Track width | 17.85 cm | Milestone 2 (turn tests) |
| Encoder ticks / wheel rev | 1632.67 | Milestone 2 → 64.96 ticks/cm |
| Claw travel | 4000 steps | Milestone 4 testing (2048 in M3) |
| Grip distance (sonar face to cube) | 18.0 cm | Milestone 4 testing (20 cm in M3) |
| Staging distance | 30 cm | Room for the two 90° side-shift turns |
| Claw offset from sensors | 5.5 cm left | Measured |
| Sonar valid window | 2 to 100 cm | Median of 3 pings, reject if spread > 3 cm |

---

## 🚗 Motion Control and Dead Reckoning

Wheel speed is controlled by the Milestone 2 PID loop (`K_P = 0.1`, `K_I = 0.001`, `K_D = 0`, 20 ms update). Every straight move and turn uses a trapezoidal speed profile:

| Parameter | Value |
|---|:---:|
| Max speed | 1100 ticks/s (≈ 17 cm/s) |
| Min speed | 180 ticks/s |
| Acceleration | +30 ticks/s per 20 ms cycle |
| Deceleration zone | last 1500 ticks (≈ 23 cm) |
| Stall detection | no encoder progress for 3 s |
| Move timeout | 60 s |

Pose is updated with the midpoint method from the course `motor_control.h`:

$$
\Delta s = \frac{\Delta s_L + \Delta s_R}{2}, \quad
\Delta\psi = \frac{\Delta s_R - \Delta s_L}{b}
$$

$$
x' = x + \Delta s\cos\!\left(\psi + \tfrac{\Delta\psi}{2}\right), \quad
y' = y + \Delta s\sin\!\left(\psi + \tfrac{\Delta\psi}{2}\right), \quad
\psi' = \psi + \Delta\psi
$$

**Camera reads never happen inside the PID loop.** The robot always stops, waits 250 ms to settle, reads the camera, then moves. This kept driving smooth and repeatable.

---

## 🔌 Hardware and Wiring (Mega 2560)

| Device | Pins | Role |
|---|---|---|
| HuskyLens (Tag Recognition) | Serial3: TX → `D15`, RX → `D14`, 9600 baud | Block ID, range, bearing |
| HC-SR04 ultrasonic | TRIG `D22`, ECHO `D23` | Final approach distance, route check |
| Geared stepper + ULN2003 | `A0` to `A3` | Claw open / close |
| Micro servo | `A8` | Pivot lift (string) |
| Right drive motor | DIR `D8` / `D7`, PWM `D9` | Drive |
| Left drive motor | DIR `D11` / `D12`, PWM `D10` | Drive |
| Right encoder | `D18` / `D2` | Odometry, PID |
| Left encoder | `D3` / `D19` | Odometry, PID |

> [!NOTE]
> The stepper is constructed as `Stepper(2048, IN1, IN3, IN2, IN4)` because the Arduino `Stepper` library expects that coil order. The physical wires still go IN1 to IN4 → `A0` to `A3` in order.

> [!WARNING]
> The physical power switch is the emergency stop. Support the cube before cutting power or sending `x`, since releasing the stepper coils opens the grip.

---

## 📁 Code Organization

```mermaid
flowchart TD
    MAIN["tme441-milestone-4.ino<br/>setup · loop · serial menu"]
    CFG["config.h<br/>all tunable constants"]
    MC["motor_control.h<br/>motor driver · wheel PID"]
    PP["playpen.ino ⭐<br/>mission · pickup · delivery · flips"]
    LRN["learning.ino ⭐<br/>scans · block map · field geometry"]
    CAM["camera.ino<br/>tag range + bearing"]
    SEN["sensors.ino<br/>HuskyLens init · sonar"]
    DRV["driving.ino<br/>profiled straight / turn moves"]
    ODO["odometry.ino<br/>dead reckoning · return home"]
    MSN["mission.ino<br/>M3 side shift + approach"]
    MAN["manipulation.ino<br/>servo + stepper claw"]
    NAV["navigation.ino<br/>M2 tag navigation (tests)"]
    VER["verification.ino<br/>tag measurement CSV"]

    MAIN --> PP
    PP --> LRN
    PP --> MSN
    PP --> MAN
    PP --> ODO
    LRN --> CAM
    LRN --> SEN
    MSN --> DRV
    DRV --> MC
    DRV --> ODO
    CAM --> SEN
    MAIN --> NAV
    MAIN --> VER
    CFG -.-> MAIN
```

| File | Lines | Purpose |
|---|:---:|---|
| `tme441-milestone-4.ino` | 192 | Main sketch: library objects, `setup()`, serial command menu, optional auto-run |
| `config.h` | 108 | Every tunable value, grouped by subsystem |
| `motor_control.h` | 97 | Motor driver functions and wheel-speed PID |
| `playpen.ino` ⭐ | 558 | Milestone 4 mission, pickup, nearest-edge and return-zone delivery, path checks |
| `learning.ino` ⭐ | 157 | Stop-and-look scans, block map, field and clearance tests |
| `camera.ino` | 81 | AprilTag range and bearing |
| `sensors.ino` | 84 | HuskyLens setup, cube diagnostics, HC-SR04 median filter |
| `driving.ino` | 117 | Encoder-profiled straight moves and turns, stall detection |
| `odometry.ino` | 70 | Dead reckoning and return to start |
| `mission.ino` | 100 | Milestone 3 side shift and sonar approach |
| `manipulation.ino` | 71 | Servo and stepper claw control |
| `navigation.ino` | 176 | Milestone 2 tag navigation, kept for drive tests |
| `verification.ino` | 20 | Tag measurement CSV for calibration |

⭐ = new or rewritten for Milestone 4.

---

## 🚀 Getting Started

1. Clone into a folder whose name matches the main sketch:
   ```bash
   git clone https://github.com/alexbrown989/tme441-milestone-4-Team9 tme441-milestone-4
   ```
2. Open `tme441-milestone-4.ino` and select **Arduino Mega or Mega 2560**.
3. Install the libraries `Encoder`, `Servo`, `Stepper` and `HUSKYLENS` (DFRobot).
4. Teach the HuskyLens tags `TAG36H11-1` through `TAG36H11-12` **in order** in Tag Recognition mode.
5. Upload, open Serial Monitor at **115200 baud**, and send `?` for the menu.
6. Place the robot in the corner facing +X with the claw **open**, then send `M`.

> [!NOTE]
> With `AUTO_RUN_M4 = false`, nothing moves at power-on. Set it to `true` to run the mission once, 3 s after each power-on or reset. Manual commands still work afterward.

---

## ⌨️ Serial Commands

### Milestone 4

| Key | Action |
|:---:|---|
| `M` | **Full Milestone 4 mission** |
| `F` | Launch scan from the corner (0° to 90°) |
| `C` | Drive to the center scan point |
| `L` | Scan in place, stop at the first eligible block |
| `P` | Print block map: `ID, X_cm, Y_cm, range_cm, status` |
| `T` | Remove the nearest eligible block (needs `L` first) |
| `D` | Print every visible tag ID, pixel height, bearing and range, plus sonar (**used for calibration**) |

### Diagnostics

| Key | Action |
|:---:|---|
| `E` | Print raw encoder counts |
| `J` | Fixed-PWM encoder test (lift the wheels first) |
| `p` | Print odometry pose |
| `u` | Ultrasonic range |
| `v` | Tag verification CSV |
| `w` / `d` | Drive forward / back 5 cm |
| `l` / `r` | Turn left / right 15° |
| `h` | Return to odometry origin |

### Claw and pivot

| Key | Action |
|:---:|---|
| `+` / `-` | Close / open claw |
| `t` | Close-open test |
| `x` | Release stepper coils (claw position becomes unknown) |
| `s` | Servo sweep |
| `[` / `n` / `]` | Servo 0° / 90° / 180° |
| `g###` | Exact servo angle, e.g. `g135` |

### Earlier milestones

| Key | Action |
|:---:|---|
| `a` / `m` | Milestone 3 approach only / full single-cube mission |
| `B` | Milestone 2 three-tag mission |
| `k` then `1` `2` `3` | Drive to one Milestone 2 tag |
| `c` / `i` | Cube tracking diagnostics / switch camera to Object Tracking |

---

## ⚙️ Key Configuration (`config.h`, Section 6)

| Constant | Value | Meaning |
|---|:---:|---|
| `AUTO_RUN_M4` | `false` | Run the mission once at power-on |
| `EXPECTED_BLOCKS` | `0` | 0 = unknown, otherwise 2 to 4 |
| `START_X_CM`, `START_Y_CM` | 19.4, 19.4 | Axle position at the starting corner |
| `M4_TAG_RANGE_SCALE` | 1383.3 | Calibrated camera constant K |
| `CAMERA_RELIABLE_RANGE_CM` | 55 | Observed recognition limit |
| `SCAN_ANGLE_DEG` | 15 | Turn between camera reads |
| `ALIGN_TOL_DEG` | 5 | Tag counts as centered |
| `SONAR_HANDOFF_CM` | 40 | Sonar trusted for staging below this range |
| `USE_RETURN_ZONE` | `true` | Extra labor on; `false` = nearest-edge removal |
| `RETURN_MIN/MAX_X_CM` | 50 / 100 | Return zone X extent |
| `RETURN_MIN/MAX_Y_CM` | −25 / 0 | Return zone Y extent |
| `CARRY_STEP_CM` | 12 | Re-check camera and sonar this often while carrying |
| `CARRY_HALF_WIDTH_CM` | 15 | Half-width of the swept corridor while carrying |

---

## 🧪 Test Procedure

Each layer can be checked on its own before running the full mission:

| # | Test | Commands | Pass criterion |
|:---:|---|---|---|
| 1 | Encoders count in both directions | `J`, `E` | Both wheels report positive ticks forward |
| 2 | Straight drive and turn accuracy | `w`, `l`, `p` | Pose matches tape measure / protractor |
| 3 | Camera calibration | `D` at 30, 50, 55 cm | Range within ~2 cm of tape measure |
| 4 | Center reach | `C` from start | Robot stops on the (75, 75) mark |
| 5 | Single block detection | one block, `L`, `P` | Block listed as `INSIDE` near its true position |
| 6 | Pickup | `T` | Claw closes on the block and lifts it |
| 7 | Double flip | `T` | Block ends upside down in the return zone |
| 8 | Full mission | 2 to 4 blocks, `M` | All blocks inverted outside, robot back at start facing +X |

---

## 🧱 Development Challenges and Lessons Learned

Milestone 4 combined the navigation, feedback control, dead reckoning, and mechanical manipulation developed throughout the previous three milestones. Although these systems worked independently, integrating them into a fully autonomous robot introduced several challenges.

### Search and Navigation

Our initial approach used an S-pattern to search the playpen: a 3 × 3 grid of scan stations, with a full 360° sweep at each one, recording the locations of detected AprilTags. However, the robot often continued its predetermined search pattern rather than immediately approaching a recognized block. We experimented with continuous camera monitoring during movement, but this introduced additional complexity and inconsistent driving behavior.

We eventually simplified the search strategy to check for blocks at the starting position before moving toward the center of the playpen. The robot now stops searching when an eligible block is detected and attempts to collect it immediately.

### Motor Control and Encoders

During integration, we encountered inconsistent forward movement and instances where the encoders were not registering progress. Rather than redesigning the entire motor-control system, we restored the PID and encoder-based driving functions that worked in previous milestones. Camera measurements were separated from the wheel-control loop, and additional diagnostic commands (`E` and `J`) were introduced to help isolate motor and encoder problems.

### Camera Calibration and Sensor Integration

The original camera calibration from Milestone 2 was not suitable for the smaller AprilTags used in Milestone 4. Because the camera now decides whether a block is inside the pen, a 30% range error made real blocks look like they were outside the boundary, and the robot would scan past them. We recalibrated the HuskyLens using physical distance measurements (see [Calibration](#-calibration)), arriving at an average constant of 1383.3. Testing also revealed a practical tag recognition limit of approximately 55 cm.

Our final approach combines camera-based identification, distance and heading estimation with ultrasonic measurements for more accurate positioning near the block. Early versions required the sonar to confirm every block, but a 7.6 cm cube is a weak ultrasonic target at longer ranges, so missing echoes stopped the mission. The sonar is now used only when it agrees with the camera, and the camera serves as the fallback.

### Mechanical Manipulation

The claw and lifting mechanism developed in Milestone 3 were retained to minimize mechanical redesign. Through testing, we adjusted the stepper motor travel to 4000 steps and reduced the gripping distance to 18 cm.

To achieve the required 180° inversion, the robot performs two consecutive pickup, lift, forward movement, and release cycles. This approach utilizes gravity and our existing mechanism rather than introducing another actuator.

### Extra Labor: Better Block Organization (+0.2)

For the additional challenge, we implemented a designated return area measuring 50 × 25 cm. The program assigns available placement locations, remembers previously removed blocks, and checks estimated travel paths for obstructions. The original nearest-boundary removal strategy remains available through a configuration setting.

### What we removed, and why

| Removed or replaced | Problem it caused | Replacement |
|---|---|---|
| 3 × 3 scan grid with 360° sweeps | Long search, ignored visible blocks | Corner scan + center scan, stop at first block |
| Camera polling while driving | Jerky PID control, inconsistent moves | Stop, settle 250 ms, read, then move |
| Sonar required to confirm every block | Missing echoes aborted the mission | Camera confirms; sonar refines only when it agrees |
| ±2° to ±3° aiming tolerance | Tiny turns overshot and oscillated | ±5°, with leftover error absorbed by the side shift |
| 8-heading staging search around each block | Complex, slow, hard to debug | Approach straight from the current view |
| Camera range scale 1800 (estimate) | Ranges 30% too long | Measured 1383.3 |
| Assumed start at (30, 30) | Stopped 15 cm short of center | Corrected to (19.4, 19.4) |
| Standalone test sketches in the same folder | Duplicate `setup()` / `loop()` broke compilation | Tests merged into the serial menu |

### Lessons Learned

The largest lesson from this milestone was that increasing software complexity does not necessarily improve robot performance. Several of our most useful improvements came from simplifying the decision-making process, recalibrating sensors, and reusing previously tested functions.

This project demonstrated the importance of iterative testing, modular programming, sensor integration, and understanding the physical limitations of a mechatronic system. Although simulation helped evaluate our decision-making and navigation algorithms, physical testing remains necessary to verify complete search coverage, collision avoidance, block inversion, and placement accuracy.

---

## ⚠️ Known Limitations

- **Search coverage.** With a 55 cm recognition range, the corner and center scans do not cover the three far corners of the pen (see the field diagram). A block placed there may not be seen.
- **Inversion is not sensed.** Every face of a cube has the same tag, so the code counts completed two-tip sequences rather than confirming which face is up.
- **Dead reckoning drifts** with wheel slip, so drop positions and the return home are estimates.
- **Claw and pivot positions are commanded, not measured.**
- **Fail-safe stops.** Any failed step stops the robot with the grip held, so the cube must be supported before recovery.

---

## 🔗 References

- [Course starter code and dead reckoning notes](https://github.com/dashdotrobot/tme441-milestone-4)
- [Team 9 Milestone 3](https://github.com/alexbrown989/tme441-milestone-3)
- [Team 9 Milestone 2](https://github.com/Kayakgirl365/team9-milestone-2)
- [HuskyLens wiki (DFRobot)](https://wiki.dfrobot.com/sen0305/docs/22634)
