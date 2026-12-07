<div align="center">

# 🤖 TME 441 Milestone 3
### AC-Team 9 · Ultrasonic Cube Approach, Grip, Lift & Flip

![Board](https://img.shields.io/badge/Board-Arduino%20Mega%202560-00979D?logo=arduino&logoColor=white)
![Sensor](https://img.shields.io/badge/Approach-HC--SR04%20%2B%20Encoders-orange)
![Camera](https://img.shields.io/badge/HuskyLens-Diagnostics%20%2B%20M2%20Tags-lightgrey)
![Baud](https://img.shields.io/badge/Serial-115200%20baud-blue)

</div>

---

## 📌 Overview

The robot drives up to a 3-inch cube, grabs it, lifts it, carries it, and drops it so it lands on a new face.

- 📏 **Approach:** an HC-SR04 ultrasonic sensor measures range while the robot is stopped. Encoder-driven moves close the distance in bounded steps. No camera calibration is needed for M3.
- 🦾 **Grip:** a geared stepper (via ULN2003) closes the claw and holds it with coil torque.
- 🪢 **Lift:** a servo pulls a string around a pivot to raise the claw.
- 🚚 **Carry:** the robot drives 15 cm back, then 15 cm forward, with the cube lifted.
- 🔄 **Flip:** the claw opens at the lift angle and gravity tips the cube onto a new face.
- 🏷️ **M2 / M4:** Team 9's AprilTag navigation from Milestone 2 is kept and runs only on explicit tag commands.

> [!IMPORTANT]
> The code reports **command completion only**. Grip, lift height, flip result, and cube damage must be checked by eye. There is no position sensor on the claw or pivot.

### Mission Flow (`m`)

```mermaid
flowchart TD
    A[Lower pivot · open claw] --> B[Sonar approach to<br/>30 cm staging gap]
    B --> C[Side shift to line up claw<br/>turn 90° · drive · turn back]
    C --> D[Encoder-only final drive<br/>to 20 cm grip depth]
    D --> E[🦾 Close claw]
    E --> F[🪢 Servo lift]
    F --> G[🚚 Back 15 cm · forward 15 cm]
    G --> H[🔄 Open claw at lift angle<br/>gravity flip]
    H --> I[Retreat · undo side shift · lower pivot]
    I --> J[✅ Print sonar + pose]
    B -. bad echo / no progress / travel limit .-> X[⛔ Stop]
    C -. drive failure .-> X
    G -. drive failure .-> Y[⛔ Stop, grip stays powered]
```

---

## 🧰 Hardware

| | Part | Role |
|:---:|---|---|
| <img src="imgs/hc_sr04_ultrasonic_128w.png" width="80"> | **HC-SR04** ultrasonic | Range to cube face during approach |
| <img src="imgs/stepper_motor_128w.png" width="80"> | **Geared stepper** (2048 steps/rev) | Opens / closes the claw |
| <img src="imgs/uln2003_driver_board_128w.png" width="80"> | **ULN2003** driver board | Drives the stepper coils |
| <img src="imgs/micro_servo_128w.png" width="80"> | **Micro servo** | Pulls the lift string around the pivot |
| <img src="imgs/to220_regulator_128w.png" width="80"> | **TO-220 regulator** | Actuator power |

Also uses the M2 chassis: two encoder DC drive motors and a HuskyLens on Serial3.

---

## 🔌 Wiring (Mega 2560)

### New for M3

| Device | Mega Pin |
|---|---|
| ULN2003 IN1 / IN2 / IN3 / IN4 | `A0` / `A1` / `A2` / `A3` |
| Servo signal | `A8` |
| HC-SR04 TRIG / ECHO | `D22` / `D23` |

> [!NOTE]
> Wire IN1 to IN4 to `A0` to `A3` in order. The code builds the stepper as `Stepper(2048, IN1, IN3, IN2, IN4)` because the Arduino `Stepper` library needs that coil sequence.

### Kept from M2

| Device | Pins |
|---|---|
| Right motor | DIR `D8` / `D7`, PWM `D9` |
| Left motor | DIR `D11` / `D12`, PWM `D10` |
| Right encoder | `D18` / `D2` |
| Left encoder | `D3` / `D19` |
| HuskyLens (Serial3, 9600) | Camera TX → `D15` (RX3), Camera RX → `D14` (TX3) |

> [!WARNING]
> The physical power cutoff is the only emergency stop. Support the cube before cutting power or sending `x`, since releasing the coils drops the grip.

---

## 📁 Code Layout

```
tme441-milestone-3/
├── tme441-milestone-3.ino   # setup(), serial menu, command dispatch
├── config.h                 # every tunable value: pins, claw, servo, sonar, drive
├── mission.ino              # M3: sonar approach, side shift, full cube mission
├── manipulation.ino         # servo moves, stepper claw open/close, coil release
├── sensors.ino              # HC-SR04 reading, HuskyLens init, cube diagnostics
├── driving.ino              # encoder drive / turn with accel + decel profile
├── odometry.ino             # dead reckoning, return home
├── motor_control.h          # Dr. Ford's motor driver + wheel PID (M2)
├── camera.ino               # M2 AprilTag range + heading
├── navigation.ino           # M2 tag search, align, live approach, test drives
├── verification.ino         # M2 tag measurement CSV output
├── claw_test.ino            # standalone actuator test (see warning)
├── team_9_test.ino          # standalone actuator test (see warning)
└── imgs/                    # part photos for this README
```

> [!CAUTION]
> **`claw_test.ino` and `team_9_test.ino` will break the main build.** Arduino IDE merges every `.ino` in the folder into one sketch, and both files have their own `setup()` and `loop()` (plus duplicate `STEPPER_RPM`, `moveServo` and `releaseStepper`). Move each into its own folder with a matching name, for example `claw_test/claw_test.ino`, before compiling the main sketch.

---

## 🚀 Getting Started

1. Clone the repo so the folder is named `tme441-milestone-3` (Arduino IDE needs the folder name to match the `.ino`).
2. Move the two standalone test sketches out of the folder (see above).
3. Open `tme441-milestone-3.ino` in Arduino IDE and select **Arduino Mega or Mega 2560**.
4. Install libraries: `Encoder`, `Servo`, `Stepper`, `HUSKYLENS`.
5. Upload, open Serial Monitor at **115200 baud**, and send `?` for the menu.

> [!NOTE]
> Nothing moves at boot. The stepper coils start released and the servo only attaches on its first command.

---

## ⌨️ Serial Commands

One command at a time. Every command blocks until done, and extra queued characters are thrown away.

### 🦾 Claw (stepper)

| Key | Action |
|:---:|---|
| `t` | Close / open test (opens first if needed) |
| `+` | Close claw |
| `-` | Open claw |
| `x` | Release coils. Claw position becomes unknown; reset with the claw in its start position |

### 🪢 Pivot (servo)

| Key | Action |
|:---:|---|
| `s` | Sweep `SERVO_DOWN` → `SERVO_LIFT` → `SERVO_DOWN` |
| `[` / `n` / `]` | 0° / 90° / 180° |
| `g###` | Exact angle, e.g. `g135` (0 to 180) |

### 📏 Sensing

| Key | Action |
|:---:|---|
| `u` | Ultrasonic range (no motion) |
| `c` | Cube pixels + rough depth / lateral offset (camera diagnostics only) |
| `i` | HuskyLens to Object Tracking (reconnect) |
| `k` | HuskyLens to Tag Recognition |
| `v` | Tag verification CSV for `VERIFY_TAG_ID` |

### 🚗 Drive & Mission

| Key | Action |
|:---:|---|
| `w` / `d` | Drive forward / back `DRIVE_TEST_CM` (5 cm) |
| `l` / `r` | Turn left / right `TURN_TEST_DEG` (15°) |
| `p` | Print odometry pose |
| `a` | **Approach only** (lower, open, position claw) |
| `m` | **Full M3 cube mission** |

### 🏷️ Legacy M2 / M4 (needs `ENABLE_LEGACY_MOTION`)

| Key | Action |
|:---:|---|
| `1` `2` `3` | Search, align and drive to that AprilTag (send `k` first) |
| `M` | Old three-tag M2 run with return home |
| `h` | Return to odometry origin |

---

## 🧠 How the Approach Works

**Sonar reading (`readSonarCm`)**
- Takes 3 pings and returns the median, only while the wheels are stopped.
- Rejects the reading (returns `-1`) on no echo, anything outside 2 to 100 cm, or more than 3 cm spread between pings.
- Adds `SONAR_OFFSET_CM` as a ruler correction.

**Reaching a gap (`reachSonarGap`)**
- Measure → drive the error → measure again, up to 12 tries.
- Each move is capped at `MAX_APPROACH_STEP_CM` (25 cm), total travel at `MAX_APPROACH_TRAVEL_CM` (85 cm).
- Stops and fails if the error doesn't shrink after a move, so a missed target can't count as success.
- Backs up if the cube starts too close, only when `ALLOW_INITIAL_RETREAT` is true.

**Lining up the claw (`approachCube`)**
1. Lower the pivot and open the claw **before** the wheels move.
2. Drive to `STAGING_DEPTH_CM` (30 cm) so there's room to turn.
3. Shift sideways by `-CLAW_LEFT_OFFSET_CM` using turn 90° → drive → turn back. The claw sits 5.5 cm left of the sonar, so the robot shifts right.
4. The sonar now points beside the cube, so the last `depth - GRIP_DEPTH_CM` is driven on encoders only.

If `CLAW_LEFT_OFFSET_CM` is about zero, steps 2 and 3 are skipped and the sonar drives straight to grip depth.

**Drive control (`driving.ino`, `motor_control.h`)**
- Wheel PID at 20 ms, Kp 0.1, Ki 0.001, bounded integral.
- Speed 180 to 1100 ticks/s, ramps up 30 ticks per update, ramps down over the last 1500 ticks.
- Fails on a 3 s encoder stall, a 60 s timeout, or any request over 300 cm.

---

## ⚙️ Configuration (`config.h`)

### Change these first

| Constant | Default | Meaning |
|---|:---:|---|
| `CLOSE_STEPS` | `-2048` | Steps to close the claw. Negative closes on this robot; opening uses the reverse |
| `CLAW_STARTS_OPEN` | `true` | Must match the real claw at power-on |
| `STEPPER_RPM` | `15` | Claw speed. Lower it if the stepper stalls |
| `SERVO_LIFT` | `180` | Lift and gravity-release angle |
| `SERVO_DOWN` | `0` | Lowered pivot angle |
| `SERVO_SETTLE_MS` | `1000` | Wait after a servo move (not servo speed) |
| `CARRY_DISTANCE_CM` | `15` | Back and forward carry distance |

### Approach

| Constant | Default | Meaning |
|---|:---:|---|
| `GRIP_DEPTH_CM` | `20` | Sonar face to cube face at grip |
| `STAGING_DEPTH_CM` | `30` | Clearance gap for the side-shift turns |
| `CLAW_LEFT_OFFSET_CM` | `5.5` | Claw centerline left of sonar (+ = left) |
| `SONAR_OFFSET_CM` | `0` | Ruler minus reported distance |
| `STAGING_TOL_CM` | `1` | Gap tolerance |
| `MAX_APPROACH_STEP_CM` | `25` | Max single move before re-measuring |
| `MAX_APPROACH_TRAVEL_CM` | `85` | Max total approach travel |
| `ALLOW_INITIAL_RETREAT` | `true` | Allow backing up for near starts. Needs a clear rear |
| `DRIVE_SPEED_TICKS` | `1100` | Max wheel speed (ticks/s), same as M2 |

### Measured M2 calibration (leave alone)

`WHEEL_DIAMETER_CM` 8.0 · `TRACK_WIDTH_CM` 17.85 · `ENCODER_TICKS_PER_WHEEL_REV` 1632.67 · `CAMERA_CENTER_X` 165.5 · `CAMERA_FOCAL_PIXELS` 300.4 · `RANGE_SCALE` 3360 (AprilTags only, not the cube)

---

## 🛠️ Bring-Up Sequence

<details open>
<summary><b>1. Claw</b> · <code>t</code> <code>+</code> <code>-</code></summary>

- Set the claw to match `CLAW_STARTS_OPEN` before powering on.
- Run `t` with no cube. Confirm `CLOSE_STEPS` actually closes it and that 2048 steps is the right travel. Flip the sign or shrink the number if not.
- After `x`, the code refuses claw moves until you reset with the claw back in its start position.
</details>

<details>
<summary><b>2. Pivot</b> · <code>s</code> <code>g###</code></summary>

- Use `g` in small changes to find the real lowered and lifted angles. Update `SERVO_DOWN` and `SERVO_LIFT`.
- Make sure the string doesn't bind and the lift clears the floor.
</details>

<details>
<summary><b>3. Drive</b> · <code>w</code> <code>d</code> <code>l</code> <code>r</code> <code>p</code></summary>

- Wheels off the ground first, then on the floor with a clear path.
- Confirm forward is forward, left is left, and `p` tracks the motion.
</details>

<details>
<summary><b>4. Sonar</b> · <code>u</code></summary>

- Put the cube at known ruler distances and compare. Set `SONAR_OFFSET_CM` to ruler minus reading.
- Check readings stay valid across the whole start range and that a missing cube gives "Sonar invalid".
</details>

<details>
<summary><b>5. Grip geometry</b></summary>

- With the claw open around the cube, measure sonar face to cube face. Set `GRIP_DEPTH_CM`.
- Measure the sideways offset from sonar to claw center. Set `CLAW_LEFT_OFFSET_CM`.
</details>

<details>
<summary><b>6. Approach only</b> · <code>a</code></summary>

- Run from several start distances. Check the claw ends up centered on the cube without touching it.
- Make sure the rear is clear if the cube starts closer than 30 cm.
</details>

<details>
<summary><b>7. Full mission</b> · <code>m</code></summary>

- Start with the claw in its configured position, cube straight in front of the sonar, and a clear floor front and back.
- Watch the grip, lift, carry, and flip. Check that releasing at `SERVO_LIFT` actually tips the cube.
- Inspect the cube for damage after each run.
</details>

---

## ⚠️ Known Limitations

- The sonar gives range only. The cube must start roughly straight ahead; there is no sideways search.
- After the side shift, the last stretch is driven on encoders with no sensor check.
- Claw and pivot positions are **commanded, not sensed**. Missed stepper steps go undetected.
- No obstacle avoidance. Front and rear paths must be clear.
- If a carry move fails, the claw stays closed and powered. Support the cube before recovering.
- Cube camera depth (`CUBE_RANGE_SCALE`) is approximate and not used by the mission.

---

## 🔗 References

- [Prior Team 9 code (Milestone 2)](https://github.com/Kayakgirl365/team9-milestone-2)
- [Instructor starter repo](https://github.com/dashdotrobot/tme441-milestone-3)
- [HuskyLens wiki](https://wiki.dfrobot.com/sen0305/docs/22634)
