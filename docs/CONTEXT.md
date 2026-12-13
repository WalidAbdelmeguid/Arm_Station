# Hardware and firmware

This guide records the wiring, measured limits, firmware protocol, calibration
status, and procedures for the assembled arm. See the [project history](HISTORY.md)
for test results, the [drawing guide](DRAWING.md) for DH and shape planning,
and the [station guide](STATION.md) for the digital twin.

Goal: a pen glued to the gripper draws **shapes** (lines, squares, circles, polygons) on paper (target A4; currently a notebook about 30% smaller).

Last updated 2026-12-03.

## Current status (end of this stage)

| Area | State |
|---|---|
| Firmware `firmware/arm_draw/arm_draw.ino` | The sketch was uploaded and passed 34 no-motion checks in the earlier hardware session. |
| Channels, directions, limits | All six joints identified and tested (see [Joints](#joints)). |
| Pen | Glued to the gripper. **The gripper servo stays off.** |
| Touch / pen-down | The supply voltage fell during a hard press. After the pen refit, the last confirmed free pose was near elbow 108° with shoulder 120° and tilt 48°. The exact contact angle is open. |
| Keyboard teach + replay (`teach.py`) | Works on the arm: 9 trajectories played with every move accepted. 6 points saved in `data/trajectories/teach_points.json`. |
| Inverse-kinematics drawing (`draw.py`) | Plans individual shapes or several shapes in one dry run. A prior modeled lift pressed the real pen harder, so contact and vertical calibration still need work. |
| Arm Station | The digital twin, A4 overlay, and waypoints have browser test coverage. USB protocol tests use simulated serial replies. |
| Power | In the logged USB-powered setup, motion dipped the supply to about 4.4 V. |

## Hardware

| Part | Details |
|---|---|
| Arm | Lampatronics "Robotic Arm 5 DOF (Full Kit With Motor)", SKU 39704, 3D printed, based on the HowToMechatronics "DIY Arduino Robot Arm" design. 6 servos = 5 joints + gripper |
| Big servos | 3x MG995: base, shoulder, elbow |
| Small servos | 3x MG90S: wrist twist, wrist tilt, gripper |
| Controller | Arduino Mega 2560, USB on **COM5** |
| Servo driver | PCA9685 16-channel PWM board, I2C address **0x40**. SDA -> Mega pin 20, SCL -> pin 21, VCC -> Mega 5V, GND -> Mega GND |
| Servo power | From the Mega 5V / USB (see [Power](#power)) |
| Arduino tooling | Arduino IDE at `C:\Program Files\Arduino IDE`. Its command-line tool does compile/upload: `C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe`, board `arduino:avr:mega`, core arduino:avr 1.8.7 |
| Arduino libraries | Adafruit PWM Servo Driver Library 3.0.3 (+ Adafruit BusIO 1.17.4) |
| Python | `venv\` (Python 3.12.4), `pyserial 3.5` (`requirements.txt`) |

## Joints

Index = position in the `A` command, `J i`, `E i`. Channel = PCA9685 output, verified one channel at a time.

| i | Joint | Ch | Servo | Pulse for 0..180 deg | HOME | Min | Max | Larger angle means |
|---|---|---|---|---|---|---|---|---|
| 0 | base | 1 | MG995 | 500..2500 us | 90 | 55 | 135 | arm turns **left** (seen from behind the arm) |
| 1 | shoulder | 4 | MG995 | 500..2500 us | 135 | 120 | 150 | lower segment tilts **back** (toward vertical; pen comes toward the base) |
| 2 | elbow | 6 | MG995 | 500..2500 us | 90 | 60 | 140 | forearm goes **down** |
| 3 | wrist twist | 8 | MG90S | 500..2400 us | 90 | 45 | 135 | gripper rotates (direction not needed so far) |
| 4 | wrist tilt | 10 | MG90S | 500..2400 us | 90 | 30 | 135 | pen tip goes **up** |
| 5 | gripper | 12 | MG90S | 500..2400 us | 90 | 60 | 120 | **pen glued: never switch this servo on** |

Reference angles:
- base 90 = straight ahead.
- shoulder ~150 = lower segment vertical; 135 = about 15 deg forward (from a side photo, +-5 deg).
- elbow 90 = forearm level when the shoulder is at 135; ~15 = forearm straight in line with the lower segment (fully straight arm: wire danger).
- tilt 90 = gripper in line with the forearm.
- HOME (the `E` start pose) = lower segment ~15 deg forward, forearm level, gripper straight. The arm holds this pose by itself.

Notes:
- Pulse ranges are datasheet-typical, not measured per servo. A 55 deg shoulder command gave roughly 45-60 deg of real motion, so the scale is about right.
- **Servos give no position feedback.** The board only knows the angle it last commanded. A pose set by hand can't be read.
- The channels the user first listed (1, 4, 6, 7, 9, 11) were right for the big servos but **wrong for the small ones** (they are on 8, 10, 12).

## Limits and why

The table records the earlier tested bounds and physical issues. The
updated firmware accepts 0°–180° servo commands. Confirm mechanical
clearance and cable slack before commanding positions beyond the tested
range.

| Limit | Value | Reason |
|---|---|---|
| base right | 55 | at 45 the wires went tight |
| base left | 135 | tested, wires loose |
| shoulder forward | 120 | at ~110 a servo plug was pulled out and the arm fell limp (short wires) |
| shoulder back | 150 | vertical; going further leans the arm backwards |
| elbow up | 60 | below this the arm heads to fully straight and vertical (~15), which the wires can't take |
| elbow down | 140 | not tested further |
| tilt | 30 - 135 | lowered to 30 so the pen can point down at the paper |
| twist | 45 - 135 | not tested further |
| gripper | off | pen glued |

**Weight.** The firmware refuses any pose, or any point on the way to it, that puts more gravity torque on the shoulder, elbow or wrist tilt than it held in tests without strain:

| Servo | Tested OK (model, g*cm) | Limit (`TAU_MAX`) |
|---|---|---|
| shoulder | 2666 (shoulder 110, forearm level) | 2800 |
| elbow | 1410 (forearm level) | 1500 |
| wrist tilt | 300 (gripper level) | 320 |

The real breaking point was never reached. Loads at known poses: HOME = 70 / 94 / 94 %, drawing pose 90 / 120 / 108 / 90 / 48 = 75 / 67 / 24 %. The original designer added a **rubber band at the shoulder** to help that servo; worth copying.

## Geometry and models

### Dimensions (`config/arm_geometry.json`)

| What | Value | Source |
|---|---|---|
| table -> shoulder pivot (h0) | 13 cm | **estimate** (photo, PCA9685 board as scale, +-15%) |
| base axis -> shoulder pivot, horizontal (d0) | 0 cm | assumed |
| shoulder pivot -> elbow pivot (L1) | **13 cm** | measured ("shoulder") |
| elbow pivot -> wrist-tilt pivot (L2) | **12.5 cm** | measured ("elbow" 9 + "wrist" 3.5) |
| wrist-tilt pivot to marker grip | **10.5 cm** | retained estimate for the grip's reach |
| marker grip to tip | **8 cm** | fixed row 6, signed −8 cm on the grip frame's Z axis |
| shoulder vertical | servo 150 | photo |
| forearm in line with lower segment | elbow servo 15 | from the photo pose |
| gripper in line with forearm | tilt servo 90 | photo |

The baseline uses the available ruler measurements and photo estimates. Measure
pivot-axis distances directly when refining the table.

### Standard DH table for drawing

The [drawing guide](DRAWING.md#dh-table-and-pivot-measurements) lists the five
rows in `config/arm_geometry.json`, where to measure each value, and the
servo reference angles. The firmware torque guard uses the load model below.

### Angle conventions (same in firmware and `kinematics.py`)

Link angles from vertical-up, positive = leaning forward:
- `a1 = 150 - shoulder` (lower segment)
- `a2 = a1 + (elbow - 15)` (forearm)
- `a3 = a2 + (90 - tilt)` (pen; 180 = pointing straight down)

So the pen angle is the sum of the three joints: **to keep the pen angle, tilt changes by (elbow change - shoulder change)**. `teach.py`'s pen-lock and the touch tools use this.

### Firmware weight model

Same angles, masses estimated (upper arm 100 g at 6 cm, forearm 60 g at 6 cm, wrist + gripper + pen 60 g at 5 cm), L1 13, L2 12.5. `T` prints the load for any pose without moving.

### Kinematics model (`kinematics.py`)

The origin is on the paper under the base axis. X points straight ahead, Y
points left, and Z points up, in cm. Forward kinematics multiplies the five DH
transforms and the fixed pen transform in NumPy. The inverse solver uses the
same DH distances to solve for the joints with wrist twist fixed. It rejects
points outside the workspace or joint limits.

The old inline-tool model placed its tip 0.43 cm below ground and 20.81 cm
forward at `90 / 120 / 113.5 / 53.5`. The perpendicular marker now places
the tip 4.26 cm above ground at that pose. The earlier physical tests found
the following discrepancies with the inline-tool model.
- a model "lift the pen 1 cm" move made the pen **press harder**, so something is still off for vertical motion (a sign, or the shoulder/elbow reference angles);
- a 25 deg base sweep drew a line the user measured at 3-4 cm, while 20.8 cm out predicts ~9 cm.

**Treat the model as not calibrated.** `draw.py` has not drawn on paper yet.

## Firmware (`firmware/arm_draw/arm_draw.ino`)

The firmware opens serial at 115200 baud and prints `READY` after startup.
Send one newline-terminated command at a time. Replies include `OK`, `ERR`,
`POS`, `LOAD`, and `VCC` depending on the command. Send `!` as a raw byte for
software stop. It returns `STOPPED` while idle or `ERR stopped` when
interrupting a move. All servos start released after power-up or reset.

| Command | Does |
|---|---|
| `E` | switch on all joints at HOME, one at a time (checks HOME against the weight limit). **Don't use with the pen glued: it also switches the gripper on.** |
| `E i [deg]` | switch on only joint i, at HOME or at `deg` (range-checked). Use this with the pen glued (joints 0-4) |
| `D` / `D i` | check individual-release support or release only joint i, retaining its last commanded angle |
| `A b s e tw ti g` | move all 6 joints (degrees). Joints that are off must be given their current angle |
| `J i deg` | move one joint (must be on) |
| `V dps` | peak speed of the joint that moves furthest, 1..120 (default 30) |
| `M 0` / `M 1` | easing off / on. `M 1` (default): slow start and stop. `M 0`: constant speed, for streams of small moves (trajectories) |
| `P` | `POS b s e tw ti g EN 111110 GUARD 1` (angles, which joints are on, weight guard) |
| `T [6 angles]` | estimated gravity load of the current or given pose (% of limit and g*cm) |
| `B` | `VCC <mV now> MIN <lowest since last B>`: the Mega's 5V, read with its internal 1.1 V reference (+-10% absolute, drops reliable) |
| `G 0` / `G 1` | weight guard off / on (off only for calibration with the arm supported; resets to on) |
| `R ch us` | raw pulse on any channel 0..15 (500..2500 us, 0 = off). Wiring checks only; bypasses limits |
| `X` | release all servos |
| `!` | Software stop. Releases every channel when received, including during a move. |

Errors: `ERR args`, `ERR number`, `ERR range <joint> <min>..<max>`, `ERR load <joint> <%>`, `ERR load home <joint>`, `ERR not_enabled [joint]`, `ERR too_long`, `ERR unknown`, `ERR stopped`.

Motion: all joints start and finish together (straight line in joint space, **not** in space). Moves block: the reply comes when the move is done. With easing a move takes about 1.57 x distance / V.

At start-up the sketch turns every PCA9685 channel off **before** initialising it (the chip keeps its outputs across an Arduino reset).

Install the **Adafruit PWM Servo Driver Library** using Arduino Library
Manager. The Mega board uses `arduino:avr:mega`. Close the station's hardware
connection, TCP bridge, and Serial Monitor before uploading. Support the arm
because the upload resets the board and releases the servos. Replace COM5
with the arm's current port if it differs.

```powershell
& "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile --fqbn arduino:avr:mega -u -p COM5 .\firmware\arm_draw
.\venv\Scripts\python.exe -m tools.diagnostics.selftest_nomotion COM5
```

## Power

Measured with `B`:

| Situation | Mega 5V |
|---|---|
| all servos off | 4.96-4.98 V |
| holding the start pose | 4.77-4.83 V |
| switch-on jumps from a far-away pose | down to 4.0 V |
| switch-on with the arm placed near HOME by hand | 4.69 V |
| moves at V 20 without / with easing | 4.40 V / 4.50 V |
| pen pressing hard into the paper | 4.2-4.3 V steady |

These are historical readings from the USB-powered setup. The `B` command
measures the Mega's 5 V rail. It can show relative sag when the servos share
that rail. With separate servo power, use a measurement on the servo rail for
that purpose. Keep logic VCC and servo V+ distinct when changing the wiring,
and keep grounds shared.

## Start-up and shut-down (pen glued)

1. Support the arm before connecting USB serial or uploading. The Mega can
   reset and release all servo channels when the serial port opens.
2. Choose one serial owner. In [Arm Station](STATION.md#arduino-connection-and-safety),
   select **Arduino Mega**, its port, and baud 115200. For the terminal, start
   `.\venv\Scripts\python.exe -m robotics_arm.control.bridge COM5` and keep it
   open for later tools.
3. Place the supported arm near the stored angles before enabling. After a
   reset, home for joints 0–4 is `90 / 135 / 90 / 90 / 90`. A servo can jump
   to its stored angle when enabled.
4. Enable joints 0–4 using **Enable motion** in the station, `e` in
   `teach.py`, or indexed `E i` commands. Leave the glued gripper released.
5. Before shutdown, support the arm, request release, and check for it.
   Disconnect in the station or send `X` through the bridge. A USB disconnect
   can interrupt the stop command. Use a physical power cutoff if software
   cannot reach the arm.

## Tools

Run Python modules from the repository root using `python -m`.

| File | Use | Motion and gripper behavior |
|---|---|---|
| `teach.py` | keyboard steering, `p` registers points, `t` plays a trajectory ([guide](KEYBOARD_CONTROL.md)) | Enables joints 0–4. Compare loaded poses with the board's gripper angle before replay. |
| `draw.py` | shapes with inverse kinematics | `--dry` plans offline. Live drawing requires physical pen calibration. |
| `kinematics.py` + `config/arm_geometry.json` | arm model; run `python -m robotics_arm.planning.kinematics` for a self-check | Offline. |
| `robotics_arm/control/bridge.py` | keeps one serial connection open and relays commands over local TCP 8765 | Opening USB can reset and release the board. Motion depends on the relayed command. |
| `robotics_arm/cli/send.py` | send commands through the bridge (`"~1.5"` = pause) | depends on the command |
| `tools/calibration/pen_touch.py` | lower through elbow and wrist steps, then back off one step when the Mega supply dips | Requires a clear starting pose and USB-powered servo rail for the voltage heuristic to be relevant. |
| `tools/calibration/calib_radial.py` | sample contact at several shoulder angles and write `data/calibration/drawing_calib.json` | Moves several joints using the historical reference pose. |
| `tools/diagnostics/selftest_nomotion.py` | 34 firmware checks using read, refuse, and release commands | Resets the board and leaves channels released. |
| `tools/diagnostics/break_test.py` | step one joint while logging load and supply | Temporarily disables the gravity guard. |
| `tools/diagnostics/wiggle.sh` | wiggle raw channels | Raw pulses bypass joint and load limits. |
| `firmware/i2c_probe/` | read-only I2C scan and PCA9685 register dump | Uploading replaces `arm_draw` on the board. |
| `tools/diagnostics/serial_read.py` | print what the board sends for a set time | Opening USB can reset and release the board. |
| `arm_console.py` | simple interactive USB serial console | Motion depends on the command. Use indexed enable commands for joints 0–4. |
| `tools/diagnostics/first_motion.py`, `tools/diagnostics/power_test.py`, `tools/diagnostics/channel_id.py` | early hardware tests | Enable all six servos, including the gripper. Avoid these tests with the pen attached. |

Data files:
- `data/trajectories/teach_points.json`: points registered in `teach.py` (joint order base, shoulder, elbow, twist, tilt, gripper).
- `data/calibration/drawing_calib.json`: output of the **first** toward/away calibration run, **unreliable** (the pen was already pressing during that run; see HISTORY.md).

## Known problems and next steps

1. **Kinematics model for vertical moves** is wrong somewhere ("lift" pressed harder). Next: with the pen in the air, move shoulder, elbow and tilt one at a time by a few degrees and note whether the tip goes up/down/toward/away; compare with `kinematics.forward()`; fix the sign or reference angle; then re-check at two touch poses.
2. **Base radius mismatch** (model 20.8 cm vs 3-4 cm line for 25 deg). Measure the distance from the base centre to the pen tip at the drawing pose with a ruler.
3. **Pen-down height after the refit**: establish light contact from a known
   free pose and measure the result. The historical voltage test reached
   elbow 108° and tilt 48° at shoulder 120° without detecting contact. A
   voltage dip indicates load on the shared rail and can occur after contact.
4. **First real `draw.py` shape**: a 6 cm line across, then a rectangle, inside the user's area: at most 7.5 cm left/right and about 4 cm toward/away from the base, shapes placed toward the base (`--offset -1.5 0`) because the shoulder is at its forward limit.
5. Hardware (optional): rubber band at the shoulder, servo extension leads / glue on the plugs (wire length is the main limit), separate servo power supply.
