# Project history

The first 16 entries describe the hardware session on 2026-12-02. They retain
historical file names where relevant. The later entries describe the DH model,
repository layout, and station work. See [hardware and firmware](CONTEXT.md)
and [Arm Station](STATION.md) for current procedures.

## 1. Setup and first look

- **Found the Arduino tooling.** The Arduino IDE ships a command-line tool (`arduino-cli.exe`, version 1.4.1) inside `C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\`. All compiling, uploading and board listing was done with it.
- `arduino-cli board list` -> **Arduino Mega 2560 on COM5** (other COM ports were Bluetooth). Core `arduino:avr 1.8.7` was installed.
- **Arm specs** from the product page (needed a real browser; a plain fetch returned only the title): kit contents 3x MG995 + 3x MG90S, 3D printed parts, screws, link to the HowToMechatronics design. So the arm has **6 servos** (5 joints + gripper).
- **Installed**: Adafruit PWM Servo Driver Library 3.0.3 (+ BusIO 1.17.4) via `arduino-cli lib install`; `pyserial 3.5` into the existing `venv`.
- **The original sketch was broken**: a chat paste put the whole program in the file twice with Markdown ` ```cpp ` fences in the middle, so it couldn't compile. It also drove only 5 servos, snapped every servo to 90 deg at full speed on start-up, read bad numbers (`abc`) as 0 deg, silently clamped out-of-range angles, moved joints at independent speeds, and had an unbounded input buffer. The original is available via `git show 699b16c:backup/arm_draw_original.ino`.

## 2. Read-only probe of the PCA9685

- Wrote `tools/i2c_probe/i2c_probe.ino` (I2C scan + register dump, writes nothing) and `tools/serial_read.py`, uploaded the probe.
- Result: PCA9685 answers at **0x40**. MODE1 = 0x20 (awake, already configured), prescale 121 (~50 Hz), and **channel 0 still outputting a ~900 us pulse** from some earlier sketch. All other channels off.
- Lesson: **the PCA9685 keeps its outputs across an Arduino reset**, so the new sketch turns all channels off before initialising the chip.

## 3. New sketch

`arm_draw/arm_draw.ino` rewritten:
- 6 joints, servos **limp at start**, nothing moves until `E`.
- Commands `E`, `A` (6 angles, all joints start/finish together), `J`, `V`, `P`, `X`, and `!` (emergency stop, works mid-move).
- Strict input checking (`ERR number`, `ERR args`, `ERR range`, `ERR too_long`), out-of-range angles refused instead of silently clamped.
- Pulse widths computed directly from the chip's prescaler.

`tools/selftest_nomotion.py` checks the firmware without ever enabling a servo. First run: 17 of 18 passed (one test expectation was wrong, not the firmware), then all passed. `arm_console.py` written as a simple interactive console; `requirements.txt` added.

## 4. First motion and the "heavy arm"

- User gave the channels as 1, 4, 6, 7, 9, 11 (base -> gripper). Uploaded, ran `tools/first_motion.py` (enable, nudge each joint +-5 deg). The board accepted everything.
- User: the arm "stayed down" / other joints dropped, and switch-on was very fast.
- Found the servos are powered from the **Mega 5V / USB**. Explained the current limit; the user's view: it's the arm's **weight**, not voltage. Servos released.
- Tried a **soft start** (pulses on only some frames, increasing over 2 s) to slow the switch-on jump. **Didn't help** (these servos keep driving to the last command); removed later.

## 5. Weight model and supply measurements

- Added a **gravity-torque guard**: every pose and every point along a move is checked against a per-servo limit (`T` shows the load, `G 0/1` toggles the guard).
- Added **`B`**: reads the Mega's own 5V against the internal 1.1 V reference, tracking the minimum. No wiring needed. Idle reading 4.98 V.
- `tools/power_test.py` with the arm carrying its own weight: switch-on jumps dipped to **4.0 V**, holding still stayed at **4.91 V**. So holding wasn't straining; the drooping pose was what had been commanded (90 deg everywhere leans the arm far forward).

## 6. Finding the real channels

- Added `E i` (one joint at a time) and per-joint enable tracking; `tools/channel_id.py` logged supply dips per channel: channels 1/4/6 drew current, 7/9/11 didn't.
- One joint at a time with the user watching and answering by buttons: **channel 1 = base, 4 = shoulder, 6 = elbow; 7, 9, 11: nothing moved.**
- Added **`R ch us`** (raw pulse on any channel). Wiggled all other channels together: wrist twist and gripper moved, so the small servos were elsewhere. Narrowed with group rounds (`tools/wiggle.sh`); the group decoding gave a wrong answer (two motions looked alike to the observer), so each candidate was then checked alone, with "watch the jaw gap" for the gripper: **8 = wrist twist, 10 = wrist tilt, 12 = gripper.**
- Lesson: **ask about one joint at a time with simple yes/no questions**; the observer can't follow sequences.

## 7. Calibrating the shoulder with a photo

- Kept a single serial connection open (`tools/arm_bridge.py` + `tools/arm_send.py`) so commands no longer reset the board.
- Stepped the shoulder 110 -> 145 by eye: answers were inconsistent ("still forward" at every step). A holding-current scan 150 -> 100 was too noisy to decide.
- The user sent a **side photo** at shoulder 135 / elbow 90: lower segment ~15 deg forward, forearm level, gripper in line. From it: shoulder vertical ~150, forearm level at elbow 90, tilt straight at 90. Segment ratio 1 : 0.93.
- The old start pose (90 everywhere) had the shoulder ~60 deg forward: that explained the "heavy arm". **New HOME = shoulder 135**, which the arm holds by itself.

## 8. Strength test and the pulled plug

- `tools/break_test.py` leaned the shoulder 135 -> 110 in 5 deg steps: **no strain** at any step (supply 4.83-4.87 V).
- Repeated while the user watched: **it fell limp and didn't come back**, while drawing almost no current. A **servo plug had been pulled out** by the short wires. Shoulder limit set to 120; weight limits set just above the loads that had held.
- Lesson: **wire length, not strength, is the main limit.**

## 9. Smooth motion

- Combined-move demo (base left/right, forearm lift, wrist tilt, gripper): all accepted, but "jerky".
- Added a **cosine easing profile** (slow start and stop) to every move. User: smoother. Supply dip during moves improved from 4.40 V to 4.50 V.

## 10. Base range and first documentation

- Base: larger angle = **left**, 90 = straight ahead. 135 fine, **45 wires tight -> limit 55**.
- Wrote `CONTEXT.md`, the pen plan (glue the pen straight in line, fix the gripper and twist angles first, soft surface under the paper, touch detection for pen-down), and `.gitignore`.

## 11. Pen glued: first attempts on paper

- The pen was glued to the gripper. Added **`E i deg`** (switch on one joint at a chosen angle) and made `A` work with the gripper off, so the gripper never moves again.
- Wrist tilt: larger angle = **pen tip up**.
- Lowering toward the paper: at shoulder 120 / elbow 42 the pen was ~30 cm above the paper. Checked one joint alone: **elbow +10 moved the pen down**. The elbow direction recorded during channel identification had been **backwards** (elbow < 90 raises the forearm toward the fully straight arm). Corrected.
- At shoulder 120 / elbow 125 / tilt 50 the supply dropped to **4.2 V steady (3.5 V minimum)**: the pen pressing. Backed off to elbow 110 (4.95 V). The USB serial link dropped once (`WriteFile failed`); the board was re-detected on COM5 and the bridge restarted.

## 12. Touch detection and the first lines

- `tools/pen_touch.py`: lower the elbow 1 deg at a time with the tilt following (pen angle constant), read the holding minimum. Contact at **elbow 114 / tilt 54** (-320 mV); light contact saved as **90 / 120 / 113.5 / 90 / 53.5**.
- Enabling at stored angles after the user had moved the arm by hand made the wrist jump (pen swung horizontal). Lesson: **hand-placed poses can't be read; enable at the pose the arm is actually in.**
- Base-sweep lines (everything else fixed):
  - 90 -> 100 -> 80 at V 5: straight but ran off the notebook, too fast.
  - +-2.5 deg at V 2: solid but under 1 cm (gear play swallows small moves).
  - **+-12.5 deg at V 3: solid, straight, about 3-4 cm.**
- User's drawing area from the drawing pose: at most **7.5 cm left/right, about 4 cm toward/away** from the base.

## 13. Toward/away calibration attempts

- `tools/calib_radial.py`, attempt 1 (step-to-step dip): unreliable. The soft notebook let the press build up gradually, so the supply sat at 4.1-4.3 V the whole time. Saved `drawing_calib.json` anyway (**don't use it**). It did draw a line toward the base.
- Attempt 2 (free baseline, 0.5 deg steps, contact = 150 mV below baseline): shoulder 132 -> contact at elbow 120.5; shoulder 129 -> no contact up to 130.5, because **the pen was coming loose**. Stopped; the user refitted the pen.
- User's point: lowering must move the wrist with the elbow, and drawing needs **several joints moving at once**.

## 14. Kinematics, drawing code and dimensions

- Wrote `kinematics.py` (forward + inverse kinematics, planar 2-link + base, fixed pen angle), `arm_geometry.json` and `draw.py` (line / rect / circle / polygon, 2 mm steps, plans everything before moving, `--dry`, `--center`, `--offset`). Dry runs: shapes plan inside the limits; unreachable shapes are refused before anything moves.
- Dimensions: the product page and the HowToMechatronics article have **none** (only in the paid 3D files). The article did show a **rubber band at the shoulder** and an external 5 V >= 2 A supply. Lengths estimated from the photo (PCA9685 board as scale) were not good enough.
- User measurements: pen 14 cm, 7 cm from tip to grip; segments "shoulder" 13, "elbow" 9, "wrist" 3.5, wrist joint -> pen grip 10.5. So L1 = 13, L2 = 12.5, L3 = 17.5 cm. Model check: the touch pose lands **0.4 cm** from the paper.

## 15. First inverse-kinematics attempt (paused)

- Enabled at 90 / 120 / 110.5 / 90 / 50.5 with the pen already on the paper: pressing (4.3 V). Lowering the elbow angle didn't relieve it (the forearm and pen hang almost straight down, so the elbow swings the tip sideways).
- The model's "lift 1 cm" move **made it press harder**: the model still has a wrong sign or reference for vertical moves. Relieved with elbow 100 / tilt 40.
- Touch run from there: **no contact up to elbow 108 / tilt 48**. Paused by the user; joints released except the shoulder (using `R ch 0` per channel).

## 16. Teach and replay

- Firmware: **`M 0/1`** (easing off for streamed paths), elbow min back to 60, elbow direction and measured lengths in the weight model, weight limits recomputed from the held poses (2800 / 1500 / 320). Uploaded; all self-tests pass.
- `teach.py`: keyboard steering, `p` registers the commanded pose, `t` plays a smooth Catmull-Rom (or straight-line) trajectory through all points, sampled at <= 1 deg per step, gripper never moved, points saved in `teach_points.json`. `KEYBOARD_CONTROL.md` written.
- Bridge fixes: an empty probe connection stalled it for 60 s, and a dropped client crashed it. It now ignores both.
- User feedback: moves lagged and some keys "worked only once". Causes: steering used the slow trajectory speed with easing, held keys queued up, the tilt was at its 135 max and the shoulder at its 120 min, and `t` with one point just went back to that point. Fixed: fixed 15 deg/s steering, held keys merged into one move, `limit: <joint>` shown, `t` needs 2+ points.
- The user then played **9 trajectories** through registered points; every move was accepted, no errors.

## 17. Standard DH and batched drawings

- Adopted the five standard DH rows with a separate pen transform and recorded
  the measured and estimated values in [arm_geometry.json](../config/arm_geometry.json).
  The drawing guide records where to remeasure each row.
- Added NumPy batch sampling and inverse kinematics for one or several shapes.
  A plan can contain a square, triangle, circle, and rectangle with raised
  transfers. The bridge sends the resulting servo commands in order.
- Grouped planning, control, CLI, firmware, calibration, and diagnostics by
  function. The existing root commands and original tool paths serve as
  compatibility launchers.

## 18. Arm Station and A4 contact

- Added a local FastAPI and WebSocket station with shared pose state, a
  five-joint URDF and 3D viewport, DH editing, joint and Cartesian jogging,
  waypoint recording, and trajectory playback.
- Added a landscape A4 sheet at the modeled ground plane. In the viewport,
  the sheet and tip marker distinguish above, touching, below, and outside.
  The top camera centers on the sheet.
- Added a direct USB adapter for the existing Arduino firmware protocol.
  Hardware tests for the station use mocked replies. The physical calibration
  discrepancies from section 15 are still open.

## 19. Repository cleanup and verification

- Removed a simulation adapter with empty motion behavior. The station session
  now tracks simulation connection state directly. Consolidated common serial
  helpers, and removed unused web and shell definitions.
- Removed the duplicate archived sketch and staging files. The archived
  sketch remains available at the Git revision linked in section 1.
- Verified 9 Python tests and 7 Playwright tests, the frontend build, batched
  shape dry runs, and offline trajectory planning. The browser tests cover all
  four A4 states and compare the rendered URDF joint poses with Python.

## Commands used

Commands below use the current repository paths.

```powershell
# compile + upload (stop the bridge first, since the arm goes limp)
& "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile --fqbn arduino:avr:mega -u -p COM5 .\firmware\arm_draw
# firmware self-test, no motion
.\venv\Scripts\python.exe -m tools.diagnostics.selftest_nomotion COM5
# persistent connection, then commands through it
.\venv\Scripts\python.exe -m robotics_arm.control.bridge COM5
.\venv\Scripts\python.exe -m robotics_arm.cli.send "P" "B" "T"
# touch detection from a free pose (elbow +0.5, tilt +0.5 per step)
.\venv\Scripts\python.exe -m tools.calibration.pen_touch 0.5 0.5 150
# keyboard teach / replay
.\venv\Scripts\python.exe teach.py --load
# plan a shape without moving
.\venv\Scripts\python.exe draw.py --dry --offset -1.5 0 rect 5 2.5
```

## Lessons

1. Servos have **no position feedback**: everything is the commanded angle. Don't rely on hand-placed poses.
2. **Short wires** limit the arm more than servo strength; secure the plugs.
3. Opening the serial port **resets the board** and drops the arm; keep one connection open (`tools/arm_bridge.py`).
4. The supply voltage is a usable **strain / touch sensor** on USB power, for real presses; small dips are noise.
5. Check joint directions **one joint at a time**, with the effect described in plain words (up/down, toward/away).
6. Moving the pen cleanly needs **several joints at once**; the wrist must cancel the shoulder and elbow to keep the pen angle.
