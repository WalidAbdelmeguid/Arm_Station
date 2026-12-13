# Moving the arm with the keyboard

How to steer the arm with keys, register points, and play them back as a trajectory, using `teach.py`.
This workflow uses a Windows terminal and the physical arm. For browser
controls and simulation, see [Arm Station](STATION.md#teach--repeat).
The [hardware guide](CONTEXT.md#start-up-and-shut-down-pen-glued) covers
calibration values and the start-up procedure.

## Before you start

1. **Arduino plugged in** (USB, COM5) with the current `arm_draw` sketch on it.
2. **Support the arm.** Every servo starts limp after a reset, and opening the serial port resets the board.
3. **Place the arm by hand close to the angles the board has stored**, so nothing jumps when the joints switch on. After a reset the stored angles are the start pose:
   - base 90 (straight ahead)
   - shoulder 135 (lower segment about 15 deg forward of vertical)
   - elbow 90 (forearm level)
   - twist 90, tilt 90 (gripper in line with the forearm)
   - **gripper: never switched on** (the pen is glued to it)

## Starting the program

Open a terminal in the repository root and run.

```powershell
.\venv\Scripts\python.exe teach.py
```

Options:

| Option | Does |
|---|---|
| `--load` | start with the points saved last time (`data/trajectories/teach_points.json`) |
| `--plan` | Print the saved point count and move counts for smooth and straight trajectories offline. |

**Connection:** if the arm bridge is already running, `teach.py` talks through it and the board is **not** reset. Otherwise `teach.py` opens COM5 itself, which **resets the board: the arm goes limp**. Only one program can hold COM5 at a time; close the Arduino IDE's Serial Monitor first.

To run the bridge yourself, in a second terminal (leave it open):

```powershell
.\venv\Scripts\python.exe -m robotics_arm.control.bridge COM5
```

Then press **`e`** in `teach.py` to switch the joints on (base, shoulder, elbow, twist, tilt, one at a time at their stored angles; the gripper stays off).

## Keys

### Moving the joints

| Keys | Joint | What you see |
|---|---|---|
| `a` / `d` | base | arm turns **left** / **right** (seen from behind the arm) |
| `w` / `s` | shoulder | lower segment tilts **back** (toward vertical, pen comes toward the base and up) / **forward** |
| `r` / `f` | elbow | forearm **up** / **down** |
| `u` / `j` | wrist tilt | pen tip **up** / **down** |
| `z` / `c` | wrist twist | gripper rotates one way / the other |

Each press normally moves one step at a configured 15 deg/s. Holding a key
merges up to 10 buffered repeats into one move. A move that was already sent
can finish after you release the key.

When a joint hits a limit, the status line shows which one, for example
`limit: tilt 135`. Move the other way or choose another joint. Pen-lock also
needs wrist-tilt travel. If tilt has reached its limit, the elbow can still
move and change the pen angle. The firmware reports `ERR load ...` when its
gravity load guard refuses a move.

### Step size and speed

| Keys | Does | Values |
|---|---|---|
| `[` / `]` | smaller / bigger step per key press | 0.25, 0.5, **1**, 2, 5 degrees |
| `-` / `=` | slower / faster **trajectory** (what `t` plays) | 2, 3, **5**, 8, 12, 20, 30 degrees per second |

Bold = the value at start. Steering speed doesn't change with `-` / `=`. Use 0.25-0.5 deg steps near the paper: at the drawing pose 1 deg of base moves the pen about 3.6 mm.

### Keeping the pen angle

| Key | Does |
|---|---|
| `k` | **pen-lock** on/off (starts **on**) |

With pen-lock on, the shoulder and elbow keys also move the wrist tilt so the pen keeps its angle to the paper:
- shoulder back by `d` -> tilt down by `d`
- elbow down by `d` -> tilt up by `d`

Turn it off (`k`) when you want to change the pen angle itself with `u` / `j`.

### Registering points and running the trajectory

| Key | Does |
|---|---|
| `p` | **register** the current pose as the next point (saved to `data/trajectories/teach_points.json` right away) |
| `t` | **run the trajectory** through all points, in order (needs **at least 2 points**). **Space** or **Esc** stops it |
| `m` | Toggle between smooth Catmull–Rom interpolation (default) and straight segments in joint space. |
| Backspace | delete the last point |
| `n` then `n` | delete all points (press twice to confirm) |

When you press `t`:
1. The arm moves slowly (eased) to the first point. So after steering away, `t` first brings the arm back to point 1: that's expected.
2. It then streams fixed-speed segments (`M 0` on the current sketch), with
   all joints moving together within each move.
3. The planner samples the joint-space path at about 1° per step and passes
   through each recorded pose. The pen's path can curve in Cartesian space.

### Power and safety

| Key | Does |
|---|---|
| **Space** | Request software stop and release. During replay, the terminal reads Space or Esc between firmware replies. |
| `x` | release all servos (the arm goes limp: support it first) |
| `e` | switch joints back on at their stored angles (gripper stays off) |
| `h` | show the key list |
| `q` | Quit the program. Changes to recorded points have already been saved. |

Support the arm and use `x` to release before quitting. The serial bridge
serves commands serially. A pending move can delay a stop request through the
bridge, and a disconnected cable can prevent delivery altogether. Use the
physical cutoff if software cannot reach the arm.

## The status line

```
ba   90.0 sh  120.0 el  108.0 tw   90.0 ti   48.0 gr   90.0 | on 111110 | step 1 | traj speed 5 | pen-lock ON | smooth | points 3 | limit: tilt 135
```

| Part | Meaning |
|---|---|
| `ba sh el tw ti gr` | base, shoulder, elbow, twist, tilt, gripper angles (degrees, as commanded) |
| `on 111110` | which joints are powered (1 = holding), same order; the last 0 is the gripper |
| `step`, `traj speed` | step size per key press, and the trajectory speed for `t` |
| `pen-lock` | whether shoulder/elbow keys also correct the wrist |
| `smooth` / `lines` | trajectory shape for `t` |
| `points` | how many points are registered |
| last part | messages: a joint at its limit, a refused move, `registered #N`, ... |

The angles are what the script **commanded**. The servos can't report their real position, so if a joint is pushed or slips, the display won't know.

## Previously tested joint limits

The updated firmware accepts 0°–180° servo commands. The values below
record the previously tested range and known cable clearances.

| Joint | Range (deg) | Why |
|---|---|---|
| base | 55 - 135 | wires go tight at 45 (right) |
| shoulder | 120 - 150 | below ~110 a servo plug was pulled out (short wires) |
| elbow | 60 - 140 | below 60 the arm heads to fully straight and vertical (wires) |
| twist | 45 - 135 | not tested further |
| tilt | 30 - 135 | lowered so the pen can reach the paper |
| gripper | stays off | pen is glued |

The sketch also refuses poses where gravity would overload a servo (weight check), even inside these ranges.

## Example: drawing a square by teaching 4 corners

1. Start `teach.py`, press `e`, and bring the pen just above the paper with `r`/`f` (elbow) and `w`/`s` (shoulder).
2. Lower carefully with 0.25 deg steps (`[` a few times) until the pen just touches.
3. Press `p` (corner 1).
4. Move to the next corner (`a`/`d` sideways, `w`/`s` + `r`/`f` toward or away from the base), keep the pen touching, press `p`. Repeat for corners 2, 3, 4.
5. Move back to corner 1 and press `p` again so the square closes.
6. Press `m` once to switch to **straight joint segments**, set a slow speed
   with `-`, then press `t`. Add more taught points along an edge when the
   tip needs to follow it more closely.

To lift the pen between shapes, register a point slightly above the paper before moving on, and another one above the next start.

## If something goes wrong

| Problem | What to do |
|---|---|
| The arm jumps hard when pressing `e` | The arm was far from the stored angles. Press `x`, support it, place it closer (see the status line), press `e` again. |
| A servo buzzes / the pen presses hard into the paper | Back off with `r` (elbow up) or `u` (tip up), or press Space. A pressing pen makes the servos strain. |
| A key only works once / `limit: ...` | That joint is at its limit; move it the other way or use another joint. |
| `ERR range ...` | That joint is at its limit; move another joint instead. |
| Pressing `t` undoes my moves | `t` always starts by going to point 1. Register at least 2 points first. |
| Moves feel slow or lag behind the keys | Use shorter presses and wait for the current firmware reply. Check the last status message for a range or load error. |
| `ERR load ...` | The pose is too heavy for that servo; bring the arm back toward vertical (`w`). |
| `ERR not_enabled ...` | Press `e` to switch the joints on. |
| "No bridge running: opening COM5 directly" | The board just reset and the arm went limp. Expected without the bridge. |
| Nothing responds | Another program holds COM5 (Arduino IDE Serial Monitor, another script). Close it and restart. |
