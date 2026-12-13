# Arm_Station
Arm Station is a browser-based control panel for a 5-DOF robotic arm powered by an Arduino Mega. It supports DH-based simulation, teach-and-repeat motion, webcam shape recognition and drawing, and MediaPipe hand tracking for gesture-based arm and gripper control.

A 3D-printed five-joint arm draws with a pen fixed to its gripper. The Lampatronics kit uses an Arduino Mega 2560 and a PCA9685 servo board. The repository includes a 3D control station, NumPy shape planning, Windows keyboard teaching, Arduino firmware, and calibration tools.

## Arm Station

Arm Station has **Drawing** and **Hand Tracking** tabs. In Drawing, **DH Configuration** edits
the working geometry and calibration and displays homogeneous transforms.
**Teach & Repeat** provides joint and Cartesian jogging, TCP telemetry,
waypoints, and trajectory playback. **Vision** detects circles, squares, and
triangles from webcam captures and loads the corresponding drawing paths.
See the [camera setup](docs/STATION.md#windows-startup) for the drawing model weights.

In **Hand Tracking**, open the camera and choose **Hand tracking** to steer the
arm with your palm and control the gripper with your fingers. The camera opens
on request and downloads the landmark model on first use. Leaving the tab
pauses tracking and closes its camera. Use **Robot connection** in the header
to connect the Arduino once. Drawing and Hand Tracking share the open USB
connection, and switching tabs passes control to the selected workspace.

On Windows, install Python 3.12 and Node.js 22.12 or later (Vite also supports
Node.js 20.19 or later on the 20.x line). Run this from the repository root.

```powershell
.\start-station.ps1 -Install
```

Open [Arm Station on localhost](http://127.0.0.1:8126/). The station starts in
simulation with a landscape A4 sheet in the viewport. Choose **Top** in
**Camera view** to see the sheet from above. The
[A4 walkthrough](docs/STATION.md#simulate-contact-with-a4-paper) includes
example poses for checking contact and lift. Later launches can use
`.\start-station.ps1`.

## Documents

| File | What's in it |
|---|---|
| [Arm Station](docs/STATION.md) | Setup, A4 simulation, DH editor, jogging, playback, API, storage, and tests |
| [Drawing and kinematics](docs/DRAWING.md) | Standard DH, servo references, batched shape plans, and pen calibration |
| [Hardware and firmware](docs/CONTEXT.md) | Wiring, joint limits, power, upload, serial protocol, diagnostics, and calibration status |
| [Keyboard teaching](docs/KEYBOARD_CONTROL.md) | Terminal steering, waypoint recording, replay, and stop behavior |
| [Project history](docs/HISTORY.md) | Physical test results, development milestones, and known calibration discrepancies |

## Layout

| Folder | Responsibility |
|---|---|
| [robotics_arm/planning/](robotics_arm/planning/) | Kinematics, multi-shape planning, and taught trajectories |
| [robotics_arm/control/](robotics_arm/control/) | Serial and TCP communication, bridge, and command playback |
| [robotics_arm/cli/](robotics_arm/cli/) | Drawing, keyboard teaching, and serial console commands |
| [robotics_arm/station/](robotics_arm/station/) | FastAPI WebSocket server, station state, simulation, and USB adapter |
| [station/web/](station/web/) | React dashboard, Three.js arm and A4 viewport, and Playwright suite |
| [firmware/](firmware/) | Arduino arm driver and I2C probe |
| [config/](config/) | Arm dimensions, joint references, and limits used for drawing |
| [data/](data/) | Calibration results, legacy teach points, and local station saves |
| [tools/calibration/](tools/calibration/) | Pen contact and radial calibration |
| [tools/diagnostics/](tools/diagnostics/) | Serial self-test, power checks, and joint diagnostics |
| [tests/station/](tests/station/) | Python station, kinematics, persistence, and protocol tests |
| [docs/](docs/) | Project guides and development history |

Python commands run from the repository root. The top-level scripts and the
original commands under `tools/` are also available as launchers.

## Hardware and terminal setup

Read the [start-up procedure](docs/CONTEXT.md#start-up-and-shut-down-pen-glued)
before opening the serial port or uploading firmware. Support the arm during
reset or release and leave the glued gripper servo off. The station's
**Arduino Mega** mode opens USB directly. The terminal tools can share a
persistent serial session through the TCP bridge. Use one serial client at a
time.

```powershell
py -3.12 -m venv venv
.\venv\Scripts\python.exe -m pip install -r requirements.txt
```

The station installer already installs these Python dependencies. The
[firmware guide](docs/CONTEXT.md#firmware-firmwarearm_drawarm_drawino)
contains the Arduino library, upload, and no-motion self-test commands.

## Shape planning

Plan a 6 cm line across the paper without connecting to the arm.

```powershell
.\venv\Scripts\python.exe draw.py --dry --offset -1.5 0 line 0 -3 0 3
```

To plan a square, triangle, circle, and rectangle on the same page, repeat
`--shape SHAPE DX DY PARAMS` in drawing order.

```powershell
.\venv\Scripts\python.exe draw.py --dry --offset -1.9 0 --shape square 0 -3 1 --shape triangle 0 -1 1 --shape circle 0 1 0.5 --shape rect 0 3 1.2 0.8
```

Each shape's `DX DY` is relative to the whole drawing's offset. All distances
are in cm. Square and triangle take a side length, circle takes a radius, and
rectangle takes width and height. The planner includes pen-up waypoints
between shapes.

NumPy samples the path and solves the waypoint angles and speeds before the
first move. Live mode (omit `--dry`) sends the plan through the running
bridge one command at a time and waits for each firmware reply. Start with the
[pen setup procedure](docs/CONTEXT.md#start-up-and-shut-down-pen-glued) and verify the
[pen-height calibration](docs/DRAWING.md#rechecking-physical-calibration)
before drawing on paper. Physical teach-and-replay has been tested. The
generated drawing paths and station contact display have been checked in
software, and physical pen lift and contact calibration are still open.

## Edit the DH measurements

The drawing planner reads the five standard DH rows from
[config/arm_geometry.json](config/arm_geometry.json). Edit the row's `a_cm`
and `d_cm` values using its measurement notes. Update `dh.tool_length_cm`
for the wrist-to-grip distance and `dh.pen_d_cm` for fixed row 6, the signed
offset from the marker grip to its tip. The
[DH measurement guide](docs/DRAWING.md#dh-table-and-pivot-measurements)
lists the values, servo references, and measurement points. Run
`.\venv\Scripts\python.exe kinematics.py` to check the model without connecting
to the arm. **Save** in Arm Station writes a local override. The drawing CLI
reads the baseline JSON.
