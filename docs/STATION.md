# Arm Station

Arm Station is a loopback-only control and visualization application for the
Arduino Mega drawing arm. It starts in simulation with the repository's
standard DH geometry, firmware home pose, and the poses already saved by the
keyboard teach tool.

## Architecture

The React and TypeScript frontend uses Vite, Tailwind, accessible Radix/CVA
components, Zustand, Three.js, React Three Fiber, Drei, and URDF Loader. The
Python backend uses FastAPI, WebSockets, NumPy, SciPy, and PySerial. An
application instance owns one robot state and shares it between all three tabs.

The backend reads [the project DH table](../config/arm_geometry.json) as its
original configuration. It uses the repository's DH matrices and calibrated
servo mapping, and calls the existing analytic inverse solver in the aligned
configuration. A bounded SciPy solve is used for configurations that need a
numerical inverse. The backend sends the edited configuration's URDF, which
represents each standard DH row as a revolute joint followed by a fixed
transform. The renderer animates those angles and attaches procedural
mechanical parts to the resulting joint positions. The renderer's smoothing
affects only the view.

The station session owns motion scheduling, simulation, and the watchdog.
Its Arduino adapter uses the shared USB serial client in
[control/client.py](../robotics_arm/control/client.py). The drawing CLI and
terminal teaching can use the [TCP bridge](../robotics_arm/control/bridge.py)
for a persistent USB connection. The station's Arduino mode connects directly.

## Windows startup

Install Python 3.12 and Node.js 22.12 or later (Node.js 20.19+ on the 20.x
line also satisfies Vite). Install Chrome for the browser tests. From the
repository root run `.\start-station.ps1 -Install` for the
first setup, then open [the station](http://127.0.0.1:8126/). Later runs can omit
`-Install`. The script builds the frontend and serves it and the WebSocket from
the same FastAPI process. Use `-Port` for a different port.

The launcher installs the Python dependencies into the repository's `venv`.
To use webcam shape detection, download the pretrained weights into the
repository root.

```powershell
Invoke-WebRequest -UseBasicParsing -Uri "https://github.com/ultralytics/assets/releases/download/v8.4.0/FastSAM-s.pt" -OutFile "FastSAM-s.pt"
```

For standalone webcam detection, run `.\venv\Scripts\python.exe shape_detector.py`.
Press Space to capture or resume the feed and Q to quit. Use `--help` to see
the camera, region of interest, weights, and headless options.

For development, start the backend from the repository root.

```powershell
.\venv\Scripts\python.exe -m pip install -r requirements.txt
.\venv\Scripts\python.exe -m uvicorn robotics_arm.station.api:app --host 127.0.0.1 --port 8126
```

Start Vite in a second terminal.

```powershell
Set-Location .\station\web
npm ci
npm run dev
```

The [development page](http://127.0.0.1:5173/) proxies `/api` and `/ws` to
FastAPI. Set `STATION_API` in that terminal to change the backend URL.

## DH Configuration

Each row shows the standard DH values and the live kinematic angle. The servo
mapping is `theta = (servo − zero) × direction + offset`. Angles use degrees
and distances use centimeters. A joint's allowed servo range intersects the
DH angle limits with the calibrated servo limits in Arduino mode. The
updated firmware and station default to the full 0°–180° command range.
The station expands saved configurations that used the old default ranges.
Custom calibration limits can still be set in Arduino mode. The motion
checker applies model clearance checks. Home values are servo coordinates.

Edit the rows and use **Apply changes** to update the viewport and the forward
and inverse models. **Save** applies the draft and stores a local snapshot.
**Load saved** loads that snapshot. **Restore original** reads the
project baseline captured when the server started. **Import** and **Export**
use the station configuration JSON format. Applying a configuration changes
the model while the commanded servo pose stays in place.

Use [the measurement guide](DRAWING.md#dh-table-and-pivot-measurements) to
measure distances between axes, the shoulder height, and the pen tip. Check
servo zeroes and directions in free air. Compare measured TCP position and
pen motion against the model at multiple known poses before drawing. Verify
wrist-roll direction when calibrating the physical arm. The aligned drawing
reference is 90° in the current project.

The **Transform matrices** panel offers the per-row matrix, the cumulative
matrix through a selected joint, and the final TCP transform. See the
[drawing guide](DRAWING.md#frames-and-transforms) for the matrix order and
servo mapping. The **TCP floor** sets the minimum modeled tip height for
motion validation. The marker baseline uses −0.08 cm. **A4 paper placement**
sets the displayed sheet and contact readout independently.

Choose **Reset upright** in **DH Configuration** to display the straight-arm
calibration reference with the marker tip pointing up. In simulation, the
preview follows the active DH values as you apply edits. Choose **Exit upright
preview** to return to the working pose. With the baseline marker mount,
the reference requires elbow 15° and wrist pitch 180°. Arduino mode
requires the updated sketch and checks the motion path before moving.

## Teach & Repeat

Choose **Joint space** or **Cartesian**. Joint sliders and angle fields command
servo positions. Set the jog step and speed beside the control buttons. Hold a
key or keycap to jog repeatedly and release it to end jogging. An accepted
short increment can finish after release. Focus loss or an inactive page
requests a stop if jogging. Motion keys are disabled while editing a field.

The station's **0–270° command scale** maps the sliders across the existing
servo PWM endpoints. It does not measure shaft travel. Existing DH and
recorded poses use the original calibration coordinates. Arduino mode
selects the extended command scale with `Q 270` when the board supports it.

| Keys | Motion |
|---|---|
| A / D | Base left / right |
| W / S | Shoulder back / forward |
| R / F | Elbow up / down |
| Z / C | Wrist roll increase / decrease |
| U / J | Wrist pitch up / down |
| ↑ / ↓ in Cartesian mode | X forward / back |
| ← / → in Cartesian mode | Y left / right |
| Page Up / Page Down in Cartesian mode | Z up / down |
| P, T, K, Space, H | Record, play, pause/resume, stop, and home |

Customize Cartesian and action keys in **Shortcuts**. **Home** is an explicit motion
request. The viewport supports orbit, pan, zoom, camera presets, frames, axes,
dimensions, trajectory overlays, and fullscreen.

Record the current pose, then edit its name, servo angles, speed, or dwell.
Choose **TCP position** in **Edit coordinates** to enter an X, Y, and Z
target in centimeters. The station solves the joint angles for the edited
waypoint. To draw a horizontal square, use one Z value, equal sides in X and
Y, and **Cartesian linear** interpolation. Draw the closing edge by repeating
the first corner.
Drag a row or use its order controls to reorder it. Preview changes the
viewport and telemetry while the commanded pose stays in place. Use the saved
trajectory library or import and export JSON to keep recordings.

Joint interpolation moves each servo together with cosine easing. Cartesian
linear interpolation computes intermediate pen-tip targets and holds wrist roll
fixed for each span. The planner validates interpolated poses before playback
and rejects unreachable moves or incompatible pen directions. Playback shows
the sampled TCP curve of the actual planned joint segments. Pause waits for
the current short segment to finish before holding the next one. Resume,
restart, loop, previous/next, playback rate, and per-waypoint dwell are available.

## Vision

1. Open **Vision**, choose **Open camera**, and grant camera permission. Close
   the standalone webcam preview first if it is using the same camera.
2. Put one shape in view and press **Space** or choose **Capture frame**.
   The station freezes the frame and shows the highest-confidence recognized
   shape. If no shape appears or you want another attempt, press **Space**
   again or choose **Try again**, then capture another frame.
3. Check the result and choose **Confirm and draw**. The station runs the
   corresponding recording once. Use **Stop motion** to interrupt playback.
   To use the hardware, connect through **Robot connection** and explicitly
   enable motion. The default mode is simulation.

The four supplied JSONs live in `data/vision`. A fresh station uses
`arm-station-configuration.json` by default, and a previously saved local
configuration still takes precedence. If the geometry does not match the
recordings, import the supplied configuration under **DH Configuration**.
The server selects `Circle 6 cm.json`, `Square.json`, or `Triangle.json` from
the confirmed label. The circle follows its sampled path. The square and
triangle use Cartesian edges with a 1.5 cm pen lift at their start and finish.
The paths use the recorded drawing positions and heights.

## Simulate contact with A4 paper

The landscape sheet measures 29.7 cm across Y and 21 cm along X. The marker
baseline places its center 23 cm forward, 8 cm to the robot's right and
10 cm above the base surface. This is a modeled starting position for a
horizontal raised drawing surface. Enter measured coordinates under
**DH Configuration → A4 paper placement**. Use **Save configuration** to
keep them between sessions and **Preview paper center** to check vertical
marker contact and a 1 cm lift under the active mode's angle limits. The preview
does not send motion commands. Choose **Top** in **Camera view** to center
the sheet, or toggle it under **Viewport display → A4 paper**.

| Readout | Condition | Viewport |
|---|---|---|
| Above paper | Tip is over the sheet and more than 1 mm above it | Blue marker and vertical guide |
| Touching paper | Tip is over the sheet and within ±1 mm of the configured surface | Green marker |
| Below paper | Tip is over the sheet and more than 1 mm below it | Red marker |
| Outside sheet | X or Y is outside the sheet edges | Footprint marker hidden |

The following four examples use a temporary ground-level sheet in
**Simulation**. Set its center to X = 20.8, Y = 0 and its surface to Z = 0.
Temporarily apply a TCP floor of −0.25 cm for **Below paper** and choose
**Restore original** after the simulation check.

1. In **Teach & Repeat**, choose **Record waypoint** to make a temporary
   waypoint. Open its edit dialog and enter one set of angles below in joint
   order. Choose **Save waypoint**, then use the eye button to preview it.
2. Watch the TCP Z reading and paper status. Toggle the preview off before
   editing the test waypoint for the next row. Delete that waypoint when done.

| State | Base yaw | Shoulder | Elbow | Wrist roll | Wrist pitch | Tip Z (cm) |
|---|---:|---:|---:|---:|---:|---:|
| Above paper | 90 | 130.266 | 138.681 | 90 | 91.415 | 2.00 |
| Touching paper | 90 | 121.173 | 139.704 | 90 | 101.531 | 0.00 |
| Below paper | 90 | 120.209 | 139.712 | 90 | 102.503 | −0.20 |
| Outside sheet | 135 | 135 | 90 | 90 | 90 | 17.56 |

The readout checks the modeled tip position against the sheet bounds and
surface. It displays the waypoint pose during preview and uses a commanded
estimate in Arduino mode. Contact force requires a physical sensor. The
station's motion checks use the configured TCP floor and arm geometry.
The paper-center preview checks local marker reach. Check approach paths,
platform clearances, and physical TCP calibration before drawing.

## Arduino connection and safety

Select **Robot connection → Arduino Mega**, select the USB serial port, and
enter the firmware baud rate, normally 115200. Close the old serial bridge or
Arduino Serial Monitor first so the station can open the port. Follow the
[pen setup procedure](CONTEXT.md#start-up-and-shut-down-pen-glued) before
connecting and support the arm. Opening serial can reset the Mega and release
the servos. **Enable motion** powers only joints 0–4. The gripper stays released
with the pen attached.

The adapter uses the [existing Arduino protocol](CONTEXT.md#firmware-firmwarearm_drawarm_drawino).
`P` reads the board's commanded angles and enabled joints. `E i angle` enables
one joint, `M 1` selects easing, `V` limits speed, and `A` sends a joint target.
The firmware load guard must be on. **Stop motion** sends the firmware's
software release byte `!`. This can release all servos and let the arm drop.
A physical cutoff and support are needed for hardware testing. A USB
disconnect can prevent the stop byte from reaching the board. If the motion
status is uncertain, use the physical cutoff and support the arm.

The backend disables motion when the controlling WebSocket disconnects, loses
its heartbeat, or experiences a serial failure. Reconnecting requires another
enable. Test **connection loss** in simulation using the connection dialog.
Run simulation before attaching hardware. The current board reports commanded
positions only. Hardware movement displayed in the viewer is an estimate made
from commands and elapsed time. A calibrated joint-space envelope, TCP floor,
and a centerline intersection check are implemented. Exact collision volumes,
wire clearance, pen force, and physical calibration require measurements on the
assembled arm. The 3D meshes approximate the supplied photos and videos.

## Local files

The station saves `data/station/configuration.json` and
`data/station/trajectories.json`. Set `STATION_DATA` to use another directory,
for example when testing. On startup the backend loads a saved configuration
if present. **Restore original** changes the active model for this session.
Save that restored model if you want it to be loaded on the next launch.
The source [DH table](../config/arm_geometry.json) is read by the CLI and
provides the station's baseline at launch. The station also uses the
[legacy teach data](../data/trajectories/teach_points.json) to populate the
initial waypoint list. Save the working list before restarting if you want
to reload it through **Saved**.

A saved trajectory contains a name, ID, timestamp, and list of waypoints.
Each waypoint carries a unique ID, name, timestamp, five servo angles, TCP
coordinates, direction, pen angle, speed, dwell, and configuration fingerprint.
The fingerprint identifies geometry and servo mapping changes. The station
flags mismatches and requires review before hardware playback. Legacy teach
JSON files with a `points` array of six-servo poses can also be imported.

## Local API

The Windows launcher binds to `127.0.0.1`. Use the local development ports
for the browser and preserve loopback binding for station control.

| Endpoint | Purpose |
|---|---|
| `GET /` | Built frontend when `station/web/dist` exists |
| `GET /api/state` | Current configuration, connection and motion state, servo angles, TCP, waypoints, and paths |
| `GET /api/ports` | Serial ports and their descriptions |
| `GET /api/urdf` | URDF generated from the current DH configuration |
| `POST /api/vision/detect` | Recognize a JPEG frame and return a one-time confirmation token when a shape is found |
| `WS /ws` | State snapshots, commands, acknowledgements, and command errors |

Each WebSocket client sends a monotonically increasing integer `seq`, an
`action`, and an optional `payload` object. For example, the UI sets a
quarter-centimeter jog increment using the message below. The server resolves
one controlling client for motion. The browser sends a heartbeat every 400 ms,
and the station disables motion on owner disconnect or after 1.5 s without
communication from the owner. A command acknowledgement confirms acceptance. State
updates report progress and completion.

```json
{"seq":1,"action":"settings","payload":{"step_cm":0.25}}
```

The [FastAPI transport](../robotics_arm/station/api.py) defines routing and
message handling. [The station session](../robotics_arm/station/session.py)
defines the available actions. Python is the source for servo commands and DH
telemetry. The browser uses the generated URDF to render it.

## Testing and troubleshooting

```powershell
.\venv\Scripts\python.exe -m pytest tests/station
Set-Location .\station\web
npm run build
npm test
```

The Playwright suite runs a separate backend on port 8127 and a Vite
frontend on port 5174. It uses temporary station data by default and writes
screenshots to `station/web/test-results`. Set `STATION_TEST_PYTHON` to use
another Python interpreter. Tests cover DH edits, keyboard and Cartesian
jogging, trajectory playback, fault recovery, all four A4 states, and
agreement between the rendered URDF frames and Python FK. The Python tests
include simulated serial replies. Physical calibration and live USB motion
require the assembled arm.

If the page is waiting for the station, confirm the backend is running and the
local ports match. If the 3D view is unavailable, enable WebGL 2 in the browser.
If a COM port is busy, close the Arduino Serial Monitor or the legacy bridge.
If the station rejects a move, review the angle limits, pen orientation, and
calibrated workspace. A fault or software stop requires deliberate re-enabling.
