"""Convert hand landmarks into gripper and arm commands for the Arduino Mega."""

from __future__ import annotations

import json
import math
import threading
import time
import urllib.request
from dataclasses import asdict, dataclass
from pathlib import Path

import cv2

from .joint_control import PalmMapping, palm_position

MODEL_URL = (
    "https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
    "hand_landmarker/float16/latest/hand_landmarker.task"
)
DEFAULT_CALIB = {"closed": 1.0, "open": 1.8}

WRIST, MIDDLE_MCP = 0, 9
FINGERTIPS = (8, 12, 16, 20)  # index, middle, ring, pinky
HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20),
    (0, 17),
]


# --------------------------------------------------------------------------- model
def make_landmarker(path: Path):
    from mediapipe.tasks import python as mp_python
    from mediapipe.tasks.python import vision

    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        partial = path.with_suffix(".part")
        with urllib.request.urlopen(MODEL_URL, timeout=15) as response:
            partial.write_bytes(response.read())
        partial.replace(path)
    opts = vision.HandLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=str(path)),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=1,
        min_hand_detection_confidence=0.6,
        min_hand_presence_confidence=0.5,
        min_tracking_confidence=0.5,
    )
    return vision.HandLandmarker.create_from_options(opts)


# --------------------------------------------------------------------------- metric
def _dist(a, b) -> float:
    return math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))


def hand_ratio(world_landmarks) -> float:
    """Mean fingertip-to-wrist distance divided by palm length.

    Uses MediaPipe's metric 3D world landmarks, so the value does not depend on
    how far the hand is from the camera or how it is rotated.
    Roughly ~1.0 for a fist and ~1.8 for an open hand.
    """
    lm = world_landmarks
    palm = _dist(lm[WRIST], lm[MIDDLE_MCP]) or 1e-6
    tips = sum(_dist(lm[WRIST], lm[i]) for i in FINGERTIPS) / len(FINGERTIPS)
    return tips / palm


def ratio_to_openness(ratio: float, calib: dict) -> float:
    lo, hi = calib["closed"], calib["open"]
    if hi - lo < 1e-3:
        return 0.0
    return min(1.0, max(0.0, (ratio - lo) / (hi - lo)))


def load_calib(path: Path) -> dict:
    try:
        data = json.loads(path.read_text())
        return {"closed": float(data["closed"]), "open": float(data["open"])}
    except (OSError, ValueError, TypeError, KeyError):
        return dict(DEFAULT_CALIB)


# --------------------------------------------------------------------------- serial
class MegaGripper:
    """Steer the drawing-arm Mega and control its gripper."""

    protocol = "mega"
    angle_limits = (60, 120)
    WRIST_ROLL = 3
    GRIPPER = 5
    ARM_JOINTS = tuple(range(5))
    POSITION_JOINTS = (0, 1, 2, 4)
    HOME = (90., 135., 90., 90., 90., 90.)

    def __init__(self):
        self.command_scale = 1
        self.ser = None
        self.port: str | None = None
        self.status = "Disconnected"
        self.last_reply = ""
        self._buf = b""
        self._lock = threading.RLock()
        self._enabled_joints = set()
        self.acknowledged_pose = self.HOME
        self._gripper_known = False
        self._pending_pose = None
        self.motion_error = ""
        self.connection_error = ""
        self.motion_speed = 45
        self._applied_speed = None
        self._move_deadline = None
        self.wrist_release_supported = False

    def limit_angle(self, angle: int) -> int:
        low, high = self.angle_limits
        return min(high, max(low, angle))

    @property
    def connected(self) -> bool:
        return self.port is not None

    @property
    def motion_enabled(self) -> bool:
        return self.GRIPPER in self._enabled_joints

    @property
    def arm_enabled(self) -> bool:
        return self._enabled_joints.issuperset(self.POSITION_JOINTS)

    @property
    def wrist_held(self) -> bool:
        return self.WRIST_ROLL in self._enabled_joints

    @property
    def busy(self) -> bool:
        return self._pending_pose is not None

    def _replies(self):
        self._buf += self.ser.read(self.ser.in_waiting)
        *lines, self._buf = self._buf.split(b"\n")
        return [line.decode(errors="replace").strip() for line in lines if line.strip()]

    def _wait_reply(self, accept, timeout=2.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for line in self._replies():
                self.last_reply = line
                if accept(line):
                    return line
            time.sleep(0.01)
        raise TimeoutError("No matching reply from the Mega")

    def _command(self, command):
        self.ser.write(f"{command}\n".encode())
        return self._wait_reply(lambda line: line != "READY")

    def _expect(self, command, expected):
        reply = self._command(command)
        if reply != expected:
            raise ValueError(f"Mega replied {reply!r} to {command}")

    def _pose(self):
        words = self._command("P").split()
        if len(words) != 11 or words[0] != "POS" or words[7] != "EN" or words[9] != "GUARD":
            raise ValueError("Expected a POS reply from the drawing-arm Mega firmware")
        expected = "".join("1" if joint in self._enabled_joints else "0" for joint in range(6))
        if words[8] != expected or words[10] != "1":
            raise ValueError("Unexpected enabled servos or disabled firmware load guard")
        angles = [float(value) / self.command_scale for value in words[1:7]]
        if not all(0 <= angle <= 180 for angle in angles):
            raise ValueError("Invalid servo angle in Mega status")
        return tuple(angles)

    def held_pose(self):
        with self._lock:
            if not self.connected or self.busy:
                raise ValueError("Connect to the Mega and wait for the current move to finish")
            pose = self._pose()
            # P reports tenths of a degree, while A compares a disabled joint to 0.01°.
            return tuple(exact if abs(reported - exact) <= .051 else reported
                         for reported, exact in zip(pose, self.acknowledged_pose))

    def attach(self, device, port):
        with self._lock:
            servos, grip, enabled = device.status()
            wrist_release_supported = device.board.send("D", timeout=2) == "OK release-joint"
            self.ser, self.port = device.board.s, port
            self.command_scale = device.command_scale
            self.acknowledged_pose = (*servos, grip)
            self._enabled_joints = {joint for joint, flag in enumerate(enabled) if flag == "1"}
            self._gripper_known = self.motion_enabled or abs(grip - round(grip)) < .01
            self.wrist_release_supported = wrist_release_supported
            self.connection_error = ""
            self.last_reply = ""
            self._update_status()

    def _wire_angle(self, angle):
        return f"{angle * self.command_scale:.2f}"

    def _release(self):
        self.ser.write(b"!")
        def is_stopped(line):
            if line == "OK" and self._pending_pose is not None:
                self.acknowledged_pose = self._pending_pose
                self._pending_pose = None
            return line in ("STOPPED", "ERR stopped")

        self._wait_reply(is_stopped)
        if self.busy and self._pending_pose[5] != self.acknowledged_pose[5]:
            self._gripper_known = False
        self._clear_move()
        self._enabled_joints.clear()
        self.motion_error = ""

    def _update_status(self):
        enabled = [label for active, label in ((self.arm_enabled, "arm"), (self.motion_enabled, "gripper"))
                   if active]
        motion = " and ".join(enabled) + " enabled" if enabled else "motion disabled"
        self.status = f"Mega verified on {self.port} · {motion}"

    def _apply_speed(self):
        if self._applied_speed != self.motion_speed:
            self._expect(f"V {self.motion_speed}", "OK")
            self._applied_speed = self.motion_speed

    def _check_start_load(self, pose):
        reply = self._command("T " + " ".join(self._wire_angle(angle) for angle in pose))
        words = reply.split()
        if len(words) != 10 or words[0] != "LOAD":
            raise ValueError(f"Mega load check failed: {reply}")
        if any(float(words[i].removesuffix("%")) >= 100 for i in (2, 5, 8)):
            raise ValueError(f"Mega reported too much load for the start pose: {reply}")

    def enable_gripper(self):
        pose = list(self.held_pose())
        pose[5] = self.limit_angle(round(pose[5]))
        self._enable_joints((self.GRIPPER,), pose)
        self._gripper_known = True

    def enable_arm(self, pose):
        if not self.motion_enabled and not self._gripper_known:
            raise ValueError("Reconnect to reset the Mega after the interrupted gripper move")
        self._check_start_load(pose)
        self._enable_joints(self.ARM_JOINTS, pose)

    def set_wrist_hold(self, hold: bool) -> None:
        with self._lock:
            if not self.wrist_release_supported or not self.arm_enabled or self.busy or hold == self.wrist_held:
                return
            joint = self.WRIST_ROLL
            try:
                if hold:
                    self._enabled_joints.add(joint)  # Release if the enable executes but the reply is lost.
                    self._expect(f"E {joint} {self._wire_angle(self.acknowledged_pose[joint])}", "OK")
                else:
                    self._expect(f"D {joint}", "OK")
                    self._enabled_joints.remove(joint)
            except (OSError, ValueError) as error:
                self._lost(error)
                raise ValueError(self.status) from error

    def _enable_joints(self, joints, pose):
        with self._lock:
            if not self.connected:
                raise ValueError("Connect and verify the drawing-arm Mega first")
            pending = [joint for joint in joints if joint not in self._enabled_joints]
            if not pending:
                return
            if self._move_deadline is not None:
                raise ValueError("Wait for the current servo move to finish")
            try:
                self._apply_speed()
                if joints == self.ARM_JOINTS:
                    self._expect("M 1", "OK ease 1")
                for i, joint in enumerate(pending):
                    if i:
                        time.sleep(0.35)
                    self._enabled_joints.add(joint)  # Release if enable executes but its reply is lost.
                    self._expect(f"E {joint} {self._wire_angle(pose[joint])}", "OK")
                self.acknowledged_pose = tuple(pose)
            except (OSError, ValueError) as error:
                self._lost(error)
                raise ValueError(self.status) from error
            self._update_status()

    def release_servos(self):
        with self._lock:
            try:
                if self._enabled_joints:
                    self._release()
            except OSError as error:
                self._lost(error)
                raise ValueError(self.status) from error
            if self.connected:
                self._update_status()

    def detach(self):
        with self._lock:
            while self.busy:
                self.poll()
                if self.busy:
                    time.sleep(.01)
            self._clear_attachment()

    def _clear_attachment(self):
        self.status = "Disconnected"
        self.ser, self.port = None, None
        self._enabled_joints.clear()
        self._applied_speed = None
        self._gripper_known = False
        self.wrist_release_supported = False
        self.motion_error = ""
        self._clear_move()
        self._buf = b""

    def _lost(self, error):
        if self.ser is not None:
            try:
                self.ser.write(b"!")
            except OSError:
                pass
        self._clear_attachment()
        self.connection_error = str(error)
        self.status = f"Arduino communication failed · {error}"

    def send(self, angle):
        if not self.connected:
            return True  # Preview the gripper target in simulation.
        if not self.motion_enabled:
            return False
        angle = self.limit_angle(angle)
        if angle == self.acknowledged_pose[5]:
            return True
        return self._send_move(f"J 5 {self._wire_angle(angle)}", (*self.acknowledged_pose[:5], angle))

    def send_arm(self, joints, grip_target=None):
        if not self.arm_enabled or self.motion_error:
            return False
        grip = self.acknowledged_pose[5]
        if self.motion_enabled and grip_target is not None:
            grip = self.limit_angle(grip_target)
        pose = (*joints, grip)
        changed = [i for i, (before, after) in enumerate(zip(self.acknowledged_pose, pose)) if before != after]
        if not changed:
            return False
        if len(changed) == 1:
            joint = changed[0]
            command = f"J {joint} {self._wire_angle(pose[joint])}"
        else:
            command = "A " + " ".join(self._wire_angle(angle) for angle in pose)
        return self._send_move(command, pose)

    def _send_move(self, command, pose):
        with self._lock:
            if not self.connected or self.busy or self.motion_error:
                return False
            try:
                self._apply_speed()
                self.ser.write((command + "\n").encode())
                self._pending_pose = pose
                self._move_deadline = time.monotonic() + 6.0
                return True
            except (OSError, ValueError) as error:
                self._lost(error)
                return False

    def _clear_move(self):
        self._move_deadline = None
        self._pending_pose = None

    def poll(self):
        with self._lock:
            if not self.connected:
                return
            try:
                for line in self._replies():
                    self.last_reply = line
                    if line == "OK" and self.busy:
                        self.acknowledged_pose = self._pending_pose
                        self._clear_move()
                    elif self.busy and line.startswith(("ERR load", "ERR range", "ERR not_enabled")):
                        self._clear_move()
                        self.motion_error = f"Mega refused the move · {line}"
                    elif self._enabled_joints:
                        raise ValueError(f"Unexpected Mega move reply: {line}")
                if self._move_deadline is not None and time.monotonic() >= self._move_deadline:
                    raise TimeoutError("Mega did not acknowledge the servo move")
            except (OSError, ValueError) as error:
                self._lost(error)


# --------------------------------------------------------------------------- controller
@dataclass
class Settings:
    open_angle: int = 150
    closed_angle: int = 60
    smoothing: float = 0.3  # EMA factor 0..1 (lower = smoother)
    deadband: int = 2  # min angle change (deg) before sending
    max_rate: float = 30.0  # max commands per second
    motion_speed: int = 45  # Mega servo speed in degrees per second

    LIMITS = {
        "open_angle": (0, 180, int),
        "closed_angle": (0, 180, int),
        "smoothing": (0.01, 1.0, float),
        "deadband": (0, 20, int),
        "max_rate": (1.0, 100.0, float),
        "motion_speed": (20, 60, int),
    }

    def update(self, **values) -> None:
        for k, v in values.items():
            if k not in self.LIMITS:
                raise ValueError(f"unknown setting {k!r}")
            lo, hi, typ = self.LIMITS[k]
            setattr(self, k, typ(min(hi, max(lo, typ(v)))))


class Controller:
    """Convert hand gestures to joint targets. One camera thread calls process()."""

    MODES = ("hand", "manual", "arrows", "paused")
    BASE_STEP = 3
    SHOULDER_STEP = 1
    ELBOW_STEP = 2

    def __init__(self, gripper: MegaGripper, directory: Path, arm_safety):
        self.lock = threading.RLock()
        self.landmarker = None
        self.model_path = directory / "hand_landmarker.task"
        self.calib_path = directory / "calibration.json"
        self.gripper = gripper
        self.arm_safety = arm_safety
        self.mapping = PalmMapping()
        self.settings = Settings()
        self.update_settings()
        self.calib = load_calib(self.calib_path)
        self.mode = "hand"
        self.manual_angle = self.settings.open_angle
        self.openness = 1.0  # start open
        self.ratio = 0.0
        self.hand_seen = False
        self.landmarks = None  # normalized image landmarks of the current frame
        self.sent_angle: int | None = None
        self._last_send = 0.0
        self.arm_target = None
        self._t0 = time.monotonic()
        self._last_ts = -1
        self._last_frame_t = None
        self.fps = 0.0

    # -- mapping
    def angle_for(self, openness: float) -> int:
        s = self.settings
        return round(s.closed_angle + openness * (s.open_angle - s.closed_angle))

    @property
    def target_angle(self) -> int:
        return self.manual_angle if self.mode == "manual" else self.angle_for(self.openness)

    # -- per frame
    def process(self, frame_bgr) -> None:
        import mediapipe as mp

        now = time.monotonic()
        ts = max(int((now - self._t0) * 1000), self._last_ts + 1)  # strictly increasing
        self._last_ts = ts
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        result = self.landmarker.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), ts)

        with self.lock:
            self.gripper.poll()
            if self._last_frame_t is not None:
                dt = now - self._last_frame_t
                if dt > 0:
                    self.fps += 0.1 * (1.0 / dt - self.fps)
            self._last_frame_t = now

            self.hand_seen = bool(result.hand_world_landmarks)
            self.landmarks = result.hand_landmarks[0] if result.hand_landmarks else None
            palm = None
            if self.hand_seen:
                self.ratio = hand_ratio(result.hand_world_landmarks[0])
                target = ratio_to_openness(self.ratio, self.calib)
                self.openness += self.settings.smoothing * (target - self.openness)
                if self.mapping and self.landmarks:
                    palm = palm_position(self.landmarks)
            self._update_arm_target(palm, now)
            self._maybe_send(now)

    def _update_arm_target(self, palm, now):
        if not self.gripper.arm_enabled:
            self.arm_target = None
            return
        if self.gripper.motion_error:
            self.hold_arm(self.gripper.motion_error)
            return
        if self.mode == "arrows":
            return  # Arrow commands set their own target, independently of the camera.
        if self.mode != "hand":
            return
        if palm is None:
            self.mapping.missing(now)
            self.arm_target = None
            return
        if not self.mapping.anchor and self.gripper.busy:
            return  # The reference must be based on the final acknowledged pose.
        pose = self.gripper.acknowledged_pose[:5]
        self.arm_target = self.mapping.target(palm, now, pose[:3],
                                              self.arm_safety.base_limits(),
                                              self.arm_safety.lift_endpoints())

    def camera_lost(self):
        with self.lock:
            self.gripper.poll()
            self.hand_seen = False
            self.landmarks = None
            now = time.monotonic()
            self._update_arm_target(None, now)
            if self.mode == "manual":
                self._maybe_send(now)

    def _maybe_send(self, now: float) -> None:
        if self.mode in ("paused", "arrows") or (self.mode == "hand" and not self.hand_seen):
            return
        if now - self._last_send < 1.0 / self.settings.max_rate:
            return
        if self.gripper.busy:
            return
        angle = self.target_angle
        threshold = max(1, self.settings.deadband) if self.mode == "hand" else 1
        grip_due = self.sent_angle is None or abs(angle - self.sent_angle) >= threshold
        if self.mode == "hand" and self.arm_target is not None:
            try:
                if self._move_arm(*self.arm_target, grip=angle if grip_due else None, deadband=.5):
                    if grip_due and self.gripper.motion_enabled:
                        self.sent_angle = angle
                    self._last_send = now
                    return
            except ValueError as error:
                self.mapping.status = f"Holding · {error}"
        if grip_due and self.gripper.send(angle):
            self.sent_angle = angle
            self._last_send = now

    def _move_arm(self, base, shoulder, elbow, *, grip=None, deadband=0):
        held = self.gripper.acknowledged_pose[:5]
        pose = list(held)
        base_delta = base - held[0]
        if abs(base_delta) > deadband:
            pose[0] = round(held[0] + min(self.BASE_STEP, max(-self.BASE_STEP, base_delta)), 2)
        shoulder_delta = shoulder - held[1]
        elbow_delta = elbow - held[2]
        lift_at_edge = (shoulder, elbow) in self.arm_safety.lift_endpoints()
        if lift_at_edge or max(abs(shoulder_delta), abs(elbow_delta)) > deadband:
            divisor = max(1, abs(shoulder_delta) / self.SHOULDER_STEP, abs(elbow_delta) / self.ELBOW_STEP)
            pose[1] = round(held[1] + shoulder_delta / divisor, 2)
            pose[2] = round(held[2] + elbow_delta / divisor, 2)
        if tuple(pose) == held:
            return False
        self.arm_safety.validate((held, tuple((a + b) / 2 for a, b in zip(held, pose)), pose))
        lift_direction = (pose[1] - held[1]) - (pose[2] - held[2])
        if abs(lift_direction) >= .75:
            self.gripper.set_wrist_hold(lift_direction > 0)
        return self.gripper.send_arm(pose, grip)

    # -- commands
    def calibrate(self, which: str) -> bool:
        with self.lock:
            if which == "reset":
                self.calib = dict(DEFAULT_CALIB)
            elif which in ("open", "closed"):
                if not self.hand_seen:
                    return False
                self.calib[which] = self.ratio
            else:
                raise ValueError(which)
            self.calib_path.parent.mkdir(parents=True, exist_ok=True)
            partial = self.calib_path.with_suffix(".tmp")
            partial.write_text(json.dumps(self.calib, indent=2))
            partial.replace(self.calib_path)
            print(f"Calibration: {self.calib}")
            return True

    def set_mode(self, mode: str) -> None:
        if mode not in self.MODES:
            raise ValueError(mode)
        with self.lock:
            if mode == "manual" and self.mode != "manual":
                self.manual_angle = self.target_angle  # no jump when switching
            self.mode = mode
            self.sent_angle = None  # force a fresh send
            status = "Holding · ready for an arrow" if mode == "arrows" else "Holding · palm reference cleared"
            self.hold_arm(status)

    def jog(self, horizontal: int, vertical: int) -> None:
        if (any(type(value) is not int or value not in (-1, 0, 1) for value in (horizontal, vertical))
                or (horizontal == 0 and vertical == 0)):
            raise ValueError("Choose a horizontal or vertical arrow")
        with self.lock:
            if self.mode != "arrows" or not self.gripper.arm_enabled:
                raise ValueError("Open Arrow Control and enable arm motion first")
            self.gripper.poll()
            if not self.gripper.arm_enabled or self.gripper.motion_error:
                raise ValueError(self.gripper.motion_error or self.gripper.status)
            if self.gripper.busy:
                return  # Keep at most one short move in flight.

            pose = self.gripper.acknowledged_pose[:5]
            base_limits = self.arm_safety.base_limits()
            base = self._jog_axis(pose[0], horizontal, self.BASE_STEP, base_limits)
            lift = self.arm_safety.lift_endpoints()[int(vertical < 0)] if vertical else pose[1:3]
            if self._move_arm(base, *lift):
                self.mapping.status = "Arrow move sent"
            else:
                self.mapping.status = "Holding · joint limit"

    @staticmethod
    def _jog_axis(angle, direction, step, limits):
        low, high = limits
        if direction > 0 and angle < high:
            return min(high, angle + step)
        if direction < 0 and angle > low:
            return max(low, angle - step)
        return angle

    def set_manual_angle(self, angle: int) -> None:
        with self.lock:
            self.manual_angle = self.gripper.limit_angle(int(angle))

    def update_settings(self, **values) -> None:
        with self.lock:
            self.settings.update(**values)
            self.settings.open_angle = self.gripper.limit_angle(self.settings.open_angle)
            self.settings.closed_angle = self.gripper.limit_angle(self.settings.closed_angle)
            self.gripper.motion_speed = self.settings.motion_speed

    def set_steering_direction(self, inverted: bool) -> None:
        with self.lock:
            self.mapping.inverted = inverted
            self.hold_arm("Holding · set a new palm reference")

    def enable_arm_control(self):
        with self.lock:
            if not self.gripper.arm_enabled:
                pose = self.gripper.held_pose()
                self.arm_safety.validate(pose[:5])
                self.gripper.enable_arm(pose)
            self.gripper.motion_error = ""
            status = ("Holding · ready for an arrow" if self.mode == "arrows"
                      else "Hold your palm near the middle to start")
            self.hold_arm(status)

    def hold_arm(self, status):
        with self.lock:
            self.mapping.reset()
            self.mapping.status = status
            self.arm_target = None

    def _arm_state(self):
        return {
            "available": True,
            "enabled": self.gripper.arm_enabled,
            "status": (self.gripper.motion_error or self.mapping.status
                       if self.gripper.arm_enabled else "Arm motion disabled"),
            "can_resume": bool(self.gripper.motion_error and self.gripper.arm_enabled),
            "inverted": self.mapping.inverted,
            "shoulder": round(self.gripper.acknowledged_pose[1], 1),
            "elbow": round(self.gripper.acknowledged_pose[2], 1),
            "wrist_roll": {
                "release_supported": self.gripper.wrist_release_supported,
                "held": self.gripper.wrist_held,
            },
        }

    def _base_state(self):
        model = self.arm_safety.model
        servo = self.gripper.acknowledged_pose[0]
        angles = [servo, *self.arm_safety.base_limits()]
        angle, first, last = [round(float((value - model.zero[0]) * model.direction[0] + model.offset[0]), 1)
                              for value in angles]
        return {
            "angle": angle,
            "servo": round(servo, 2),
            "station270": round(servo * 1.5, 2),
            "limits": sorted((first, last)),
        }

    def snapshot(self) -> dict:
        with self.lock:
            g = self.gripper
            return {
                "t": time.time(),
                "mode": self.mode,
                "base_rotation": self._base_state(),
                "hand_seen": self.hand_seen,
                "openness": round(self.openness, 4),
                "ratio": round(self.ratio, 4),
                "angle": self.target_angle,
                "sent_angle": self.sent_angle,
                "manual_angle": self.manual_angle,
                "calib": dict(self.calib),
                "settings": asdict(self.settings),
                "fps": round(self.fps, 1),
                "arm": self._arm_state(),
                "serial": {
                    "connected": g.connected,
                    "port": g.port,
                    "protocol": g.protocol,
                    "motion_enabled": g.motion_enabled,
                    "angle_limits": g.angle_limits,
                    "status": g.status,
                    "last_reply": g.last_reply,
                },
            }

    def prepare_camera(self) -> None:
        if self.landmarker is None:
            try:
                self.landmarker = make_landmarker(self.model_path)
            except ImportError as error:
                raise ValueError("Install the station requirements to use the tracking camera.") from error

    def close(self) -> None:
        if self.landmarker is not None:
            self.landmarker.close()


# --------------------------------------------------------------------------- drawing
def draw_skeleton(frame, lm_img) -> None:
    if lm_img is None:
        return
    h, w = frame.shape[:2]
    pts = [(int(p.x * w), int(p.y * h)) for p in lm_img]
    for a, b in HAND_CONNECTIONS:
        cv2.line(frame, pts[a], pts[b], (255, 255, 255), 2, cv2.LINE_AA)
    for i, p in enumerate(pts):
        cv2.circle(frame, p, 5 if i in FINGERTIPS else 3, (0, 200, 255), -1, cv2.LINE_AA)


def list_cameras() -> list[dict]:
    """Available cameras as [{"index", "name", "device"}]."""
    cams = []
    base = Path("/sys/class/video4linux")
    if base.is_dir():  # Linux: read names, skip metadata-only nodes
        def num(p):
            return int(p.name[5:]) if p.name[5:].isdigit() else 10**6

        for d in sorted(base.glob("video*"), key=num):
            if num(d) == 10**6:
                continue
            try:
                if (d / "index").read_text().strip() != "0":
                    continue  # secondary node of the same camera (metadata)
            except OSError:
                pass
            try:
                raw = (d / "name").read_text().strip()
            except OSError:
                raw = d.name
            name = raw.split(":")[0].replace("_", " ").strip() or raw
            cams.append({"index": num(d), "name": name, "device": f"/dev/{d.name}"})
        return cams
    for i in range(5):  # other OSes: probe the first few indices
        cap = cv2.VideoCapture(i)
        if cap.isOpened():
            cams.append({"index": i, "name": f"Camera {i}", "device": str(i)})
        cap.release()
    return cams


def open_camera(index: int):
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        cap.release()
        return None
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    return cap
