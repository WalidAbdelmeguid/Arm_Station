"""Authoritative state, motion scheduling, and persistence for one local station."""
import asyncio
from dataclasses import dataclass
from pathlib import Path
from threading import Event
import time
from uuid import uuid4

import numpy as np

from robotics_arm.paths import REPO_ROOT
from robotics_arm.planning.kinematics import inverse_batch, load_geometry
from robotics_arm.planning.trajectory import trajectory

from .hardware import ArduinoArm
from .model import Configuration, Model, original_configuration
from .recordings import (Recording, make_waypoint, original_waypoints, plan_trajectory,
                         read_json, timestamp, write_json)
from .vision import Vision, load_shape_recording, plan_shape

WATCHDOG_SECONDS = 1.5
KEYS = {
    "a": (0, 1), "d": (0, -1), "w": (1, 1), "s": (1, -1),
    "r": (2, -1), "f": (2, 1), "z": (3, 1), "c": (3, -1),
    "u": (4, 1), "j": (4, -1),
}
CARTESIAN_KEYS = {"x+": "ArrowUp", "x-": "ArrowDown", "y+": "ArrowLeft",
                  "y-": "ArrowRight", "z+": "PageUp", "z-": "PageDown"}
AXES = {"x+": (0, 1), "x-": (0, -1), "y+": (1, 1), "y-": (1, -1), "z+": (2, 1), "z-": (2, -1)}
SHORTCUTS = {"record": "p", "play": "t", "pause": "k", "stop": " ", "home": "h"}
COMMANDS = {
    "connection", "enable", "settings", "jog", "step", "move", "home",
    "config_apply", "config_save", "config_load", "config_restore", "calibration_reset", "paper_preview",
    "record", "waypoint_edit", "waypoint_delete", "waypoint_duplicate", "waypoint_reorder",
    "waypoint_clear", "preview", "play", "pause", "resume", "restart", "goto",
    "save_recording", "load_recording", "rename_recording", "delete_recording",
    "import_recording", "fault", "vision_confirm",
}


@dataclass
class Motion:
    start: np.ndarray
    target: np.ndarray
    started: float
    duration: float
    cancel: Event
    task: asyncio.Task | None = None


class Station:
    def __init__(self, directory=REPO_ROOT / "data" / "station", clock=time.monotonic,
                 *, default_configuration=None):
        self.clock = clock
        self.directory = Path(directory)
        self.project = load_geometry()
        self.original = original_configuration(self.project)
        raw_config = read_json(self.directory / "configuration.json", None)
        if raw_config is None and default_configuration is not None:
            raw_config = read_json(default_configuration, None)
        self.model = Model(Configuration.model_validate(raw_config) if raw_config else self.original,
                           self.project, simulation=True)
        self.configuration_revision = 0
        self.q = self.model.home.copy()
        self.commanded = self.q.copy()
        self.mode = "simulation"
        self.device = None
        self.tracking = None
        self.baud = None
        self.gripper_enabled = False
        self.motion_task = None
        self.simulation_connected = True
        self.enabled = True
        self.port = None
        self.message = ""
        self.message_level = "info"
        self.client_times = {}
        self.owner = None
        self.motion = None
        self.jog = None
        self.lock = asyncio.Lock()
        self.last_check = self.clock()
        self.health = None
        self.transition_cancel = Event()
        self.settings = {"mode": "joint", "step_deg": 1, "step_cm": 0.25, "speed_deg": 15,
                         "speed_cm": 1, "interpolation": "joint", "rate": 1, "loop": False,
                         "shortcuts": SHORTCUTS.copy(), "cartesian_keys": CARTESIAN_KEYS.copy()}
        self.waypoints = original_waypoints(Model(self.original, self.project))
        self.recordings = [Recording.model_validate(row)
                           for row in read_json(self.directory / "trajectories.json", [])]
        self.selected = None
        self.preview = None
        self.segments = []
        self.planned = []
        self.executed = []
        self.phase = "idle"
        self.active = -1
        self.segment = 0
        self.dwell_until = 0
        self.paused_dwell = 0
        self.sequence = 0
        self.plan_dirty = True
        self.vision = Vision()
        self.vision_shape = None

    @property
    def connected(self):
        if self.mode == "simulation":
            return self.simulation_connected
        return self.device is not None

    @property
    def tracking_has_control(self):
        return bool(self.device and self.tracking and self.tracking.client)

    async def yield_to_tracking(self):
        if self.motion or self.jog or self.phase == "playing":
            raise ValueError("Stop or pause drawing motion before opening Hand Tracking.")
        if self.device:
            self.enabled = False
            self.owner = None
            self.phase = "idle"
            pending = [task for task in (self.motion_task, self.health) if task is not None]
            self.motion_task = self.health = None
            await asyncio.gather(*pending, return_exceptions=True)

    async def update_hardware_pose(self):
        servos, grip, enabled = await asyncio.to_thread(self.device.status)
        self.device.gripper = grip
        self.gripper_enabled = enabled[-1] == "1"
        self.q = np.asarray(servos)
        self.commanded = self.q.copy()

    def note(self, message, level="info"):
        self.message, self.message_level = message, level

    def connect_client(self):
        client = uuid4().hex
        self.client_times[client] = self.clock()
        return client

    async def disconnect_client(self, client):
        self.client_times.pop(client, None)
        if self.owner == client:
            await self.stop("Client disconnected. Motion disabled.")

    async def dispatch(self, client, action, payload):
        self.client_times[client] = self.clock()
        if action == "heartbeat":
            return
        if action == "jog_stop":
            self.jog = None
            return
        if action == "stop":
            await self.stop("Software stop requested.")
            return
        if action not in COMMANDS or not isinstance(payload, dict):
            raise ValueError("Unknown station command.")
        async with self.lock:
            await getattr(self, f"do_{action}")(client, payload)

    async def stop(self, reason):
        self.transition_cancel.set()
        if self.motion:
            self.motion.cancel.set()
        self.motion = None
        self.jog = None
        self.enabled = False
        self.owner = None
        self.phase = "stopped"
        self.dwell_until = 0
        self.paused_dwell = 0
        device = self.device
        if device:
            try:
                stopped = self.tracking_has_control and await asyncio.to_thread(self.tracking.stop_motion)
                if not stopped:
                    await asyncio.to_thread(device.stop)
                self.gripper_enabled = False
            except OSError as error:
                await self.serial_failure(error)
                return
        self.note(reason, "warning")

    async def serial_failure(self, error):
        device, self.device = self.device, None
        self.port = self.baud = None
        self.gripper_enabled = False
        if self.motion:
            self.motion.cancel.set()
        self.motion = None
        self.health = None
        self.enabled = False
        self.jog = None
        self.owner = None
        self.phase = "stopped"
        if self.tracking and self.tracking.camera:
            await asyncio.to_thread(self.tracking.detach)
        if device:
            try:
                await asyncio.to_thread(device.close)
            except OSError:
                pass
        self.note(f"Serial communication failed. {error}", "error")

    def require_motion(self, client):
        if self.tracking_has_control:
            raise ValueError("Switch to Drawing to use drawing motion.")
        if not self.connected or not self.enabled:
            raise ValueError("Connect and enable motion first.")
        if self.owner and self.owner != client:
            raise ValueError("Motion is controlled by another open station tab.")
        self.owner = client
        self.preview = None

    def require_idle(self):
        if self.motion or self.jog or self.phase in ("playing", "paused"):
            raise ValueError("Stop the current motion before starting another operation.")

    def start_motion(self, target, speed):
        physical = self.mode == "hardware"
        if physical:
            target = np.round(target, 2)
        sample = trajectory([self.q, target], smooth=False, max_step=1)
        self.model.validate_motion(sample, physical)
        duration = self.model.duration(self.q, target, speed)
        cancel = Event()
        task = None
        if physical:
            task = asyncio.create_task(asyncio.to_thread(self.device.move, self.q.copy(), target, duration, cancel))
            task.add_done_callback(lambda result: result.exception() if not result.cancelled() else None)
            self.motion_task = task
        self.commanded = np.asarray(target)
        self.motion = Motion(self.q.copy(), self.commanded.copy(), self.clock(), duration, cancel, task)
        self.plan_dirty = self.phase not in ("playing", "paused")

    async def tick(self):
        now = self.clock()
        if self.tracking_has_control:
            error = self.tracking.controller.gripper.connection_error
            if error and not self.lock.locked():
                async with self.lock:
                    await self.serial_failure(error)
            return
        if self.owner and now - self.client_times.get(self.owner, 0) > WATCHDOG_SECONDS:
            await self.stop("Communication watchdog expired. Motion disabled.")
            return
        if self.motion:
            move = self.motion
            fraction = min(1, (now - move.started) / move.duration)
            blend = (1 - np.cos(np.pi * fraction)) / 2
            self.q = move.start + blend * (move.target - move.start)
            if self.phase == "playing":
                self.executed.append(self.model.evaluate(self.q)[-1][:3, 3].tolist())
                if len(self.executed) > 1600:
                    self.executed = self.executed[-1200:]
            if move.task and move.task.done() and move.task.exception():
                await self.serial_failure(move.task.exception())
                return
            if fraction >= 1 and (move.task is None or move.task.done()):
                self.motion = None
                if self.phase in ("playing", "paused"):
                    self.segment += 1
                    dwell = self.segments[self.segment - 1].dwell
                    if self.phase == "paused":
                        self.paused_dwell = dwell
                    else:
                        self.dwell_until = now + dwell
        if self.motion is None and self.enabled:
            if self.jog:
                try:
                    self.step(self.jog)
                except ValueError as error:
                    self.jog = None
                    self.note(str(error), "warning")
            elif self.phase == "playing" and now >= self.dwell_until:
                if self.segment == len(self.segments):
                    if self.settings["loop"] and self.vision_shape is None:
                        self.segments, self.planned = self.make_plan()
                        self.segment, self.executed = 0, []
                    else:
                        self.phase = "complete"
                        self.plan_dirty = False
                if self.phase == "playing":
                    segment = self.segments[self.segment]
                    self.active = segment.waypoint if self.vision_shape is None else -1
                    self.start_motion(segment.target, segment.speed)
        if self.mode == "hardware" and self.device:
            if self.health and self.health.done():
                check, self.health = self.health, None
                try:
                    servos, _, enabled = check.result()
                    if not self.motion:
                        self.q = np.asarray(servos)
                        self.commanded = self.q.copy()
                    if (enabled[-1] == "1") != self.gripper_enabled or (self.enabled and enabled[:5] != "11111"
                                              and not self.lock.locked()):
                        await self.stop("Arduino reported an unexpected enable state.")
                except (OSError, ValueError, TimeoutError) as error:
                    await self.serial_failure(error)
            if not (self.motion or self.health or self.lock.locked()) and now - self.last_check > 1:
                self.health = asyncio.create_task(asyncio.to_thread(self.device.status))
                self.last_check = now

    def snapshot(self):
        self.sequence += 1
        count = len(self.segments)
        elapsed_segment = (min(1, (self.clock() - self.motion.started) / self.motion.duration)
                           if self.motion and self.phase in ("playing", "paused") else 0)
        remaining = sum(segment.duration + segment.dwell for segment in self.segments[self.segment:])
        if self.motion and self.phase in ("playing", "paused"):
            remaining -= elapsed_segment * self.motion.duration
        if self.phase in ("playing", "paused"):
            remaining += max(0, self.dwell_until - self.clock()) + self.paused_dwell
        return dict(
            sequence=self.sequence, timestamp=timestamp(), mode=self.mode, port=self.port,
            connected=self.connected, enabled=self.enabled,
            moving=bool(self.motion), jogging=bool(self.jog), phase=self.phase,
            vision_shape=self.vision_shape,
            servos=self.q.tolist(), commanded=self.commanded.tolist(), measured=None,
            motion_bounds=self.model.motion_bounds(self.mode == "hardware").tolist(),
            tcp_waypoint_edit=True,
            servo_command_scale=1.5 if self.mode == "simulation" or getattr(self.device, "command_scale", 1) == 1.5 else 1,
            state_kind="simulated" if self.mode == "simulation" else "commanded estimate",
            model=self.model.telemetry(self.q), configuration=self.model.config.model_dump(),
            configuration_revision=self.configuration_revision, configuration_id=self.model.config.fingerprint(),
            settings=self.settings, waypoints=[point.model_dump() for point in self.waypoints],
            selected=self.selected, preview=self.preview, active=self.active,
            planned=self.planned[::max(1, len(self.planned) // 900)],
            executed=self.executed[::max(1, len(self.executed) // 400)],
            playback_progress=min(1, (self.segment + elapsed_segment) / count) if count else 0,
            estimated_seconds=max(0, remaining) if self.phase in ("playing", "paused") else 0,
            message=self.message, message_level=self.message_level,
            recordings=[dict(id=r.id, name=r.name, count=len(r.waypoints), timestamp=r.timestamp)
                        for r in self.recordings],
        )

    async def do_connection(self, client, payload):
        mode = payload.get("mode")
        if mode not in ("simulation", "hardware", "disconnect"):
            raise ValueError("Unknown connection mode.")
        if mode == "hardware":
            port = str(payload.get("port", "")).strip()
            baud = int(payload.get("baud", 115200))
            if not port or not 1200 <= baud <= 2_000_000:
                raise ValueError("Select a serial port and a valid baud rate.")
            if self.device and (port, baud) == (self.port, self.baud):
                return
        await self.stop("Connection changed. Motion disabled.")
        if self.tracking and self.tracking.camera:
            await asyncio.to_thread(self.tracking.detach)
        pending = [task for task in (self.motion_task, self.health) if task is not None]
        await asyncio.gather(*pending, return_exceptions=True)
        self.motion_task = self.health = None
        self.preview = None
        if self.device:
            old_device, self.device = self.device, None
            try:
                await asyncio.to_thread(old_device.close)
            except OSError as error:
                self.note(str(error), "warning")
        self.mode = self.mode if mode == "disconnect" else mode
        self.model = Model(self.model.config, self.project, simulation=self.mode == "simulation")
        self.simulation_connected = mode == "simulation"
        self.port = self.baud = None
        if mode == "simulation":
            self.note("Simulation connected. Enable motion to continue.")
        if mode == "hardware":
            try:
                self.device = await asyncio.to_thread(ArduinoArm, port, baud)
                self.port, self.baud = port, baud
                await self.update_hardware_pose()
                if self.tracking_has_control:
                    await asyncio.to_thread(self.tracking.attach, self.device, self.port)
            except (OSError, ValueError, TimeoutError) as error:
                await self.serial_failure(error)
                raise ValueError(self.message) from error
            self.note("Arduino connected. Check the held pose before enabling motion.")

    async def do_enable(self, client, payload):
        if not payload.get("enabled"):
            await self.stop("Motion disabled.")
            return
        if self.tracking_has_control:
            raise ValueError("Switch to Drawing to enable drawing motion.")
        if not self.connected:
            raise ValueError("Connect before enabling motion.")
        self.model.validate_motion(self.q, self.mode == "hardware")
        self.transition_cancel = Event()
        self.owner = client
        if self.mode == "hardware":
            try:
                await asyncio.to_thread(self.device.enable, self.q, self.transition_cancel)
            except (OSError, ValueError) as error:
                await self.serial_failure(error)
                return
        if not self.transition_cancel.is_set():
            self.enabled = True
            self.phase = "idle"
            self.note("Motion enabled.")

    async def do_settings(self, client, payload):
        updated = dict(self.settings)
        ranges = {"step_deg": (0.05, 10), "step_cm": (0.05, 3),
                  "speed_deg": (1, 120), "speed_cm": (0.05, 15), "rate": (0.2, 2)}
        for key, value in payload.items():
            if key in ranges:
                number = float(value)
                lo, hi = ranges[key]
                if not lo <= number <= hi:
                    raise ValueError(f"{key} must be between {lo} and {hi}.")
                updated[key] = number
            elif key in ("mode", "interpolation") and value in ("joint", "cartesian"):
                updated[key] = value
            elif key == "loop" and isinstance(value, bool):
                updated[key] = value
            elif (key in ("shortcuts", "cartesian_keys") and isinstance(value, dict)
                  and value.keys() == updated[key].keys()
                  and all(isinstance(binding, str) and 1 <= len(binding) <= 24 for binding in value.values())):
                updated[key] = value
            else:
                raise ValueError("Invalid motion setting.")
        shortcuts = set(updated["shortcuts"].values())
        cartesian_keys = set(updated["cartesian_keys"].values())
        if (len(shortcuts) != len(SHORTCUTS) or len(cartesian_keys) != len(CARTESIAN_KEYS)
                or shortcuts.intersection(KEYS.keys() | cartesian_keys)):
            raise ValueError("Shortcuts must be distinct and action keys cannot replace movement keys.")
        if updated["rate"] != self.settings["rate"] and self.phase in ("playing", "paused"):
            prior = self.motion.target if self.motion else self.q
            for segment in self.segments[self.segment + int(bool(self.motion)):]:
                segment.speed = max(1, self.waypoints[segment.waypoint].speed * updated["rate"])
                segment.duration = self.model.duration(prior, segment.target, segment.speed)
                prior = segment.target
        self.settings = updated
        self.plan_dirty = True

    def step(self, key):
        cartesian = self.settings["mode"] == "cartesian"
        mapping = {binding: AXES[axis] for axis, binding in self.settings["cartesian_keys"].items()} if cartesian else KEYS
        if key not in mapping:
            raise ValueError("Choose a movement key for the active mode.")
        index, direction = mapping[key]
        if cartesian:
            pose = self.model.evaluate(self.q)[-1]
            point = pose[:3, 3].copy()
            point[index] += self.settings["step_cm"] * direction
            target = self.model.inverse(point, self.q, self.model.pen_direction(pose))
            time_to_target = self.settings["step_cm"] / self.settings["speed_cm"]
            speed = max(1, min(120, np.max(np.abs(target - self.q)) * np.pi / 2 / time_to_target))
        else:
            target = self.q.copy()
            lo, hi = self.model.motion_bounds(self.mode == "hardware")[index]
            target[index] = np.clip(target[index] + direction * self.settings["step_deg"], lo, hi)
            if abs(target[index] - self.q[index]) < 1e-6:
                raise ValueError("Joint limit reached.")
            speed = self.settings["speed_deg"]
        self.start_motion(target, speed)

    async def do_jog(self, client, payload):
        self.require_idle()
        self.require_motion(client)
        key = payload.get("key")
        self.step(key)
        self.jog = key

    async def do_step(self, client, payload):
        self.require_idle()
        self.require_motion(client)
        self.step(payload.get("key"))

    async def do_move(self, client, payload):
        self.require_idle()
        self.require_motion(client)
        target = self.model.validate_motion(payload["servos"], self.mode == "hardware")
        self.start_motion(target, self.settings["speed_deg"])

    async def do_home(self, client, payload):
        await self.do_move(client, {"servos": self.model.home})

    def show_calibration_reference(self):
        reference = self.model.upright_reference()
        self.selected = None
        self.preview = {**self.model.telemetry(reference), "kind": "calibration"}

    async def do_calibration_reset(self, client, payload):
        self.require_idle()
        if not self.connected:
            raise ValueError("Connect before opening the calibration reference.")
        if self.mode == "simulation":
            if self.preview and self.preview.get("kind") == "calibration":
                self.preview = None
            else:
                self.show_calibration_reference()
            return

        target = self.model.upright_reference()
        try:
            self.model.validate_motion(target, physical=True)
        except ValueError as error:
            raise ValueError(f"Upright calibration reference is outside the hardware envelope. {error}") from error
        self.require_motion(client)
        self.start_motion(target, min(10, self.settings["speed_deg"]))

    async def do_paper_preview(self, client, payload):
        self.require_idle()
        if self.preview and self.preview.get("kind") == "paper":
            self.preview = None
            return
        paper = self.model.config.paper
        points = [[paper.x_cm, paper.y_cm, paper.z_cm + 1],
                  [paper.x_cm, paper.y_cm, paper.z_cm]]
        geometry = self.model.analytic_geometry
        try:
            if geometry is not None:
                poses = np.insert(inverse_batch(geometry, points, pen_angle=180), 3,
                                  self.model.zero[3], axis=1)
            else:
                lift = self.model.inverse(points[0], self.q, [0, 0, -1])
                poses = [lift, self.model.inverse(points[1], lift, [0, 0, -1])]
            self.model.validate_motion(trajectory(poses, smooth=False, max_step=1), self.mode == "hardware")
        except ValueError as error:
            raise ValueError(f"Cannot preview vertical marker contact and a 1 cm lift here. {error}") from error
        self.selected = None
        self.preview = {**self.model.telemetry(poses[-1]), "kind": "paper"}

    def apply_config(self, configuration):
        self.require_idle()
        self.model = Model(configuration, self.project, simulation=self.mode == "simulation")
        self.configuration_revision += 1
        if self.preview and self.preview.get("kind") == "calibration":
            self.show_calibration_reference()
        else:
            self.preview = None
        self.plan_dirty = True
        self.note("Configuration applied.")

    async def do_config_apply(self, client, payload):
        self.apply_config(Configuration.model_validate(payload["configuration"]))

    async def do_config_save(self, client, payload):
        if "configuration" in payload:
            await self.do_config_apply(client, payload)
        write_json(self.directory / "configuration.json", self.model.config.model_dump())
        self.note("Configuration saved locally.")

    async def do_config_load(self, client, payload):
        data = read_json(self.directory / "configuration.json", None)
        if data is None:
            raise ValueError("No saved station configuration.")
        self.apply_config(Configuration.model_validate(data))

    async def do_config_restore(self, client, payload):
        self.apply_config(self.original)

    def point_index(self, point_id):
        for index, point in enumerate(self.waypoints):
            if point.id == point_id:
                return index
        raise ValueError("Waypoint not found.")

    async def do_record(self, client, payload):
        self.require_idle()
        name = str(payload.get("name") or f"Waypoint {len(self.waypoints) + 1}").strip()
        point = make_waypoint(self.model, self.q, name, speed=self.settings["speed_deg"])
        index = self.point_index(payload["after"]) + 1 if payload.get("after") else len(self.waypoints)
        if len(self.waypoints) >= 500:
            raise ValueError("A trajectory supports up to 500 waypoints.")
        self.waypoints.insert(index, point)
        self.selected, self.plan_dirty = point.id, True

    async def do_waypoint_edit(self, client, payload):
        self.require_idle()
        index = self.point_index(payload.get("id"))
        old = self.waypoints[index]
        if "target_tcp" in payload:
            values = self.model.inverse(payload["target_tcp"], old.servos)
        else:
            values = payload.get("servos", old.servos)
        self.model.validate_motion(values, self.mode == "hardware")
        self.waypoints[index] = make_waypoint(
            self.model, values, str(payload.get("name", old.name)).strip(), id=old.id,
            timestamp=old.timestamp, speed=payload.get("speed", old.speed), dwell=payload.get("dwell", old.dwell),
        )
        if self.preview and self.selected == old.id:
            self.preview = self.model.telemetry(values)
        self.plan_dirty = True

    async def do_waypoint_delete(self, client, payload):
        self.require_idle()
        self.waypoints.pop(self.point_index(payload.get("id")))
        self.selected, self.preview, self.plan_dirty = None, None, True

    async def do_waypoint_duplicate(self, client, payload):
        self.require_idle()
        if len(self.waypoints) >= 500:
            raise ValueError("A trajectory supports up to 500 waypoints.")
        index = self.point_index(payload.get("id"))
        old = self.waypoints[index]
        point = old.model_copy(update={"id": uuid4().hex, "name": old.name[:94] + " copy", "timestamp": timestamp()})
        self.waypoints.insert(index + 1, point)
        self.selected, self.plan_dirty = point.id, True

    async def do_waypoint_reorder(self, client, payload):
        self.require_idle()
        index, target = self.point_index(payload.get("id")), self.point_index(payload.get("target"))
        self.waypoints.insert(target, self.waypoints.pop(index))
        self.plan_dirty = True

    async def do_waypoint_clear(self, client, payload):
        self.require_idle()
        self.waypoints = []
        self.selected, self.preview, self.plan_dirty = None, None, True

    async def do_preview(self, client, payload):
        self.require_idle()
        point_id = payload.get("id")
        if not point_id or point_id == self.selected and self.preview:
            self.selected, self.preview = None, None
            return
        point = self.waypoints[self.point_index(point_id)]
        self.selected = point_id
        self.preview = self.model.telemetry(point.servos)

    def make_plan(self):
        return plan_trajectory(self.model, self.q.copy(), self.waypoints,
                               self.settings["interpolation"], self.settings["rate"], self.mode == "hardware")

    async def refresh_plan(self):
        if self.plan_dirty and not (self.motion or self.jog or self.phase in ("playing", "paused")):
            self.plan_dirty = False
            try:
                _, self.planned = self.make_plan()
            except ValueError:
                self.planned = []

    async def do_play(self, client, payload):
        self.require_idle()
        self.require_motion(client)
        if not self.waypoints:
            raise ValueError("Record a waypoint before playing.")
        if self.mode == "hardware" and any(p.configuration != self.model.config.fingerprint() for p in self.waypoints):
            raise ValueError("Waypoints were recorded with different geometry. Review and edit them before hardware playback.")
        plan = await asyncio.to_thread(self.make_plan)
        if not self.enabled or self.owner != client:
            return
        self.begin_playback(plan)

    async def do_vision_confirm(self, client, payload):
        self.require_idle()
        token = payload.get("token")
        shape = self.vision.confirmed_shape(token)
        waypoints = load_shape_recording(shape).waypoints
        if any(point.configuration != self.model.config.fingerprint() for point in waypoints):
            raise ValueError("Load the supplied arm-station-configuration.json in DH Configuration before drawing.")
        self.require_motion(client)
        plan = await asyncio.to_thread(plan_shape, self.model, self.q.copy(), shape, waypoints,
                                       self.mode == "hardware")
        if not self.enabled or self.owner != client:
            raise ValueError("Motion was stopped before the drawing started.")
        self.vision.pending.pop(token, None)
        self.begin_playback(plan, shape)

    def begin_playback(self, plan, vision_shape=None):
        self.segments, self.planned = plan
        self.vision_shape = vision_shape
        self.phase, self.segment, self.active = "playing", 0, -1
        self.executed, self.dwell_until, self.paused_dwell = [], 0, 0
        self.note("")

    async def do_pause(self, client, payload):
        if self.phase == "playing":
            self.phase = "paused"
            self.paused_dwell = max(0, self.dwell_until - self.clock())
            self.dwell_until = 0

    async def do_resume(self, client, payload):
        if self.phase == "paused":
            self.require_motion(client)
            self.phase = "playing"
            self.dwell_until = self.clock() + self.paused_dwell
            self.paused_dwell = 0

    async def do_restart(self, client, payload):
        if self.motion:
            raise ValueError("Pause and wait for the current segment to finish before restarting.")
        self.phase = "idle"
        await self.do_play(client, payload)

    async def do_goto(self, client, payload):
        self.require_idle()
        delta = payload.get("delta")
        if not self.waypoints or delta not in (-1, 1):
            raise ValueError("Choose a recorded waypoint.")
        index = max(0, min(len(self.waypoints) - 1, self.active + delta))
        point = self.waypoints[index]
        if self.mode == "hardware" and point.configuration != self.model.config.fingerprint():
            raise ValueError("Review this waypoint against the active configuration before moving.")
        await self.do_move(client, {"servos": point.servos})
        self.active = index

    def recording(self, recording_id):
        for recording in self.recordings:
            if recording.id == recording_id:
                return recording
        raise ValueError("Saved trajectory not found.")

    def persist_recordings(self):
        write_json(self.directory / "trajectories.json", [r.model_dump() for r in self.recordings])

    async def do_save_recording(self, client, payload):
        if not self.waypoints:
            raise ValueError("Record a waypoint before saving a trajectory.")
        self.recordings.append(Recording(name=str(payload.get("name", "")).strip(), waypoints=self.waypoints.copy()))
        self.persist_recordings()
        self.note("Trajectory saved locally.")

    async def do_load_recording(self, client, payload):
        self.require_idle()
        self.waypoints = self.recording(payload.get("id")).waypoints.copy()
        self.plan_dirty, self.selected, self.preview, self.active = True, None, None, -1

    async def do_rename_recording(self, client, payload):
        recording = self.recording(payload.get("id"))
        name = str(payload.get("name", "")).strip()
        if not 1 <= len(name) <= 100:
            raise ValueError("Enter a trajectory name of 1–100 characters.")
        recording.name = name
        self.persist_recordings()

    async def do_delete_recording(self, client, payload):
        self.recordings.remove(self.recording(payload.get("id")))
        self.persist_recordings()

    async def do_import_recording(self, client, payload):
        self.require_idle()
        data = payload["trajectory"]
        if "points" in data:
            points = data["points"]
            if len(points) > 500 or any(len(point) != 6 for point in points):
                raise ValueError("Legacy trajectories need up to 500 six-servo poses.")
            original = Model(self.original, self.project)
            imported = [
                make_waypoint(original, point[:5], f"Waypoint {index}")
                for index, point in enumerate(points, 1)
            ]
        else:
            imported = Recording.model_validate(data).waypoints
        if len({p.id for p in imported}) != len(imported):
            raise ValueError("Imported waypoint IDs must be unique.")
        self.waypoints = imported
        self.plan_dirty, self.selected, self.preview, self.active = True, None, None, -1

    async def do_fault(self, client, payload):
        if self.mode != "simulation":
            raise ValueError("Fault injection is available in simulation.")
        await self.stop("Simulated connection interrupted.")
        self.simulation_connected = False
        self.note("Simulated communication failure. Reconnect in Simulation mode.", "error")
