"""Station configuration and kinematics backed by the repository DH model."""
from copy import deepcopy
from hashlib import sha256
import json
import math
from typing import Literal

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, model_validator
from scipy.optimize import least_squares

from robotics_arm.planning import dh, kinematics
from robotics_arm.planning.trajectory import LIMITS

HOME = (90, 135, 90, 90, 90)  # firmware/arm_draw/arm_draw.ino
LABELS = ("Base yaw", "Shoulder pitch", "Elbow pitch", "Wrist roll", "Wrist pitch")
FIRMWARE_MAX_SPEED = 120
MODEL_TOLERANCE_CM = 0.03
LEGACY_BOUNDS = ((55, 135), (120, 150), (60, 140), (45, 135), (30, 135))


class Joint(BaseModel):
    model_config = ConfigDict(allow_inf_nan=False)
    name: str
    a: float
    alpha: float
    d: float
    offset: float
    zero: float = Field(ge=0, le=180)
    direction: Literal[-1, 1]
    servo_min: float = Field(ge=0, le=180)
    servo_max: float = Field(ge=0, le=180)
    joint_min: float
    joint_max: float
    home: float
    velocity: float = Field(ge=1, le=FIRMWARE_MAX_SPEED)
    acceleration: float = Field(gt=0, le=5000)

    @model_validator(mode="after")
    def valid_bounds(self):
        low, high = self.bounds
        if low >= high or not low <= self.home <= high:
            raise ValueError(f"{self.name} limits must overlap and contain its home servo angle")
        return self

    @property
    def bounds(self):
        joint_as_servo = sorted((self.zero + (self.joint_min - self.offset) * self.direction,
                                 self.zero + (self.joint_max - self.offset) * self.direction))
        if self.joint_min >= self.joint_max:
            return (1, 0)
        return max(self.servo_min, joint_as_servo[0]), min(self.servo_max, joint_as_servo[1])


class PaperPlacement(BaseModel):
    model_config = ConfigDict(allow_inf_nan=False)
    x_cm: float
    y_cm: float
    z_cm: float = Field(ge=0)


class Configuration(BaseModel):
    model_config = ConfigDict(allow_inf_nan=False)
    version: Literal[1, 2] = 2
    joints: list[Joint] = Field(min_length=5, max_length=5)
    tool_length_cm: float = Field(ge=0)
    pen_offset_deg: float
    pen_d_cm: float | None = Field(default=None, lt=0)
    floor_cm: float
    paper: PaperPlacement | None = None

    @model_validator(mode="after")
    def joint_order(self):
        if tuple(j.name for j in self.joints) != dh.JOINT_ORDER:
            raise ValueError("Keep the project's five joints in their original order.")
        if self.version == 1:
            for joint, (old_min, old_max) in zip(self.joints, LEGACY_BOUNDS):
                old_angles = sorted((servo - joint.zero) * joint.direction + joint.offset
                                    for servo in (old_min, old_max))
                if (joint.servo_min, joint.servo_max) == (old_min, old_max):
                    joint.servo_min, joint.servo_max = 0, 180
                if [joint.joint_min, joint.joint_max] == old_angles:
                    joint.joint_min, joint.joint_max = sorted(
                        (servo - joint.zero) * joint.direction + joint.offset for servo in (0, 180)
                    )
            self.version = 2
        if self.paper is None:
            self.paper = (PaperPlacement(x_cm=20.8, y_cm=0, z_cm=0) if self.pen_d_cm is None
                          else PaperPlacement(x_cm=23, y_cm=-8, z_cm=10))
        return self

    def fingerprint(self):
        # Coordinate compatibility depends on geometry and angle mapping.
        latched = [
            (j.name, j.a, j.alpha, j.d, j.offset, j.zero, j.direction)
            for j in self.joints
        ]
        data = (latched, self.tool_length_cm, self.pen_offset_deg)
        if self.pen_d_cm is not None:
            data += (self.pen_d_cm,)
        return sha256(json.dumps(data).encode()).hexdigest()[:16]


def original_configuration(geometry):
    rows, tool_length = dh.parameters(geometry)
    zeroes = dh.servo_zeroes(geometry)
    joints = []
    for i, (a, alpha, d) in enumerate(rows):
        direction = dh.SERVO_DIRECTIONS[i]
        offset = dh.THETA_OFFSETS_DEG[i]
        key = ("base", "shoulder", "elbow", "twist", "tilt")[i]
        lo, hi = geometry["limits"].get(key, LIMITS[i])
        joint_lo, joint_hi = sorted(((lo - zeroes[i]) * direction + offset,
                                     (hi - zeroes[i]) * direction + offset))
        joints.append(Joint(name=dh.JOINT_ORDER[i], a=a, alpha=alpha, d=d, offset=offset,
                            zero=zeroes[i], direction=direction, servo_min=lo, servo_max=hi,
                            joint_min=joint_lo, joint_max=joint_hi, home=HOME[i],
                            velocity=30, acceleration=180))
    pen_d = geometry.get("dh", {}).get("pen_d_cm")
    contact_z = 0.0
    if pen_d is None:
        _, _, contact_z, _ = kinematics.forward(geometry, 90, 120, 113.5, 53.5)
    floor = min(0.0, contact_z - geometry["press_cm"] - MODEL_TOLERANCE_CM)
    return Configuration(joints=joints, tool_length_cm=tool_length, pen_d_cm=pen_d,
                         pen_offset_deg=geometry["pen_offset_deg"], floor_cm=round(floor, 2))


class Model:
    def __init__(self, configuration, project_geometry, simulation=False):
        self.config = configuration
        self.simulation = simulation
        self.bounds = np.array([j.bounds for j in configuration.joints])
        self.home = np.array([j.home for j in configuration.joints])
        self.velocity = np.array([j.velocity for j in configuration.joints])
        self.acceleration = np.array([j.acceleration for j in configuration.joints])
        self.zero = np.array([j.zero for j in configuration.joints])
        self.direction = np.array([j.direction for j in configuration.joints])
        self.offset = np.array([j.offset for j in configuration.joints])
        self.rows = np.array([(j.a, j.alpha, j.d) for j in configuration.joints])
        self.tool = dh.tool_transform(configuration.tool_length_cm, configuration.pen_offset_deg,
                                      configuration.pen_d_cm)
        self.analytic_geometry = self._analytic_geometry(project_geometry)

    def _analytic_geometry(self, geometry):
        if (not np.array_equal(self.offset, dh.THETA_OFFSETS_DEG)
                or not np.array_equal(self.direction, dh.SERVO_DIRECTIONS)
                or not np.array_equal(self.rows[:, 1], dh.ALPHA_DEG)):
            return None
        config = deepcopy(geometry)
        for key, value in zip(("base_center_deg", "shoulder_up_deg", "elbow_inline_deg",
                               "twist_deg", "wrist_inline_deg"), self.zero):
            config[key] = float(value)
        bounds = self.motion_bounds()
        config["limits"] = {name: bounds[i].tolist()
                            for i, name in enumerate(("base", "shoulder", "elbow", "twist", "tilt"))
                            if name != "twist"}
        config["pen_offset_deg"] = self.config.pen_offset_deg
        config["dh"] = {"convention": "standard", "tool_length_cm": self.config.tool_length_cm,
                        "pen_d_cm": self.config.pen_d_cm,
                        "rows": [dict(joint=j.name, a_cm=j.a, alpha_deg=j.alpha, d_cm=j.d)
                                 for j in self.config.joints]}
        try:
            dh.parameters(config)
        except ValueError:
            return None
        return config

    def evaluate(self, servos):
        """Return theta, each DH transform, each cumulative transform, and the TCP."""
        theta = (np.asarray(servos, dtype=float) - self.zero) * self.direction + self.offset
        chain = np.eye(4)
        local, frames = [], []
        for (a, alpha, d), angle in zip(self.rows, np.moveaxis(theta, -1, 0)):
            matrix = dh.standard_transform(a, alpha, d, angle)
            chain = chain @ matrix
            local.append(matrix)
            frames.append(chain)
        return theta, np.stack(local, axis=-3), np.stack(frames, axis=-3), chain @ self.tool

    def telemetry(self, servos):
        theta, local, matrices, pen = self.evaluate(servos)
        direction = self.pen_direction(pen)
        return dict(theta=theta.tolist(), local=local.tolist(), frames=matrices.tolist(),
                    end=pen.tolist(), tcp=pen[:3, 3].tolist(), direction=direction.tolist(),
                    pen_angle=math.degrees(math.acos(float(np.clip(direction[2], -1, 1)))))

    def pen_direction(self, tcp):
        return tcp[..., :3, 0] if self.config.pen_d_cm is None else -tcp[..., :3, 2]

    def upright_reference(self):
        """Servo coordinates of the nominal straight-arm calibration reference."""
        theta = np.array(dh.THETA_OFFSETS_DEG, dtype=float)
        theta[-1] -= self.config.pen_offset_deg
        if self.config.pen_d_cm is not None:
            theta[-1] -= 90
        return self.zero + (theta - self.offset) * self.direction

    def motion_bounds(self, physical=False):
        if physical:
            firmware = np.array(LIMITS[:5])
            return np.column_stack((np.maximum(self.bounds[:, 0], firmware[:, 0]),
                                    np.minimum(self.bounds[:, 1], firmware[:, 1])))
        if self.simulation:
            return np.tile([0, 180], (len(self.bounds), 1))
        return self.bounds

    def validate_motion(self, servos, physical=False):
        servos = np.asarray(servos, dtype=float)
        if servos.shape[-1:] != (5,) or not np.isfinite(servos).all():
            raise ValueError("Provide five finite servo angles.")
        bounds = self.motion_bounds(physical)
        outside = (servos < bounds[:, 0] - 1e-6) | (servos > bounds[:, 1] + 1e-6)
        if outside.any():
            index = int(np.argwhere(outside)[0, -1])
            raise ValueError(f"{LABELS[index]} is outside {bounds[index, 0]:g}–{bounds[index, 1]:g}°.")
        _, _, frames, pen = self.evaluate(servos)
        if np.any(pen[..., 2, 3] < self.config.floor_cm) or np.any(frames[..., 2, 3] < -MODEL_TOLERANCE_CM):
            raise ValueError("Motion would cross the configured paper or ground plane.")
        shoulder, elbow, wrist, tip = (frames[..., 0, :3, 3], frames[..., 1, :3, 3],
                                       frames[..., 3, :3, 3], pen[..., :3, 3])
        # A conservative centerline overlap check for the known links.
        upper = elbow - shoulder
        norm = np.maximum(np.sum(upper * upper, axis=-1), 1e-10)
        fractions = np.linspace(0, 1, 9)[:, None]
        if self.config.pen_d_cm is None:
            pen_samples = wrist[..., None, :] + (tip - wrist)[..., None, :] * fractions
        else:
            grip = tip + self.config.pen_d_cm * self.pen_direction(pen)
            if np.any(grip[..., 2] < -MODEL_TOLERANCE_CM):
                raise ValueError("The marker grip would cross the ground plane.")
            pen_samples = np.concatenate((
                wrist[..., None, :] + (grip - wrist)[..., None, :] * fractions,
                grip[..., None, :] + (tip - grip)[..., None, :] * fractions,
            ), axis=-2)
        relative = pen_samples - shoulder[..., None, :]
        along = np.clip(np.sum(relative * upper[..., None, :], axis=-1) / norm[..., None], 0, 1)
        if np.any(np.linalg.norm(relative - along[..., None] * upper[..., None, :], axis=-1) < 0.25):
            raise ValueError("The pen path intersects the upper-arm centerline.")
        return servos

    def inverse(self, target, seed, direction=None):
        seed = np.asarray(seed, dtype=float)
        direction = (self.pen_direction(self.evaluate(seed)[-1]) if direction is None
                     else np.asarray(direction, dtype=float))
        point = np.asarray(target, dtype=float)
        if point.shape != (3,) or not np.isfinite(point).all():
            raise ValueError("Provide a finite XYZ target.")
        geometry = self.analytic_geometry
        if geometry is not None and abs(seed[3] - self.zero[3]) < 1e-6:
            yaw = math.radians(seed[0] - self.zero[0])
            radial = direction[0] * math.cos(yaw) + direction[1] * math.sin(yaw)
            angle = math.degrees(math.atan2(radial, direction[2])) % 360
            # The existing inverse keeps pen pitch and aims the base at the target.
            q = kinematics.inverse(geometry, *point, pen_angle=angle)
            solved = np.insert(q, 3, seed[3])
        else:
            active = [0, 1, 2, 4]
            low, high = self.motion_bounds()[active].T

            def residual(values):
                q = seed.copy()
                q[active] = values
                tip = self.evaluate(q)[-1]
                return np.r_[tip[:3, 3] - point, 6 * (self.pen_direction(tip) - direction)]

            result = least_squares(residual, np.clip(seed[active], low, high),
                                   bounds=(low, high), max_nfev=50)
            if np.linalg.norm(result.fun[:3]) > MODEL_TOLERANCE_CM or np.linalg.norm(result.fun[3:]) > 0.15:
                raise ValueError("This XYZ target cannot be reached while maintaining the pen orientation.")
            solved = seed.copy()
            solved[active] = result.x
        if np.max(np.abs(solved - seed)) > 35:
            raise ValueError("Target would require a discontinuous joint change.")
        return self.validate_motion(solved)

    def duration(self, start, end, speed):
        delta = np.abs(np.asarray(end) - np.asarray(start))
        velocity_time = (delta * (math.pi / 2) / np.minimum(self.velocity, speed)).max()
        acceleration_time = (math.pi * np.sqrt(delta / (2 * self.acceleration))).max()
        return max(0.05, velocity_time, acceleration_time)
