"""Local, versioned storage and trajectory planning for the station."""
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
from pathlib import Path
from uuid import uuid4

import numpy as np
from pydantic import BaseModel, ConfigDict, Field

from robotics_arm.planning.recordings import load_points
from robotics_arm.planning.trajectory import trajectory


def timestamp():
    return datetime.now(timezone.utc).isoformat()


def read_json(path, fallback):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except FileNotFoundError:
        return fallback


def write_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temp.replace(path)


class Waypoint(BaseModel):
    model_config = ConfigDict(allow_inf_nan=False)
    id: str = Field(default_factory=lambda: uuid4().hex)
    name: str = Field(min_length=1, max_length=100)
    servos: list[float] = Field(min_length=5, max_length=5)
    tcp: list[float] = Field(min_length=3, max_length=3)
    direction: list[float] = Field(min_length=3, max_length=3)
    pen_angle: float
    timestamp: str = Field(default_factory=timestamp)
    speed: float = Field(default=15, ge=1, le=120)
    dwell: float = Field(default=0, ge=0, le=60)
    configuration: str


class Recording(BaseModel):
    id: str = Field(default_factory=lambda: uuid4().hex)
    name: str = Field(min_length=1, max_length=100)
    timestamp: str = Field(default_factory=timestamp)
    waypoints: list[Waypoint] = Field(max_length=500)


def make_waypoint(model, servos, name, **metadata):
    telemetry = model.telemetry(servos)
    configuration = metadata.pop("configuration", model.config.fingerprint())
    return Waypoint(name=name, servos=list(servos), tcp=telemetry["tcp"],
                    direction=telemetry["direction"], pen_angle=telemetry["pen_angle"],
                    configuration=configuration, **metadata)


def original_waypoints(model):
    return [make_waypoint(model, point[:5], f"Waypoint {i}")
            for i, point in enumerate(load_points(), 1) if len(point) == 6]


@dataclass
class Segment:
    target: np.ndarray
    speed: float
    duration: float
    waypoint: int
    dwell: float = 0


def plan_trajectory(model, start, waypoints, mode, rate, physical=False):
    """Return the executable segments and the TCP curve implied by their joint motion."""
    if mode not in ("joint", "cartesian"):
        raise ValueError("Choose joint or Cartesian interpolation.")
    prior = np.asarray(start)
    segments, curve = [], []
    for index, waypoint in enumerate(waypoints):
        target = model.validate_motion(waypoint.servos, physical)
        speed = max(1, waypoint.speed * rate)
        if mode == "cartesian":
            from_tip = model.evaluate(prior)[-1]
            to_tip = model.evaluate(target)[-1]
            start_xyz, end_xyz = from_tip[:3, 3], to_tip[:3, 3]
            # Preserve roll while tracing each Cartesian span.
            if abs(prior[3] - target[3]) > 0.05:
                raise ValueError("Cartesian interpolation requires matching wrist roll at both ends.")
            count = max(1, math.ceil(np.linalg.norm(end_xyz - start_xyz) / 0.5))
            targets = []
            seed = prior
            for fraction in np.linspace(0, 1, count + 1)[1:-1]:
                direction = (1 - fraction) * model.pen_direction(from_tip) + fraction * model.pen_direction(to_tip)
                direction /= np.linalg.norm(direction)
                seed = model.inverse(start_xyz + fraction * (end_xyz - start_xyz), seed, direction)
                targets.append(seed)
            targets.append(target)
        else:
            targets = [target]
        for i, next_pose in enumerate(targets):
            sample = np.asarray(trajectory([prior, next_pose], smooth=False, max_step=1.0))
            model.validate_motion(sample, physical)
            tcp = model.evaluate(sample)[-1][..., :3, 3]
            curve.extend(tcp.tolist() if not curve else tcp[1:].tolist())
            dwell = waypoint.dwell if i == len(targets) - 1 else 0
            segments.append(Segment(next_pose, speed, model.duration(prior, next_pose, speed), index, dwell))
            prior = next_pose
    return segments, curve
