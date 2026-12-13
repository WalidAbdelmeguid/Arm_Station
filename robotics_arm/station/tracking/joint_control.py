"""Direct joint limits and palm mapping for the drawing-arm Mega."""

from __future__ import annotations

import math

import numpy as np

from robotics_arm.planning.kinematics import load_geometry
from ..model import Configuration, LEGACY_BOUNDS, Model
from ..vision import DRAWING_CONFIGURATION


GUIDE = (0.05, 0.95)
# Smallest Square.json base command, rounded toward center to firmware precision.
DRAWING_BASE_MIN = 46.58


class ArmSafety:
    """Use the drawing-arm model to validate the held pose and joint moves."""

    def __init__(self):
        grip_config = Configuration.model_validate_json(DRAWING_CONFIGURATION.read_bytes()).model_copy(
            update={"pen_d_cm": None, "pen_offset_deg": 0.0}
        )
        self.model = Model(grip_config, load_geometry())
        self.bounds = np.array(LEGACY_BOUNDS, dtype=float)
        self.bounds[:, 0] = np.maximum(self.bounds[:, 0], self.model.bounds[:, 0])
        self.bounds[:, 1] = np.minimum(self.bounds[:, 1], self.model.bounds[:, 1])
        self.bounds[0, 0] = max(DRAWING_BASE_MIN, self.model.bounds[0, 0])

    def base_limits(self) -> tuple[float, float]:
        low, high = self.bounds[0]
        return float(low), float(high)

    def lift_endpoints(self) -> tuple[tuple[float, float], tuple[float, float]]:
        shoulder_low, shoulder_high = self.bounds[1]
        elbow_low, elbow_high = self.bounds[2]
        raised = (float(shoulder_high), float(elbow_low))
        lowered = (float(shoulder_low), float(elbow_high))
        return raised, lowered

    @staticmethod
    def _load(poses):
        # Fractions of the Mega firmware's limits in gravityLoad().
        shoulder, elbow, wrist = np.asarray(poses)[..., [1, 2, 4]].T
        a1 = np.radians(150 - shoulder)
        a2 = a1 + np.radians(elbow - 15)
        a3 = a2 + np.radians(90 - wrist)
        tw = 300 * np.sin(a3)
        te = 1110 * np.sin(a2) + tw
        ts = 2160 * np.sin(a1) + te
        return np.max(np.abs([ts / 2800, te / 1500, tw / 320]))

    def validate(self, poses):
        poses = self.model.validate_motion(poses, physical=True)
        if np.any(poses < self.bounds[:, 0] - 1e-6) or np.any(poses > self.bounds[:, 1] + 1e-6):
            raise ValueError("Pose exceeds the configured joint limits")
        if self._load(poses) >= 1:
            raise ValueError("Pose exceeds the Mega's modeled load limit")


class PalmMapping:
    """Relate the current held joint angles to a stable palm reference."""

    BRIEF_LOSS_SECONDS = .35
    STABLE_SECONDS = .16

    def __init__(self):
        self.inverted = False
        self.reset()

    def reset(self):
        self._has_reference = False
        self._last_seen = None
        self._last_palm = None
        self._missing = False
        self._clear_reference()
        self.status = "Hold your palm near the middle to start"

    def _clear_reference(self):
        self.anchor = None
        self.point = None
        self._candidate = None
        self._since = 0.0
        self._samples = 0

    def missing(self, now):
        self._missing = True
        if self._last_seen is not None and now - self._last_seen > self.BRIEF_LOSS_SECONDS:
            self._clear_reference()
        self.status = "Holding · hand out of view"

    @staticmethod
    def _axis(value, anchor, origin, first, last):
        low, high = GUIDE
        if value <= low:
            return first
        if value >= high:
            return last
        if value <= anchor:
            return origin + (first - origin) * (anchor - value) / (anchor - low)
        return origin + (last - origin) * (value - anchor) / (high - anchor)

    def target(self, palm, now, current, base_limits, lift_endpoints):
        if self._missing and self._last_seen is not None:
            if now - self._last_seen > self.BRIEF_LOSS_SECONDS or math.dist(palm, self._last_palm) > .12:
                self._clear_reference()
        self._missing = False
        self._last_seen, self._last_palm = now, palm
        if self.anchor is None:
            margin = .09 if self._has_reference else .20
            if not all(margin <= value <= 1 - margin for value in palm):
                self._clear_reference()
                self.status = ("Bring your palm back inside the guide" if self._has_reference
                               else "Hold your palm near the middle to start")
                return None
            self.status = "Hold your palm steady to set the reference"
            if self._candidate is None or math.dist(palm, self._candidate) > .04:
                self._candidate, self._since, self._samples = palm, now, 1
                return None
            self._samples += 1
            if now - self._since < self.STABLE_SECONDS or self._samples < 3:
                return None
            self.anchor = palm
            self.point = current
            self._has_reference = True
            self.status = "Holding · palm reference set"
            return None

        left, right = base_limits if self.inverted else base_limits[::-1]
        base = self._axis(palm[0], self.anchor[0], self.point[0], left, right)
        raised, lowered = lift_endpoints
        lift = tuple(self._axis(palm[1], self.anchor[1], origin, upper, lower)
                     for origin, upper, lower in zip(self.point[1:], raised, lowered))
        self.status = "At camera edge" if any(value <= GUIDE[0] or value >= GUIDE[1] for value in palm) else "Tracking"
        return base, *lift


def palm_position(landmarks):
    """Map the visible palm to the guide without changing lift when fingers curl."""
    wrist, middle = landmarks[0], landmarks[9]
    x = (wrist.x + middle.x) / 2
    y = (wrist.y + middle.y) / 2
    palm_height = [landmarks[i].y for i in (0, 5, 9, 13, 17)]
    if not all(math.isfinite(value) for value in (x, y, *palm_height)):
        return None
    low, high = GUIDE
    top = low + min(.20, y - min(palm_height))
    bottom = high - min(.20, max(palm_height) - y)
    height = low + (high - low) * (y - top) / (bottom - top)
    return x, max(low, min(high, height))
