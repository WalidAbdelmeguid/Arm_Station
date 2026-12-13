"""Recognize tabletop shapes and resolve them to the station's recorded paths."""
from collections import OrderedDict
from threading import Lock
from time import monotonic
from uuid import uuid4

from robotics_arm.paths import REPO_ROOT

from .recordings import Recording, make_waypoint, plan_trajectory

DRAWING_DATA = REPO_ROOT / "data" / "vision"
DRAWING_CONFIGURATION = DRAWING_DATA / "arm-station-configuration.json"
SHAPE_FILES = {"Circle": "Circle 6 cm.json", "Square": "Square.json", "Triangle": "Triangle.json"}
MAX_FRAME_BYTES = 2 * 1024 * 1024


def load_shape_recording(shape):
    recording = Recording.model_validate_json((DRAWING_DATA / SHAPE_FILES[shape]).read_bytes())
    if not recording.waypoints:
        raise ValueError(f"The {shape.lower()} drawing recording has no waypoints.")
    return recording


def plan_shape(model, start, shape, waypoints, physical):
    if shape == "Circle":
        return plan_trajectory(model, start, waypoints, "joint", 1, physical)

    first, last = waypoints[0], waypoints[-1]
    lifts = []
    for point in (first, last):
        tip = model.evaluate(point.servos)[-1]
        target = tip[:3, 3].copy()
        target[2] += 1.5  # Match the lift in the circle recording, in centimeters.
        servos = model.inverse(target, point.servos, model.pen_direction(tip))
        lifts.append(make_waypoint(model, servos, "Pen lift", speed=point.speed))
    approach, retreat = lifts
    segments, curve = plan_trajectory(model, start, [approach], "joint", 1, physical)
    drawing_segments, drawing_curve = plan_trajectory(
        model, approach.servos, [*waypoints, retreat], "cartesian", 1, physical,
    )
    return segments + drawing_segments, curve + drawing_curve[1:]


class Vision:
    def __init__(self):
        self.model = None
        self.model_lock = Lock()
        self.pending = OrderedDict()

    def recognize(self, image):
        import cv2
        import numpy as np
        from webcam_shapes.detector import detect_shape_instances, load_model

        frame = cv2.imdecode(np.frombuffer(image, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise ValueError("The captured image could not be read. Try again.")

        with self.model_lock:
            if self.model is None:
                self.model = load_model(REPO_ROOT / "FastSAM-s.pt")
            detections = detect_shape_instances(self.model, frame)

        return max((detection for detection in detections if detection.label in SHAPE_FILES),
                   key=lambda detection: detection.confidence, default=None)

    def issue_confirmation(self, shape):
        self.expire_confirmations()
        token = uuid4().hex
        self.pending[token] = (monotonic() + 300, shape)
        if len(self.pending) > 64:
            self.pending.popitem(last=False)
        return token

    def expire_confirmations(self):
        while self.pending and next(iter(self.pending.values()))[0] <= monotonic():
            self.pending.popitem(last=False)

    def confirmed_shape(self, token):
        self.expire_confirmations()
        if not isinstance(token, str) or token not in self.pending:
            raise ValueError("This capture expired or has already been confirmed. Capture a new image.")
        return self.pending[token][1]
