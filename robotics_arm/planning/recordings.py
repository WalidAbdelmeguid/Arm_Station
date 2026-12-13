"""Read and write taught waypoints in their existing JSON format."""
import json

from robotics_arm.paths import TEACH_POINTS_FILE

from .trajectory import NAMES


def save_points(points, path=TEACH_POINTS_FILE):
    with open(path, "w") as f:
        json.dump({"joint_order": NAMES, "points": points}, f, indent=1)


def load_points(path=TEACH_POINTS_FILE):
    try:
        with open(path) as f:
            return [list(map(float, p)) for p in json.load(f)["points"]]
    except (OSError, ValueError, KeyError):
        return []
