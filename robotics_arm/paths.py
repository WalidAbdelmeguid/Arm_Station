"""Default locations for the repository's configuration and saved data."""
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
ARM_GEOMETRY_FILE = REPO_ROOT / "config" / "arm_geometry.json"
DRAWING_CALIBRATION_FILE = REPO_ROOT / "data" / "calibration" / "drawing_calib.json"
TEACH_POINTS_FILE = REPO_ROOT / "data" / "trajectories" / "teach_points.json"
