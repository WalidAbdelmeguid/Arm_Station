"""Compatibility entry point for shape drawing."""
from robotics_arm.cli.draw import main, placed_strokes, run
from robotics_arm.control.client import send_command as send
from robotics_arm.control.playback import execute_plan
from robotics_arm.planning.drawing import (
    DRAW_SPEED_CM_S,
    SHAPE_PARAMS,
    STEP_CM,
    build_plan,
    densify,
    shape_path,
)

if __name__ == "__main__":
    raise SystemExit(run())
