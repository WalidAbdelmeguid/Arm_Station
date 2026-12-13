"""Compatibility entry point for keyboard teaching and replay."""
from robotics_arm.cli.teach import (
    JOG_SPEED,
    KEYS,
    MAX_MERGE,
    POINTS_FILE,
    SPEEDS,
    STEPS,
    a_cmd,
    jog_target,
    main,
    read_state,
    run_trajectory,
)
from robotics_arm.control.client import Link
from robotics_arm.planning.recordings import load_points, save_points
from robotics_arm.planning.trajectory import LIMITS, NAMES, TRAJ_MAX_STEP_DEG, catmull_rom, clamp, trajectory

if __name__ == "__main__":
    main()
