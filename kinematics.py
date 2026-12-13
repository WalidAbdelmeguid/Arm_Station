"""Compatibility entry point for the robot's kinematics."""
from robotics_arm.planning.kinematics import (
    Unreachable,
    a_command,
    forward,
    forward_batch,
    inverse,
    inverse_batch,
    load_geometry,
    main,
)

if __name__ == "__main__":
    main()
