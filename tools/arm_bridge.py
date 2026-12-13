"""Compatibility launcher for robotics_arm.control.bridge."""

if __name__ == "__main__":
    if __package__:
        from ._launcher import run
    else:
        from _launcher import run

    raise SystemExit(run("robotics_arm.control.bridge"))
else:
    from robotics_arm.control.bridge import main, readline
