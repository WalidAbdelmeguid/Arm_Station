"""Compatibility launcher for robotics_arm.cli.send."""

if __name__ == "__main__":
    if __package__:
        from ._launcher import run
    else:
        from _launcher import run

    raise SystemExit(run("robotics_arm.cli.send"))
