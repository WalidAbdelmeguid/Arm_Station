"""Compatibility launcher for tools.calibration.pen_touch."""

if __name__ == "__main__":
    if __package__:
        from ._launcher import run
    else:
        from _launcher import run

    raise SystemExit(run("tools.calibration.pen_touch"))
