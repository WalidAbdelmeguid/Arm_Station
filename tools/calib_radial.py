"""Compatibility launcher for tools.calibration.calib_radial."""

if __name__ == "__main__":
    if __package__:
        from ._launcher import run
    else:
        from _launcher import run

    raise SystemExit(run("tools.calibration.calib_radial"))
