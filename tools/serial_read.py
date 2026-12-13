"""Compatibility launcher for tools.diagnostics.serial_read."""

if __name__ == "__main__":
    if __package__:
        from ._launcher import run
    else:
        from _launcher import run

    raise SystemExit(run("tools.diagnostics.serial_read"))
