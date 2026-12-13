"""Compatibility launcher for tools.diagnostics.selftest_nomotion."""

if __name__ == "__main__":
    if __package__:
        from ._launcher import run
    else:
        from _launcher import run

    raise SystemExit(run("tools.diagnostics.selftest_nomotion"))
