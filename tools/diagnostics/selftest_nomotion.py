"""Firmware self-test that moves no servo: invalid E commands and motion probes must be refused.
Usage: venv\\Scripts\\python.exe -m tools.diagnostics.selftest_nomotion [COM5]"""
import sys
import time

import serial

# (command, expected reply prefix)
CASES = [
    ("P", "POS 90.0 135.0 90.0 90.0 90.0 90.0 EN 000000"),
    ("A 90 90 90 90 90 90", "ERR not_enabled"),   # refused: not enabled
    ("J 0 90", "ERR not_enabled"),
    ("A 90 90 90", "ERR args"),
    ("A 90 abc 90 90 90 90", "ERR number"),
    ("A 90 90 90 90 90 90 90", "ERR args"),       # too many values
    ("J 9 90", "ERR args"),
    ("J 1.5 90", "ERR args"),
    ("V 0", "ERR args"),
    ("V 200", "ERR args"),
    ("V 45", "OK"),
    ("H", "ERR unknown"),
    ("hello", "ERR unknown"),
    ("E 9", "ERR args"),
    ("E 1 181", "ERR range shoulder"),             # refused before anything turns on
    ("D", "OK release-joint"),
    ("D 6", "ERR args"),
    ("D 3", "OK"),
    ("J 3 90", "ERR not_enabled"),
    ("Q 270", "OK scale 270"),
    ("P", "POS 135.00 202.50 135.00 135.00 135.00 135.00 EN 000000"),
    ("E 1 271", "ERR range shoulder 0..270"),
    ("Q 180", "OK scale 180"),
    ("X", "OK"),
    ("p", "POS 90.0 135.0 90.0 90.0 90.0 90.0 EN 000000"),  # lowercase accepted
    ("A " + "1" * 80, "ERR too_long"),
    ("P", "POS 90.0 135.0 90.0 90.0 90.0 90.0 EN 000000 GUARD 1"),
    ("T", "LOAD shoulder "),
    ("T 90 120 120 90 120 90", "LOAD shoulder "),
    ("T 90 90", "ERR args"),
    ("G 2", "ERR args"),
    ("G 0", "OK guard 0"),
    ("G 1", "OK guard 1"),
    ("B", "VCC "),
    ("B 1", "ERR args"),
    ("M 0", "OK ease 0"),
    ("M 2", "ERR args"),
    ("M 1", "OK ease 1"),
    ("R 16 1500", "ERR args"),
    ("R 3 3000", "ERR args"),
    ("R 3", "ERR args"),
]


def readline(s):
    return s.readline().decode(errors="replace").strip()


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM5"

    with serial.Serial(port, 115200, timeout=2) as s:
        t = time.time()
        first = ""
        while time.time() - t < 5 and first != "READY":
            first = readline(s)
        print("boot:", first)
        fails = 0 if first == "READY" else 1
        for cmd, want in CASES:
            s.write((cmd + "\r\n").encode())
            got = readline(s)
            ok = got.startswith(want)
            fails += not ok
            print(f"{'PASS' if ok else 'FAIL'}  {cmd[:30]!r:34} -> {got!r}")
        s.write(b"!")
        got = readline(s)
        ok = got == "STOPPED"
        fails += not ok
        print(f"{'PASS' if ok else 'FAIL'}  '!' (idle)                         -> {got!r}")
        extra = readline(s) if s.in_waiting else ""
        if extra:
            fails += 1
            print("FAIL  unexpected extra output:", extra)
        print("RESULT:", "ALL PASS" if fails == 0 else f"{fails} FAILED")


if __name__ == "__main__":
    main()
