"""Measures the Mega 5 V supply at rest, while all joints enable and hold, then releases everything.
The arm locks for ~HOLD+4 s: hold it by hand.  Usage: venv\\Scripts\\python.exe -m tools.diagnostics.power_test [COM5] [hold_s]"""
import sys
import time

import serial


def readline(s):
    return s.readline().decode(errors="replace").strip()


def cmd(s, c):
    s.write((c + "\n").encode())
    end = time.time() + 30
    while time.time() < end:
        r = readline(s)
        if r:
            print(f"{c:4} -> {r}")
            return r
    raise TimeoutError(c)


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM5"
    hold_seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 3

    with serial.Serial(port, 115200, timeout=0.5) as s:
        while readline(s) != "READY":
            pass
        try:
            time.sleep(0.5)
            cmd(s, "B")                   # reset the minimum
            time.sleep(1.0)
            print("rest:")
            cmd(s, "B")
            cmd(s, "G 0")
            print("enabling + holding:")
            cmd(s, "E")
            time.sleep(1.0)
            cmd(s, "B")                   # covers the switch-on jumps; also resets the minimum
            print(f"holding only, {hold_seconds:g} s:")
            time.sleep(hold_seconds)
            cmd(s, "B")
        finally:
            s.write(b"X\n")
            print("released:", readline(s))
            time.sleep(1.0)
            cmd(s, "B")


if __name__ == "__main__":
    main()
