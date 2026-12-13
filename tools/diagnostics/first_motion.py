"""First motion test: enable at HOME, then nudge each joint +/-DELTA degrees slowly, one at a time.
Leaves the arm powered at HOME (releasing would let it drop under gravity).
Usage: venv\\Scripts\\python.exe -m tools.diagnostics.first_motion [COM5] [delta]"""
import sys
import time

import serial

NAMES = ["base", "shoulder", "elbow", "wrist_roll", "wrist_pitch", "gripper"]
HOME = [90, 135, 90, 90, 90, 90]


def readline(s):
    return s.readline().decode(errors="replace").strip()


def cmd(s, c, timeout=30):
    s.write((c + "\n").encode())
    end = time.time() + timeout
    while time.time() < end:
        r = readline(s)
        if r:
            print(f"  {c:12} -> {r}")
            if not (r.startswith("OK") or r.startswith("POS")):
                raise RuntimeError(r)
            return r
    raise TimeoutError(c)


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM5"
    delta = float(sys.argv[2]) if len(sys.argv) > 2 else 5

    with serial.Serial(port, 115200, timeout=0.5) as s:
        while readline(s) != "READY":
            pass
        try:
            cmd(s, "V 20")
            print("Enabling joints one at a time at HOME...")
            cmd(s, "E")
            time.sleep(1.5)
            for i, name in enumerate(NAMES):
                print(f"[{i}] {name}: +{delta:g}, -{delta:g}, back")
                for a in (HOME[i] + delta, HOME[i] - delta, HOME[i]):
                    cmd(s, f"J {i} {a:g}")
                    time.sleep(0.8)
                time.sleep(1.0)
            cmd(s, "P")
            print("DONE - arm left powered at HOME")
        except BaseException as e:
            s.write(b"!")
            print("STOPPED:", e)
            raise


if __name__ == "__main__":
    main()
