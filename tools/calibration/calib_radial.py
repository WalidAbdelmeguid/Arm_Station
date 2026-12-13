"""Toward/away calibration. For each shoulder angle: lift the pen clear, measure the free (no
contact) holding voltage, then lower the elbow in small steps until the supply falls DIP mV below
that free baseline (the pen is pressing), and back off one step to light contact.
The wrist follows so the pen keeps the angle it has at the reference pose:
    wrist = W0 + (elbow - E0) - (shoulder - S0)
Saves light-contact poses to data/calibration/drawing_calib.json through the arm bridge.
Joint directions: shoulder larger = tilts back (pen toward base); elbow larger = forearm down;
wrist larger = pen tip up.
Usage: venv\\Scripts\\python.exe -m tools.calibration.calib_radial <shoulder angles...>  e.g. 132 129 126 123 120"""
import json
import sys
import time

from robotics_arm.control.client import send_command as send
from robotics_arm.paths import DRAWING_CALIBRATION_FILE

S0, E0, W0 = 120.0, 113.5, 53.5      # reference light-contact pose (base 90, twist 90)
STEP = 0.5
DIP = 150
LIFT = 6                              # elbow degrees above the expected contact to start from


def pose(s, e):
    return [90.0, s, e, 90.0, round(W0 + (e - E0) - (s - S0), 2), 90.0]


def move(q):
    r = send("A " + " ".join(f"{v:g}" for v in q))
    if not r.startswith("OK"):
        raise RuntimeError(f"{q}: {r}")


def hold_min():
    send("B")
    time.sleep(1.5)
    return int(send("B").split()[3])


def main():
    shoulders = [float(a) for a in sys.argv[1:]] or [132, 129, 126, 123, 120]

    send("V 3")
    results = []
    guess = E0
    for s in shoulders:
        e = guess - LIFT
        move(pose(s, e))
        time.sleep(0.7)
        free = hold_min()
        print(f"shoulder {s:g}: free baseline at elbow {e:g} = {free} mV", flush=True)
        found = None
        for _ in range(int(2 * LIFT / STEP) + 8):
            e += STEP
            move(pose(s, e))
            time.sleep(0.7)
            v = hold_min()
            print(f"    elbow {e:6.1f} | {v} mV ({v - free:+d})", flush=True)
            if v < free - DIP:
                found = e
                break
        if found is None:
            print("    no contact found; skipping")
            move(pose(s, e - LIFT))
            continue
        light = pose(s, found - STEP)
        results.append({"shoulder": s, "contact_elbow": found, "light_pose": light})
        print(f"  contact at elbow {found:g}; light pose {light}", flush=True)
        guess = found
        move(pose(s, found - STEP - LIFT))   # lift before the next shoulder step

    with open(DRAWING_CALIBRATION_FILE, "w") as f:
        json.dump({"reference": {"shoulder": S0, "elbow": E0, "wrist": W0},
                   "rule": "wrist = W0 + (elbow - E0) - (shoulder - S0); base 90, twist 90, gripper off",
                   "points": results}, f, indent=2)
    print("saved", DRAWING_CALIBRATION_FILE)


if __name__ == "__main__":
    main()
