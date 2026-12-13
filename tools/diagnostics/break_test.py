"""Breaking-point test for one joint through a running arm_bridge.py. Steps the joint from its
current angle toward END, and at each step logs the model load (T) and the lowest supply voltage
while holding. A straining/stalled servo pulls the USB 5 V down, so if the holding minimum falls
below STALL_MV the joint returns to its start angle and the test stops.
Usage: venv\\Scripts\\python.exe -m tools.diagnostics.break_test <joint 0..5> <end deg> [step 5] [stall_mv 4500]"""
import sys
import time

from robotics_arm.control.client import send_command as send


def main():
    joint = int(sys.argv[1])
    end = float(sys.argv[2])
    step_size = float(sys.argv[3]) if len(sys.argv) > 3 else 5
    stall_mv = int(sys.argv[4]) if len(sys.argv) > 4 else 4500

    pos = send("P").split()
    start = float(pos[1 + joint])
    print(f"joint {joint}: {start:g} -> {end:g}, step {step_size:g}, stall below {stall_mv} mV")
    send("G 0")
    step = step_size if end > start else -step_size
    a = start
    try:
        while (a + step - end) * step <= 1e-6:
            a += step
            r = send(f"J {joint} {a:g}")
            if not r.startswith("OK"):
                print("move refused:", r)
                break
            time.sleep(1.0)
            send("B")                          # reset minimum after the move
            time.sleep(2.5)
            vmin = int(send("B").split()[3])
            load = send("T")
            print(f"{a:6.1f} deg | hold min {vmin} mV | {load}", flush=True)
            if vmin < stall_mv:
                print("STRAIN detected")
                break
    finally:
        print("back to start:", send(f"J {joint} {start:g}"))
        print(send("G 1"))


if __name__ == "__main__":
    main()
