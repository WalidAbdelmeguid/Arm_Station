"""Interactive console for arm_draw.ino.

Usage:  venv\\Scripts\\python.exe arm_console.py [COM5]
Type commands (E, A ..., J i deg, V n, P, X). Ctrl+C sends the emergency stop '!'.
"""
import sys

from robotics_arm.control.client import DEFAULT_SERIAL_PORT, Arm


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_SERIAL_PORT
    arm = Arm(port)
    print("Connected. Ctrl+C = emergency stop, 'quit' to exit (servos are released on exit).")
    try:
        while True:
            try:
                cmd = input("> ").strip()
                if cmd.lower() in ("quit", "exit"):
                    break
                if cmd:
                    print("<", arm.send(cmd))
            except KeyboardInterrupt:
                arm.stop()
                print("\n! emergency stop sent")
    finally:
        try:
            arm.send("X", timeout=2)
        finally:
            arm.close()


if __name__ == "__main__":
    main()
