"""Send one or more commands through the running arm bridge.

Use ~SECONDS to pause between commands.
"""
import sys
import time

from robotics_arm.control.client import send_command


def main():
    for cmd in sys.argv[1:]:
        if cmd.startswith("~"):
            time.sleep(float(cmd[1:]))
            continue
        reply = send_command(cmd)
        print(f"{cmd:24} -> {reply}")
        if not reply.startswith(("OK", "POS", "LOAD", "VCC")):
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
