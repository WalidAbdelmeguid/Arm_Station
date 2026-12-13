"""Open a serial port, wait for the board to reset, print everything received for N seconds.
Usage: python -m tools.diagnostics.serial_read COM5 [seconds] [baud]"""
import sys
import time

import serial


def main():
    port = sys.argv[1]
    secs = float(sys.argv[2]) if len(sys.argv) > 2 else 4
    baud = int(sys.argv[3]) if len(sys.argv) > 3 else 115200

    with serial.Serial(port, baud, timeout=0.2) as s:
        end = time.time() + secs
        while time.time() < end:
            line = s.readline()
            if line:
                print(line.decode(errors="replace").rstrip())


if __name__ == "__main__":
    main()
