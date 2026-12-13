"""Channel identification: enables joints one at a time (base -> gripper order of the sketch), and for
each one: switch-on, hold, then +DELTA, -DELTA, back. Logs the Mega 5 V minimum for each phase: a servo
that moves or strains pulls the USB supply down, so this also shows which channels really have a servo
and which ones are working hard. Joints stay enabled cumulatively; everything is released at the end.
Usage: venv\\Scripts\\python.exe -m tools.diagnostics.channel_id [COM5] [delta]"""
import sys
import time

import serial

CH = [1, 4, 6, 8, 10, 12]


def readline(s):
    return s.readline().decode(errors="replace").strip()


def cmd(s, c):
    s.write((c + "\n").encode())
    end = time.time() + 30
    while time.time() < end:
        r = readline(s)
        if r:
            return r
    raise TimeoutError(c)


def vmin(s):
    return int(cmd(s, "B").split()[3])


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM5"
    delta = float(sys.argv[2]) if len(sys.argv) > 2 else 15
    started = time.time()

    def log(msg):
        print(f"[{time.time() - started:5.1f}s] {msg}", flush=True)

    with serial.Serial(port, 115200, timeout=0.5) as s:
        while readline(s) != "READY":
            pass
        try:
            cmd(s, "G 0")
            cmd(s, "V 10")
            time.sleep(0.5)
            vmin(s)
            time.sleep(1.0)
            log(f"rest, all limp: min {vmin(s)} mV")
            for i, ch in enumerate(CH):
                log(f"MOVE {i + 1}: channel {ch} switches on (jumps to 90)")
                cmd(s, f"E {i}")
                time.sleep(1.5)
                on = vmin(s)
                time.sleep(2.0)
                hold = vmin(s)
                moves = []
                for a in (90 + delta, 90 - delta, 90):
                    r = cmd(s, f"J {i} {a:g}")
                    moves.append(r)
                    time.sleep(0.3)
                mv = vmin(s)
                log(f"   ch {ch}: switch-on min {on} | holding min {hold} | moving min {mv} | {moves}")
                time.sleep(1.5)
            time.sleep(2.0)
            vmin(s)
            time.sleep(3.0)
            log(f"all 6 holding, 3 s: min {vmin(s)} mV")
            log(cmd(s, "P"))
        finally:
            s.write(b"X\n")
            log(f"released: {readline(s)}")


if __name__ == "__main__":
    main()
