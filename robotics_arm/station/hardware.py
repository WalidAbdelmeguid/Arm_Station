"""Arduino adapter for the station's pose commands."""
import math

from robotics_arm.control.client import Arm, a_cmd


class ArduinoArm:
    """Serial adapter using the Arduino firmware protocol."""
    def __init__(self, port, baud):
        self.board = Arm(port, baud=baud)
        self.board.s.write_timeout = 0.5
        try:
            self.command_scale = 1.5 if self.board.send("Q 270", timeout=2) == "OK scale 270" else 1
            _, self.gripper, enabled = self.status()
            if enabled[-1] == "1":
                raise ValueError("The board reports an enabled gripper. Release it before connecting the station.")
        except Exception:
            self.board.close()
            raise

    def status(self):
        words = self.board.send("P", timeout=2).split()
        if (len(words) < 11 or words[0] != "POS" or words[7] != "EN"
                or len(words[8]) != 6 or set(words[8]) - {"0", "1"}):
            raise OSError("Invalid position reply from the Arduino.")
        if words[9:11] != ["GUARD", "1"]:
            raise OSError("The Arduino load guard must be enabled.")
        servos = [float(value) / self.command_scale for value in words[1:7]]
        if not all(math.isfinite(angle) for angle in servos):
            raise OSError("Arduino reported a non-finite servo angle.")
        return servos[:5], servos[5], words[8]

    def _command(self, value, timeout=5):
        reply = self.board.send(value, timeout=timeout)
        if not reply.startswith("OK"):
            raise OSError(f"Arduino reply to {value.split()[0]}: {reply}")

    def enable(self, servos, cancelled):
        for index, angle in enumerate(servos):
            if cancelled.is_set():
                return
            self._command(f"E {index} {angle * self.command_scale:.2f}")
        if not cancelled.is_set():
            self._command("M 1")

    def move(self, start, target, duration, cancelled):
        delta = max(abs(a - b) for a, b in zip(start, target))
        if delta < 1e-6 or cancelled.is_set():
            return
        speed = min(120, math.pi / 2 * delta / duration)
        if speed < 1:
            raise ValueError("This move requires a speed below the firmware's 1°/s minimum.")
        self._command(f"V {speed:.4f}")
        if not cancelled.is_set():
            self._command(a_cmd([angle * self.command_scale for angle in [*target, self.gripper]]),
                          timeout=max(4, duration + 3))

    def stop(self):
        # The raw byte bypasses the normal command lock while a move is executing.
        self.board.s.write(b"!")

    def close(self):
        try:
            self.stop()
        finally:
            self.board.close()
