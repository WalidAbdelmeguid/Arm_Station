"""Client transport for the local bridge and direct serial fallback."""
import socket
import threading
import time

BRIDGE_HOST = "127.0.0.1"
BRIDGE_PORT = 8765
DEFAULT_SERIAL_PORT = "COM5"
SERIAL_BAUD = 115200


def read_serial_line(s):
    return s.readline().decode(errors="replace").strip()


def a_cmd(q):
    return "A " + " ".join(f"{v:.2f}" for v in q)


def send_command(cmd, timeout=70):
    """Send one command to the running bridge and read its reply."""
    with socket.create_connection((BRIDGE_HOST, BRIDGE_PORT), timeout=timeout) as conn:
        conn.sendall((cmd + "\n").encode())
        with conn.makefile() as reply:
            return reply.readline().strip()


class Arm:
    """Open a direct connection and require the Arduino's startup handshake."""

    def __init__(self, port, baud=SERIAL_BAUD):
        import serial

        self.s = serial.Serial(port, baud, timeout=0.1)
        self.lock = threading.Lock()
        try:
            self._wait_for("READY", timeout=5)   # opening the port resets the Mega
        except BaseException:
            self.s.close()
            raise

    def _wait_for(self, word, timeout):
        end = time.time() + timeout
        while time.time() < end:
            line = read_serial_line(self.s)
            if line:
                print("<", line)
            if line == word:
                return
        raise TimeoutError(f"no {word} from board")

    def send(self, cmd, timeout=60):
        """Send one command and return its single reply line ('OK...' / 'ERR...' / 'POS...')."""
        with self.lock:
            self.s.write((cmd.strip() + "\n").encode())
            end = time.time() + timeout
            while time.time() < end:
                line = read_serial_line(self.s)
                if line and line != "STOPPED":
                    return line
            raise TimeoutError(f"no reply to {cmd!r}")

    def stop(self):
        self.s.write(b"!")          # bypasses the lock on purpose: must work mid-move
        # Swallow the board's answer to the stop so it isn't mistaken for the next command's reply.
        end = time.time() + 1.5
        while time.time() < end:
            line = read_serial_line(self.s)
            if line:
                print("<", line)
            if line in ("ERR stopped", "STOPPED"):
                return

    def close(self):
        self.s.close()


class Link:
    """Use the bridge when available, falling back to a direct serial connection."""

    def __init__(self, port=DEFAULT_SERIAL_PORT):
        self.ser = None
        try:
            if not send_command("P", timeout=10).startswith("POS"):
                raise OSError("bridge did not answer")
            self.mode = "bridge"
        except OSError:
            import serial
            print(f"No bridge running: opening {port} directly. The board resets and every servo goes limp.")
            self.ser = serial.Serial(port, SERIAL_BAUD, timeout=0.2)
            end = time.time() + 6
            while time.time() < end and read_serial_line(self.ser) != "READY":
                pass
            self.mode = "serial"

    def send(self, cmd, timeout=70):
        if self.mode == "bridge":
            return send_command(cmd, timeout=timeout)
        self.ser.write((cmd + "\n").encode())
        end = time.time() + timeout
        while time.time() < end:
            line = read_serial_line(self.ser)
            if line and line != "STOPPED":
                return line
        return "TIMEOUT"

    def stop(self):
        if self.mode == "bridge":
            return self.send("!")
        self.ser.write(b"!")
        return "sent"
