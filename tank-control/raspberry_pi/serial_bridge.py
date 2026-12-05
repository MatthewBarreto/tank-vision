"""USB serial link from the Pi to the Pico (protocol in pico/protocol.py).

Needs pyserial on the Pi:  sudo apt install python3-serial
"""
from __future__ import annotations

from collections import deque
import threading
import time

from pico.protocol import encode_motor

PICO_USB_VID = 0x2E8A  # Raspberry Pi Ltd (Pico running MicroPython)


def find_pico_port() -> str | None:
    from serial.tools import list_ports
    for p in list_ports.comports():
        if p.vid == PICO_USB_VID:
            return p.device
    return None


class SerialBridge:
    """Sends drive commands and collects the Pico's replies on a reader thread.

    The Pico stops on its own if no command arrives for its timeout, so the
    caller should keep calling send_motors() at 10-20 Hz even when nothing
    changes (zeros included).
    """

    def __init__(self, port: str = "auto", baud: int = 115200, log=print):
        self.port_name = port
        self.baud = baud
        self.log = log
        self.ser = None
        self.lines: deque[str] = deque(maxlen=200)
        self.last_rx = 0.0
        self.timeouts_seen = 0
        self.errors_seen = 0
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._reader = None

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, *exc):
        self.close()

    def open(self):
        import serial
        port = find_pico_port() if self.port_name == "auto" else self.port_name
        if not port:
            raise RuntimeError("Pico not found on USB. Is it plugged in and running main.py?")
        self.ser = serial.Serial(port, self.baud, timeout=0.1, write_timeout=0.2)
        self.port_name = port
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()
        self.log(f"PICO LINK open on {port}")

    def close(self):
        if self.ser is None:
            return
        try:
            self.stop()
        except Exception:
            pass
        self._stop.set()
        self.ser.close()
        self.ser = None

    def _write(self, text: str):
        with self._lock:
            self.ser.write(text.encode("ascii"))

    def send_motors(self, left: int, right: int):
        self._write(encode_motor(left, right))

    def stop(self):
        self._write("S\n")

    def brake(self):
        self._write("B\n")

    def turret(self, pan_deg: int, tilt_deg: int):
        self._write(f"T {int(pan_deg)} {int(tilt_deg)}\n")

    def ping(self):
        self._write("P\n")

    def _read_loop(self):
        while not self._stop.is_set():
            try:
                raw = self.ser.readline()
            except Exception as e:  # unplugged
                self.log(f"PICO LINK read error: {e}")
                time.sleep(0.5)
                continue
            if not raw:
                continue
            line = raw.decode("ascii", "replace").strip()
            self.last_rx = time.monotonic()
            self.lines.append(line)
            if line.startswith("TIMEOUT"):
                self.timeouts_seen += 1
                self.log("PICO: command timeout, motors stopped")
            elif line.startswith("ERR"):
                self.errors_seen += 1
                self.log(f"PICO: {line}")
            elif line.startswith("READY"):
                self.log(f"PICO: {line}")


class DryRunBridge:
    """Stands in for the Pico: records commands instead of driving motors."""

    def __init__(self, log=print, echo_every_s: float = 1.0):
        self.log = log
        self.sent: deque[tuple[int, int]] = deque(maxlen=500)
        self.last_rx = 0.0
        self.timeouts_seen = self.errors_seen = 0
        self.port_name = "dry-run"
        self._echo_every = echo_every_s
        self._last_echo = 0.0

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        pass

    def send_motors(self, left: int, right: int):
        self.sent.append((left, right))
        now = time.monotonic()
        if now - self._last_echo >= self._echo_every:
            self.log(f"DRY RUN  M {left} {right}")
            self._last_echo = now

    def stop(self):
        self.sent.append((0, 0))

    def brake(self):
        self.sent.append((0, 0))

    def turret(self, pan_deg, tilt_deg):
        pass

    def ping(self):
        self.last_rx = time.monotonic()

    def close(self):
        pass
