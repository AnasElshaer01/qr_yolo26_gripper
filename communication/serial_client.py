"""
Line-based serial protocol to the ESP32 (115200 baud, '\\n' terminated).

PC -> ESP32
    PING                      -> PONG
    DRIVE <left> <right>      wheel speeds -255..255   -> (no reply; firmware stops if
                              no DRIVE arrives within 600 ms = watchdog)
    STOP                      stop wheels              -> OK STOP
    ARM <s0> .. <s5>          6 servo angles (deg) in JOINT_ORDER -> OK ARM, then DONE ARM
    HOME                      arm to the firmware home pose      -> OK HOME, then DONE ARM

ESP32 -> PC
    READY                     after boot
    SENS <f> <l> <r> <b>      ultrasonic distances in cm, ~10 Hz, -1 = no echo
    EVT <text>                e.g. EVT BLOCKED_FRONT (firmware safety stop)
    ERR <text>
"""
import queue
import socket
import threading
import time

import serial
from serial.tools import list_ports

from utils.log import log

SENSOR_NAMES = ("front", "left", "right", "back")
_USB_HINTS = ("cp210", "ch340", "ch910", "ch9102", "usbserial", "wchusbserial", "slab", "usb", "uart")


def find_esp32_port():
    ports = list(list_ports.comports())
    scored = []
    for p in ports:
        text = f"{p.device} {p.description} {p.manufacturer or ''}".lower()
        if "bluetooth" in text or "debug-console" in text:
            continue
        score = sum(hint in text for hint in _USB_HINTS)
        if p.device.startswith("/dev/tty.") and any(q.device == p.device.replace("tty.", "cu.") for q in ports):
            score -= 1  # on macOS prefer the /dev/cu.* twin
        scored.append((score, p.device))
    scored.sort(reverse=True)
    if not scored or scored[0][0] <= 0:
        found = ", ".join(p.device for p in ports) or "none"
        raise RuntimeError(f"No ESP32 serial port found automatically (ports: {found}). Set SERIAL_PORT.")
    return scored[0][1]


class _LinkBase:
    def __init__(self):
        self.lines = queue.Queue()
        self.sensors = None
        self.sensors_time = 0.0
        self._write_lock = threading.Lock()
        self._running = False

    def _handle_line(self, line):
        if not line:
            return
        if line.startswith("SENS "):
            parts = line.split()[1:]
            if len(parts) == 4:
                try:
                    values = [float(v) for v in parts]
                except ValueError:
                    return
                self.sensors = {n: (None if v < 0 else v) for n, v in zip(SENSOR_NAMES, values)}
                self.sensors_time = time.monotonic()
            return
        if line.startswith(("EVT", "ERR")):
            log("WARN" if line.startswith("ERR") else "RX", line)
        self.lines.put(line)

    def wait_for(self, expected_prefix, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                line = self.lines.get(timeout=max(0.01, deadline - time.monotonic()))
            except queue.Empty:
                break
            if line.startswith(expected_prefix):
                return line
            if line.startswith("ERR"):
                return line
        return None

    def drain(self):
        while not self.lines.empty():
            self.lines.get_nowait()


class SerialLink(_LinkBase):
    def __init__(self, port, baud, timeout):
        super().__init__()
        self.port = find_esp32_port() if port == "auto" else port
        self.baud = baud
        self.timeout = timeout
        self.conn = None

    def open(self):
        self.conn = serial.Serial(self.port, self.baud, timeout=self.timeout)
        time.sleep(2.0)  # ESP32 resets when the port opens
        self.conn.reset_input_buffer()
        self._running = True
        threading.Thread(target=self._reader, daemon=True).start()
        log("RX", f"serial open on {self.port} @ {self.baud}")

    def _reader(self):
        while self._running:
            try:
                raw = self.conn.readline()
            except (serial.SerialException, OSError, TypeError) as exc:
                if self._running:  # not an error if we are closing the port
                    log("ERROR", f"serial read failed: {exc}")
                self._running = False
                break
            if not raw:
                continue
            self._handle_line(raw.decode("utf-8", errors="replace").strip())

    def send(self, line):
        if self.conn is None or not self.conn.is_open:
            raise RuntimeError("ESP32 serial connection is not open.")
        with self._write_lock:
            self.conn.write((line + "\n").encode("ascii"))

    def close(self):
        self._running = False
        if self.conn and self.conn.is_open:
            try:
                self.send("STOP")
            except Exception:
                pass
            self.conn.close()


class TcpLink(_LinkBase):
    """Line-based TCP link to the ESP32 over Wi-Fi (same protocol as SerialLink)."""

    def __init__(self, host, port, timeout=0.5):
        super().__init__()
        self.host = host
        self.port = int(port)
        self.timeout = timeout
        self.sock = None

    def _connect_socket(self):
        sock = socket.create_connection((self.host, self.port), timeout=3.0)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.settimeout(self.timeout)
        return sock

    def _drop_socket(self):
        with self._write_lock:
            sock, self.sock = self.sock, None
        if sock is not None:
            try:
                sock.close()
            except Exception:
                pass

    def open(self):
        try:
            self.sock = self._connect_socket()
        except OSError as exc:
            raise RuntimeError(
                f"Could not connect to ESP32 over Wi-Fi at {self.host}:{self.port} ({exc}). "
                "Make sure your laptop is connected to the ESP32 Wi-Fi network."
            ) from exc
        self._running = True
        threading.Thread(target=self._reader, daemon=True).start()
        log("RX", f"Wi-Fi TCP connected to {self.host}:{self.port}")

    def _reader(self):
        buf = b""
        while self._running:
            sock = self.sock
            if sock is None:
                try:
                    new_sock = self._connect_socket()
                except OSError:
                    log("WARN", f"Wi-Fi reconnecting to {self.host}:{self.port}...",
                        throttle_key="wifi_reconn", every_s=2.0)
                    time.sleep(1.0)
                    continue
                with self._write_lock:
                    self.sock = new_sock
                buf = b""
                log("RX", f"Wi-Fi TCP reconnected to {self.host}:{self.port}")
                continue
            try:
                chunk = sock.recv(1024)
            except socket.timeout:
                continue
            except OSError as exc:
                if self._running:
                    log("WARN", f"Wi-Fi read failed ({exc}) - will reconnect",
                        throttle_key="wifi_drop", every_s=2.0)
                    self._drop_socket()
                continue
            if not chunk:
                if self._running:
                    log("WARN", "ESP32 Wi-Fi connection dropped (possible ESP32 reboot/brownout) - reconnecting...",
                        throttle_key="wifi_drop", every_s=2.0)
                    self._drop_socket()
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self._handle_line(raw.decode("utf-8", errors="replace").strip())

    def send(self, line):
        with self._write_lock:
            sock = self.sock
            if sock is None:
                log("WARN", f"Wi-Fi not connected, dropping '{line}'",
                    throttle_key="wifi_drop_tx", every_s=2.0)
                return
            try:
                sock.sendall((line + "\n").encode("ascii"))
            except OSError as exc:
                log("WARN", f"Wi-Fi send failed ({exc}) - reconnecting...",
                    throttle_key="wifi_send_err", every_s=2.0)
                try:
                    sock.close()
                except Exception:
                    pass
                self.sock = None

    def close(self):
        self._running = False
        if self.sock is not None:
            try:
                self.send("STOP")
            except Exception:
                pass
            self._drop_socket()
