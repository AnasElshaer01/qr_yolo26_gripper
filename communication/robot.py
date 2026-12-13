"""
One robot interface, two backends:

    SimulatedRobot - test mode. Nothing is sent anywhere; every command that
                     would go to the ESP32 is printed as [TX] in the terminal.
    SerialRobot    - full mode. Commands go to the ESP32 over USB serial and
                     ultrasonic readings come back.

Arm sequences (pick-and-stow) run in a background thread so the camera loop
keeps running; `busy` is True until the sequence finishes.
"""
import threading
import time

from communication.serial_client import SerialLink, TcpLink
from utils.log import log


class RobotBase:
    def __init__(self, settings):
        self.s = settings
        self._last_drive = None
        self._last_drive_time = 0.0
        self._seq_thread = None
        self.last_sequence_ok = None
        self.last_sequence_label = None

    # -- to implement
    def _send(self, line):
        raise NotImplementedError

    def _move_arm_blocking(self, servo_list, label):
        raise NotImplementedError

    def sensors(self):
        """{"front","left","right","back"} in cm (None = no echo / unknown), or None if unavailable."""
        raise NotImplementedError

    # -- shared
    def connect(self):
        pass

    def close(self):
        self.stop()

    @property
    def busy(self):
        return self._seq_thread is not None and self._seq_thread.is_alive()

    def drive(self, left, right):
        left, right = int(max(-255, min(255, left))), int(max(-255, min(255, right)))
        cmd = (left, right)
        now = time.monotonic()
        changed = cmd != self._last_drive
        if changed or now - self._last_drive_time >= self.s.DRIVE_RESEND_S:
            self._send(f"DRIVE {left} {right}", quiet=not changed)
            self._last_drive, self._last_drive_time = cmd, now

    def stop(self):
        if self._last_drive != (0, 0):
            self._send("STOP")
        self._last_drive = (0, 0)
        self._last_drive_time = time.monotonic()

    def run_sequence(self, steps, label):
        """steps: [(step_label, servo_list), ...]. Non-blocking."""
        if self.busy:
            return False
        self.stop()
        self.last_sequence_ok = None
        self.last_sequence_label = label

        def worker():
            ok = True
            for i, (step, servo) in enumerate(steps, 1):
                log("ACTION", f"{label}: step {i}/{len(steps)} '{step}'")
                if not self._move_arm_blocking(servo, step):
                    log("ERROR", f"{label}: step '{step}' failed -> aborting sequence")
                    ok = False
                    break
            self.last_sequence_ok = ok

        self._seq_thread = threading.Thread(target=worker, daemon=True)
        self._seq_thread.start()
        return True


class SimulatedRobot(RobotBase):
    def __init__(self, settings, sensor_source=None):
        super().__init__(settings)
        self.sensor_source = sensor_source  # callable -> sensors dict (virtual world)

    @property
    def current_drive(self):
        return (0, 0) if self.busy or self._last_drive is None else self._last_drive

    def _send(self, line, quiet=False):
        if not quiet:
            log("TX", f"{line}    (test mode: not sent)")

    def _move_arm_blocking(self, servo_list, label):
        self._send("ARM " + " ".join(str(int(v)) for v in servo_list))
        time.sleep(self.s.SIM_ARM_STEP_S)
        log("RX", "DONE ARM    (simulated)")
        return True

    def sensors(self):
        if self.sensor_source is not None:
            return self.sensor_source()
        return self.s.SIM_SENSORS_CM


class SerialRobot(RobotBase):
    def __init__(self, settings, port=None, host=None, tcp_port=None):
        super().__init__(settings)
        if port:
            self.link = SerialLink(port, settings.BAUD_RATE, settings.SERIAL_TIMEOUT)
        elif host or getattr(settings, "ESP32_HOST", None):
            self.link = TcpLink(
                host or settings.ESP32_HOST,
                tcp_port or getattr(settings, "ESP32_TCP_PORT", 8888),
                settings.SERIAL_TIMEOUT,
            )
        else:
            self.link = SerialLink(settings.SERIAL_PORT, settings.BAUD_RATE, settings.SERIAL_TIMEOUT)

    def connect(self):
        self.link.open()
        self.link.drain()
        self.link.send("PING")
        if self.link.wait_for("PONG", 2.0) is None:
            raise RuntimeError("ESP32 did not answer PING. Is the firmware flashed and the baud rate right?")
        log("RX", "PONG - ESP32 connected")
        self._send("STOP")
        self._move_arm_blocking(self.s.POSE_HOME, "home")

    def _send(self, line, quiet=False):
        if not quiet:
            log("TX", line)
        self.link.send(line)

    def _move_arm_blocking(self, servo_list, label):
        self.link.drain()
        self._send("ARM " + " ".join(str(int(v)) for v in servo_list))
        reply = self.link.wait_for("DONE ARM", self.s.ARM_MOVE_TIMEOUT_S)
        if reply is None or reply.startswith("ERR"):
            log("ERROR", f"arm move '{label}' -> {reply or 'timeout'}")
            return False
        return True

    def sensors(self):
        if self.link.sensors is None:
            return None
        if time.monotonic() - self.link.sensors_time > self.s.SENSOR_STALE_S:
            return None
        return dict(self.link.sensors)

    def close(self):
        try:
            self.stop()
        finally:
            self.link.close()
