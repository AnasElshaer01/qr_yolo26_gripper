"""
Reactive free-space wandering using the front ultrasonic sensor plus camera
obstacles. Returns (action, (left_speed, right_speed), reason).
Wheel convention: DRIVE <left> <right>; turning left in place = (-v, +v).
"""


class Wanderer:
    MIN_TURN_S = 0.6  # keep turning at least this long once started (avoids jitter)
    STICKY_TURN_S = 2.5  # blocked again this soon after a turn -> keep the same direction

    def __init__(self, settings):
        self.s = settings
        self.turn_until = 0.0
        self.turn_dir = 0
        self.next_scan = None
        self.scan_until = 0.0

    def _dist(self, sensors, name):
        if not sensors or sensors.get(name) is None:
            return self.s.US_MAX_VALID_CM
        return min(float(sensors[name]), self.s.US_MAX_VALID_CM)

    def step(self, sensors, obstacles, now):
        s = self.s
        f = self._dist(sensors, "front")
        if self.next_scan is None:
            self.next_scan = now + s.EXPLORE_SCAN_EVERY_S

        # Finish a turn already in progress.
        if now < self.turn_until:
            v = s.SPEED_TURN * self.turn_dir
            return ("TURN_LEFT" if self.turn_dir > 0 else "TURN_RIGHT"), (-v, v), "finishing avoidance turn"

        if f < s.US_STOP_CM:
            # Keep turning the same way while blocked so the robot doesn't jitter left/right.
            if not (self.turn_dir and now - self.turn_until < self.STICKY_TURN_S):
                self.turn_dir = 1
            self.turn_until = now + self.MIN_TURN_S
            v = s.SPEED_TURN * self.turn_dir
            side = "LEFT" if self.turn_dir > 0 else "RIGHT"
            return f"TURN_{side}", (-v, v), f"obstacle ahead (front {f:.0f}cm), turning {side.lower()}"

        # Periodic in-place scan to look around for cubes.
        if now >= self.next_scan:
            self.scan_until = now + s.EXPLORE_SCAN_DURATION_S
            self.next_scan = now + s.EXPLORE_SCAN_EVERY_S
        if now < self.scan_until:
            v = s.SPEED_ALIGN
            return "SCAN", (-v, v), "rotating to look for QR cubes"

        return "FORWARD", (s.SPEED_CRUISE, s.SPEED_CRUISE), f"free space (front {f:.0f}cm)"
