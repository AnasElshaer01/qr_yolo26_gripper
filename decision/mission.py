"""
Mission state machine.

    EXPLORE  --(confirmed pickable QR cube)-->  APPROACH
    APPROACH --(cube inside reach window, stable, IK ok)--> PICKING
    APPROACH --(cube lost / unreachable)-->  EXPLORE
    PICKING  --(arm sequence done)-->  EXPLORE   (cube remembered as collected)

Obstacles (ultrasonic + camera objects without a pickable QR) are avoided in
EXPLORE; in APPROACH the robot only stops for very close ultrasonic readings,
because the cube itself will show up on the front sensor.
"""
import time

from decision.navigation import Wanderer
from kinematics.arm_ik import ArmIK
from utils.log import log


def fmt_xyz(xyz):
    return f"(x={xyz[0]:+.0f}, y={xyz[1]:+.0f}, z={xyz[2]:+.0f}) mm"


class Mission:
    def __init__(self, settings, robot, require_sensors, forget_collected_s=None):
        self.s = settings
        self.robot = robot
        self.require_sensors = require_sensors
        self.forget_collected_s = forget_collected_s
        self.ik = ArmIK(settings)
        self.wander = Wanderer(settings)
        self.state = "EXPLORE"
        self.locked_id = None
        self.collected = {}       # qr_id -> time collected
        self.skipped = {}         # qr_id -> retry-after time
        self.ik_failures = 0
        self.blocked_since = None  # APPROACH: when the front ultrasonic first blocked the way
        self.last_action = None
        self.last_drive = (0, 0)
        self.last = {"state": self.state, "action": "-", "reason": ""}

    # ------------------------------------------------------------------ utils
    def _set_state(self, new, why):
        if new != self.state:
            log("STATE", f"{self.state} -> {new}: {why}")
            self.state = new

    def _act(self, action, drive, reason, now):
        """Apply a drive action and log it when it changes."""
        self.last_drive = drive
        if drive == (0, 0):
            self.robot.stop()
        else:
            self.robot.drive(*drive)
        key = (self.state, action)
        if key != self.last_action:
            log("ACTION", f"{self.state}: {action}  drive=L{drive[0]:+d} R{drive[1]:+d}  ({reason})")
            self.last_action = key
        self.last = {"state": self.state, "action": action, "reason": reason}

    def _available(self, qr_id, now):
        t = self.collected.get(qr_id)
        if t is not None:
            if self.forget_collected_s is None or now - t < self.forget_collected_s:
                return False
            del self.collected[qr_id]
        return self.skipped.get(qr_id, 0.0) <= now

    # ------------------------------------------------------------------ main
    def tick(self, scene, tracks, now=None):
        now = time.monotonic() if now is None else now
        sensors = self.robot.sensors()

        if self.state == "PICKING":
            return self._tick_picking(now)

        if sensors is None and self.require_sensors:
            self._act("STOP", (0, 0), "no fresh ultrasonic data from ESP32", now)
            return self.last

        if self.state == "EXPLORE":
            candidates = [t for t in scene["confirmed"] if self._available(t.qr_id, now)]
            if candidates:
                target = candidates[0]
                self.locked_id, self.ik_failures = target.qr_id, 0
                self._set_state("APPROACH", f"confirmed {target.qr_id} at {target.distance_mm:.0f} mm, "
                                            f"bearing {target.bearing_deg:+.1f} deg")
            else:
                action, drive, reason = self.wander.step(sensors, scene["obstacles"], now)
                self._act(action, drive, reason, now)
                return self.last

        return self._tick_approach(tracks, sensors, now)

    def _tick_approach(self, tracks, sensors, now):
        s = self.s
        track = tracks.get(self.locked_id)
        if track is None:
            self._set_state("EXPLORE", f"lost {self.locked_id}")
            self.locked_id = None
            self._act("STOP", (0, 0), "target lost", now)
            return self.last
        if track.hits == 0:
            # QR decoding flickers. Standing still repeats the same failing view,
            # so keep the last motion briefly, then turn slowly toward where the
            # cube was last seen until it is decoded again (or times out).
            unseen = now - track.last_seen
            if unseen < self.s.COAST_S and self.last_drive != (0, 0):
                self.last = {"state": self.state, "action": "COAST", "reason": f"{track.qr_id} unseen {unseen:.1f}s"}
                self.robot.drive(*self.last_drive)
                return self.last
            v = self.s.SPEED_ALIGN // 2 * (1 if track.bearing_deg >= 0 else -1)
            self._act("REACQUIRE", (-v, v), f"{track.qr_id} not decoded for {unseen:.1f}s, "
                                            f"last seen at bearing {track.bearing_deg:+.0f}deg", now)
            return self.last

        front = (sensors or {}).get("front")
        if front is not None and front < s.US_APPROACH_MIN_CM:
            if self.blocked_since is None:
                self.blocked_since = now
            if now - self.blocked_since > s.APPROACH_BLOCKED_S:
                # Something other than the cube is in the way: give up on it for a while.
                self.skipped[track.qr_id] = now + 30.0
                self.blocked_since = None
                self._set_state("EXPLORE", f"path to {track.qr_id} blocked for {s.APPROACH_BLOCKED_S:.0f} s, "
                                           f"skipping it for 30 s")
                self.locked_id = None
                self._act("STOP", (0, 0), "approach blocked", now)
                return self.last
            self._act("STOP", (0, 0), f"front ultrasonic {front:.0f}cm < {s.US_APPROACH_MIN_CM:.0f}cm", now)
            return self.last
        self.blocked_since = None

        dist, bearing = track.distance_mm, track.bearing_deg
        where = f"{track.qr_id} dist {dist:.0f}mm bearing {bearing:+.1f}deg"

        if abs(bearing) > s.ALIGN_TOLERANCE_DEG:
            v = s.SPEED_ALIGN if bearing > 0 else -s.SPEED_ALIGN
            self._act("ALIGN_LEFT" if bearing > 0 else "ALIGN_RIGHT", (-v, v), where, now)
            return self.last

        if dist > s.REACH_MAX_MM:
            steer = int(s.STEER_GAIN * bearing)
            self._act("APPROACH_FORWARD", (s.SPEED_SLOW - steer, s.SPEED_SLOW + steer),
                      f"{where} > reach {s.REACH_MAX_MM:.0f}mm", now)
            return self.last

        if dist < s.REACH_MIN_MM:
            self._act("APPROACH_REVERSE", (-s.SPEED_SLOW, -s.SPEED_SLOW),
                      f"{where} < reach {s.REACH_MIN_MM:.0f}mm", now)
            return self.last

        # In the reach window: hold still until the measurement is steady.
        spread = track.spread_mm(s.CONFIRM_FRAMES)
        if track.hits < s.CONFIRM_FRAMES or spread > s.PICK_STABILITY_MM:
            self._act("HOLD", (0, 0), f"{where} in reach, settling (spread {spread:.0f}mm)", now)
            return self.last

        plan = self.ik.plan_pick(track.xyz, track.cube_yaw)
        if not plan["ok"]:
            self.ik_failures += 1
            log("WARN", f"IK failed for {track.qr_id} at {fmt_xyz(track.xyz)}: {plan['reason']}",
                throttle_key="ikfail", every_s=1.0)
            if self.ik_failures > 30:
                self.skipped[track.qr_id] = now + 30.0
                self._set_state("EXPLORE", f"{track.qr_id} unreachable, skipping for 30 s")
            self._act("HOLD", (0, 0), "inverse kinematics failed", now)
            return self.last

        self._start_pick(track, plan, now)
        return self.last

    def _start_pick(self, track, plan, now):
        j = plan["joints"]
        self.robot.stop()
        log("ACTION", f"PICK {track.qr_id} ({track.item.get('name', '?')}) cube centre {fmt_xyz(track.xyz)} "
                      f"dist {track.distance_mm:.0f}mm bearing {track.bearing_deg:+.1f}deg "
                      f"cube yaw {track.cube_yaw:+.1f}deg")
        log("IK", f"approach {plan['approach_deg']:.0f}deg | joints base {j['base']:+.1f} "
                  f"shoulder {j['shoulder']:+.1f} elbow {j['elbow']:+.1f} wrist_pitch {j['wrist_pitch']:+.1f} "
                  f"wrist_roll {j['wrist_roll']:+.1f} | servo {plan['servo']}")
        self._set_state("PICKING", f"grasping {track.qr_id}")
        self.robot.run_sequence(plan["steps"], f"PICK {track.qr_id}")
        self.last = {"state": self.state, "action": "PICK", "reason": f"{track.qr_id} at {fmt_xyz(track.xyz)}"}

    def _tick_picking(self, now):
        if self.robot.busy:
            self.last = {"state": "PICKING", "action": "ARM_MOVING", "reason": self.locked_id or ""}
            return self.last
        if self.robot.last_sequence_ok:
            self.collected[self.locked_id] = now
            self._set_state("EXPLORE", f"{self.locked_id} picked and stowed "
                                       f"(collected so far: {len(self.collected)})")
        else:
            self.skipped[self.locked_id] = now + 30.0
            self._set_state("EXPLORE", f"pick of {self.locked_id} failed, skipping it for 30 s")
        self.locked_id = None
        self.last_action = None
        self.last = {"state": self.state, "action": "-", "reason": ""}
        return self.last
