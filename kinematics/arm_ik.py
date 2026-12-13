"""
Inverse kinematics for a 6-servo hobby arm:
    base yaw -> shoulder pitch -> elbow pitch -> wrist pitch -> wrist roll -> gripper

The base yaw points the arm plane at the target. Inside that vertical plane,
shoulder + elbow form a 2-link arm that places the wrist so the tool reaches
the target at the requested approach angle (-90 = straight down).
"""
import math

from config import settings as S
from vision.pose import wrap_90


class ArmIK:
    def __init__(self, settings=S):
        self.s = settings

    # ------------------------------------------------------------------ joints
    def solve_joints(self, x, y, z, approach_deg):
        """Joint angles (deg) placing the tool tip at (x, y, z) mm in the base
        frame with the tool pitched approach_deg from horizontal. None if out of reach."""
        s = self.s
        base = math.degrees(math.atan2(y, x))
        r = math.hypot(x, y) - s.ARM_SHOULDER_OFFSET_MM
        h = z - s.ARM_SHOULDER_HEIGHT_MM

        phi = math.radians(approach_deg)
        rw = r - s.ARM_TOOL_LEN_MM * math.cos(phi)       # wrist-pitch axis position
        hw = h - s.ARM_TOOL_LEN_MM * math.sin(phi)

        l1, l2 = s.ARM_UPPER_LEN_MM, s.ARM_FORE_LEN_MM
        d2 = rw * rw + hw * hw
        c = (d2 - l1 * l1 - l2 * l2) / (2 * l1 * l2)
        if c < -1.0 or c > 1.0:
            return None

        elbow = -math.acos(c)  # elbow-up solution: forearm bends down from the upper arm
        shoulder = math.atan2(hw, rw) - math.atan2(l2 * math.sin(elbow), l1 + l2 * math.cos(elbow))
        wrist = phi - shoulder - elbow
        return {
            "base": base,
            "shoulder": math.degrees(shoulder),
            "elbow": math.degrees(elbow),
            "wrist_pitch": math.degrees(wrist),
        }

    def forward(self, joints):
        """Tool tip (x, y, z) for given joint angles (deg). Used for checks."""
        s = self.s
        a1 = math.radians(joints["shoulder"])
        a2 = a1 + math.radians(joints["elbow"])
        a3 = a2 + math.radians(joints["wrist_pitch"])
        r = (s.ARM_SHOULDER_OFFSET_MM + s.ARM_UPPER_LEN_MM * math.cos(a1)
             + s.ARM_FORE_LEN_MM * math.cos(a2) + s.ARM_TOOL_LEN_MM * math.cos(a3))
        h = (s.ARM_SHOULDER_HEIGHT_MM + s.ARM_UPPER_LEN_MM * math.sin(a1)
             + s.ARM_FORE_LEN_MM * math.sin(a2) + s.ARM_TOOL_LEN_MM * math.sin(a3))
        b = math.radians(joints["base"])
        return r * math.cos(b), r * math.sin(b), h

    # ------------------------------------------------------------------ servos
    def joint_to_servo(self, name, joint_deg):
        cfg = self.s.SERVO_CONFIG[name]
        return cfg["zero"] + cfg["direction"] * joint_deg

    def servo_in_limits(self, name, servo_deg):
        cfg = self.s.SERVO_CONFIG[name]
        return cfg["min"] - 1e-6 <= servo_deg <= cfg["max"] + 1e-6

    def to_servo_list(self, joints, gripper_deg):
        """Servo angles in JOINT_ORDER, or (None, reason) if a limit is violated."""
        servo = []
        for name in self.s.JOINT_ORDER:
            value = gripper_deg if name == "gripper" else self.joint_to_servo(name, joints[name])
            if not self.servo_in_limits(name, value):
                return None, f"{name} servo {value:.0f} deg outside limits"
            servo.append(round(value))
        return servo, None

    # ------------------------------------------------------------------ pick plan
    def _pose(self, x, y, z, approach, cube_yaw, gripper):
        joints = self.solve_joints(x, y, z, approach)
        if joints is None:
            return None, None, "out of reach"
        # Roll only matters when grasping from (near) above.
        joints["wrist_roll"] = wrap_90(cube_yaw - joints["base"]) if approach <= -60 else 0.0
        servo, err = self.to_servo_list(joints, gripper)
        return joints, servo, err

    def _pose_any(self, x, y, z, preferred, cube_yaw, gripper):
        """Servo list for (x, y, z), trying the preferred approach angle first,
        then every other allowed angle. None if nothing fits."""
        s = self.s
        angles = [preferred]
        a = s.APPROACH_ANGLE_DEG
        while a <= s.APPROACH_ANGLE_MIN_DEG + 1e-6:
            if a != preferred:
                angles.append(a)
            a += 10.0
        for angle in angles:
            _, servo, err = self._pose(x, y, z, angle, cube_yaw, gripper)
            if not err:
                return servo
        return None

    def plan_pick(self, target_xyz, cube_yaw_deg=0.0):
        """Full pick-and-stow sequence for a cube centred at target_xyz (mm).

        Returns {"ok": True, "approach_deg", "joints", "steps": [(label, servo_list), ...]}
        or {"ok": False, "reason": str}."""
        s = self.s
        x, y, z = (float(v) for v in target_xyz)
        z_grasp = z + s.GRASP_Z_OFFSET_MM

        reason = "no approach angle reaches the cube"
        approach = s.APPROACH_ANGLE_DEG
        while approach <= s.APPROACH_ANGLE_MIN_DEG + 1e-6:
            grasp_j, grasp_s, err = self._pose(x, y, z_grasp, approach, cube_yaw_deg, s.GRIPPER_OPEN_DEG)
            if err:
                reason = f"approach {approach:.0f} deg: {err}"
                approach += 10.0
                continue

            pre_s = self._pose_any(x, y, z_grasp + s.PREGRASP_LIFT_MM, approach, cube_yaw_deg, s.GRIPPER_OPEN_DEG)
            lift_s = self._pose_any(x, y, z_grasp + s.LIFT_AFTER_GRASP_MM, approach, cube_yaw_deg,
                                    s.GRIPPER_CLOSED_DEG)
            closed_s = grasp_s[:-1] + [round(s.GRIPPER_CLOSED_DEG)]
            if lift_s is None:  # cannot lift straight up: fold back to home, gripper still closed
                lift_s = list(s.POSE_HOME[:-1]) + [round(s.GRIPPER_CLOSED_DEG)]

            steps = [("open", list(s.POSE_HOME[:-1]) + [round(s.GRIPPER_OPEN_DEG)])]
            if pre_s is not None:
                steps.append(("pregrasp", pre_s))
            steps += [("grasp", grasp_s), ("close", closed_s), ("lift", lift_s)]
            steps += [
                ("deposit", list(s.POSE_DEPOSIT)),
                ("release", list(s.POSE_DEPOSIT[:-1]) + [round(s.GRIPPER_OPEN_DEG)]),
                ("home", list(s.POSE_HOME)),
            ]
            return {"ok": True, "approach_deg": approach, "joints": grasp_j, "servo": grasp_s, "steps": steps}

        return {"ok": False, "reason": reason}
