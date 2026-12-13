"""
Offline checks of the coordinate pipeline (no camera, no robot needed):

    python -m tests.test_geometry        (or: python -m pytest tests)

1. Projects a virtual QR label on a cube at a known base-frame position into a
   virtual camera, then checks that pose estimation recovers the position.
2. Checks inverse kinematics against forward kinematics.
3. Runs the mission state machine on a synthetic cube and checks it reaches PICK.
"""
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from config import settings as S  # noqa: E402
from kinematics.arm_ik import ArmIK  # noqa: E402
from vision.pose import CameraModel, CameraExtrinsics, cube_pose_in_base  # noqa: E402

W, H = 1280, 720


def project_label(center_base, cube_yaw_deg, face, cam, ext, qr=40.0, cube=50.0):
    """Image corners (TL, TR, BR, BL) of a QR label on a cube centred at center_base."""
    c = np.asarray(center_base, float)
    yaw = math.radians(cube_yaw_deg)
    fwd = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    left = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
    up = np.array([0.0, 0.0, 1.0])
    if face == "top":       # label on top, its "up" edge pointing forward (away from robot)
        n, x_ax, y_ax = up, -left, fwd
    else:                   # label on the face toward the robot
        n, x_ax, y_ax = -fwd, -left, up
    centre = c + n * cube / 2
    h = qr / 2
    corners_base = [centre - h * x_ax + h * y_ax, centre + h * x_ax + h * y_ax,
                    centre + h * x_ax - h * y_ax, centre - h * x_ax - h * y_ax]
    corners_cam = [ext.R.T @ (p - ext.t) for p in corners_base]
    pts, _ = cv2.projectPoints(np.array(corners_cam), np.zeros(3), np.zeros(3), cam.camera_matrix, cam.dist_coeffs)
    return pts.reshape(4, 2)


def test_pose_recovers_cube_position():
    cam = CameraModel.load("does_not_exist.json", W, H, S.CAMERA_HFOV_DEG)
    ext = CameraExtrinsics(S.CAMERA_POSITION_MM, S.CAMERA_PITCH_DEG, S.CAMERA_YAW_DEG)
    for center, yaw, face in [((200, 0, 25), 0, "side"), ((180, 40, 25), 20, "top"),
                              ((350, -60, 25), -30, "side"), ((220, -30, 25), 10, "top")]:
        corners = project_label(center, yaw, face, cam, ext)
        out = cube_pose_in_base(corners, 40.0, 50.0, cam, ext)
        err = np.linalg.norm(out["base_xyz"] - np.array(center))
        assert err < 1.0, (center, out["base_xyz"], err)
        assert out["label_face"] == face
        if face == "top":
            assert abs(out["cube_yaw_deg"] - yaw) < 1.0, (yaw, out["cube_yaw_deg"])


def test_ik_matches_fk():
    ik = ArmIK()
    for target in [(180, 0, 25), (150, 60, 25), (220, -40, 25), (130, 0, 40)]:
        plan = ik.plan_pick(target, 0.0)
        assert plan["ok"], (target, plan)
        x, y, z = ik.forward(plan["joints"])
        assert math.dist((x, y, z), target) < 0.5, (target, (x, y, z))


def test_ik_rejects_unreachable():
    assert not ArmIK().plan_pick((900, 0, 25))["ok"]


def test_mission_reaches_pick():
    from communication.robot import SimulatedRobot
    from decision.mission import Mission
    from vision.scene import SceneBuilder

    S.SIM_ARM_STEP_S = 0.0
    cam = CameraModel.load("does_not_exist.json", W, H, S.CAMERA_HFOV_DEG)
    ext = CameraExtrinsics(S.CAMERA_POSITION_MM, S.CAMERA_PITCH_DEG, S.CAMERA_YAW_DEG)
    registry = {"ITEM_001": {"name": "cube", "allowed_action": "PICK"}}
    scene_b = SceneBuilder(S, registry, cam, ext)
    robot = SimulatedRobot(S)
    mission = Mission(S, robot, require_sensors=False)

    corners = project_label((180, 10, 25), 0, "side", cam, ext)
    qr = [{"payload": "ITEM_001", "corners": corners.astype(np.float32),
           "center": tuple(int(v) for v in corners.mean(axis=0)), "side_px": 50.0}]
    actions = []
    for i in range(S.CONFIRM_FRAMES + 3):
        scene = scene_b.update((H, W, 3), qr, [], now=i * 0.03)
        actions.append(mission.tick(scene, scene_b.tracks, now=i * 0.03)["action"])
    assert "PICK" in actions, actions


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print(f"PASS {name}")
