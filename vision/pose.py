"""
3-D position of a QR-labelled cube from a single webcam.

Because the printed QR has a known side length, its 4 corners give the full
pose (position + orientation) of the label relative to the camera (solvePnP).
The cube centre is then half a cube edge behind the label, and a fixed
transform moves it from the camera frame into the arm base frame.

Camera frame (OpenCV): x right, y down, z forward out of the lens.
Base frame:            X forward, Y left, Z up, origin on the floor under the
                       arm's base axis (see config/settings.py).
"""
import json
import math
from pathlib import Path

import cv2
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]


class CameraModel:
    def __init__(self, camera_matrix, dist_coeffs, source):
        self.camera_matrix = np.asarray(camera_matrix, dtype=np.float64)
        self.dist_coeffs = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1, 1)
        self.source = source

    @classmethod
    def load(cls, calibration_file, width, height, hfov_deg):
        path = PROJECT_ROOT / calibration_file
        if path.exists():
            data = json.loads(path.read_text())
            cal_w, cal_h = data["image_size"]
            k = np.array(data["camera_matrix"], dtype=np.float64)
            if (cal_w, cal_h) != (width, height):
                # Scale intrinsics to the current resolution (same aspect ratio assumed).
                sx, sy = width / cal_w, height / cal_h
                k[0, 0] *= sx; k[0, 2] *= sx
                k[1, 1] *= sy; k[1, 2] *= sy
            return cls(k, data["dist_coeffs"], f"calibrated ({path.name})")

        fx = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
        k = [[fx, 0, width / 2.0], [0, fx, height / 2.0], [0, 0, 1]]
        return cls(k, np.zeros(5), f"approximate from HFOV={hfov_deg:.0f} deg (run tools/calibrate_camera.py)")


def rot_y(deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


# Axis swap: camera (x right, y down, z fwd) -> base (X fwd, Y left, Z up), camera level.
_CAM_TO_BASE_AXES = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=np.float64)


class CameraExtrinsics:
    """Fixed transform camera frame -> arm base frame."""

    def __init__(self, position_mm, pitch_down_deg, yaw_deg):
        self.t = np.asarray(position_mm, dtype=np.float64)
        # Pitching DOWN is a positive rotation about +Y in the base frame.
        self.R = rot_z(yaw_deg) @ rot_y(pitch_down_deg) @ _CAM_TO_BASE_AXES

    def point_to_base(self, p_cam):
        return self.R @ np.asarray(p_cam, dtype=np.float64).reshape(3) + self.t

    def vector_to_base(self, v_cam):
        return self.R @ np.asarray(v_cam, dtype=np.float64).reshape(3)


def estimate_qr_pose(corners_px, qr_size_mm, camera: CameraModel):
    """Returns (rotation_matrix, tvec_mm, reprojection_error_px) of the QR label
    in the camera frame, or None. Label frame: x right, y up, z out of the
    printed face toward the camera; origin at the label centre."""
    h = qr_size_mm / 2.0
    # Order required by SOLVEPNP_IPPE_SQUARE, matches OpenCV QR corner order TL,TR,BR,BL.
    object_pts = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)
    image_pts = np.asarray(corners_px, dtype=np.float64).reshape(4, 2)

    try:
        n, rvecs, tvecs, errors = cv2.solvePnPGeneric(
            object_pts, image_pts, camera.camera_matrix, camera.dist_coeffs,
            flags=cv2.SOLVEPNP_IPPE_SQUARE,
        )
    except cv2.error:
        return None
    if not n:
        return None

    best = int(np.argmin(np.asarray(errors).reshape(-1))) if errors is not None else 0
    rotation, _ = cv2.Rodrigues(rvecs[best])
    tvec = tvecs[best].reshape(3)
    if tvec[2] <= 0:
        return None
    err = float(np.asarray(errors).reshape(-1)[best]) if errors is not None else 0.0
    return rotation, tvec, err


def cube_pose_in_base(corners_px, qr_size_mm, cube_size_mm, camera, extrinsics):
    """Cube centre in the base frame plus the cube yaw (deg, modulo 90) about Z.
    Returns dict or None."""
    pose = estimate_qr_pose(corners_px, qr_size_mm, camera)
    if pose is None:
        return None
    rotation, tvec, err = pose

    # Cube centre lies half an edge behind the printed face (-z of the label).
    center_cam = tvec + rotation @ np.array([0.0, 0.0, -cube_size_mm / 2.0])
    center_base = extrinsics.point_to_base(center_cam)

    # Yaw of the cube edges, used for the wrist roll. If the label faces up
    # use its in-plane x axis, if it faces sideways use its normal.
    normal_base = extrinsics.vector_to_base(rotation[:, 2])
    x_axis_base = extrinsics.vector_to_base(rotation[:, 0])
    on_top = abs(normal_base[2]) > 0.7
    edge = x_axis_base if on_top else normal_base
    cube_yaw = math.degrees(math.atan2(edge[1], edge[0]))

    return {
        "camera_xyz": tvec,
        "center_camera_xyz": center_cam,
        "base_xyz": center_base,
        "cube_yaw_deg": wrap_90(cube_yaw),
        "label_face": "top" if on_top else "side",
        "reproj_err_px": err,
    }


def wrap_90(deg):
    """Map an angle to [-45, 45): a cube looks the same every 90 degrees."""
    return (deg + 45.0) % 90.0 - 45.0


def visible_floor_range(camera, extrinsics, width, height, z_mm=25.0):
    """Forward distances (mm, base frame) where a point at height z_mm straight
    ahead enters the image (bottom edge) and leaves it (top edge). None = never."""
    k_inv = np.linalg.inv(camera.camera_matrix)
    out = []
    for v in (height - 1, 0):  # bottom row = nearest, top row = farthest
        ray_cam = k_inv @ np.array([width / 2.0, v, 1.0])
        ray = extrinsics.vector_to_base(ray_cam)
        if ray[2] >= -1e-9:
            out.append(None)  # ray does not go down: sees to the horizon
            continue
        s = (z_mm - extrinsics.t[2]) / ray[2]
        out.append(float(extrinsics.t[0] + s * ray[0]))
    return tuple(out)
