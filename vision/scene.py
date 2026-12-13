"""
Turns raw detections into what the robot cares about:
    targets   - QR-labelled cubes the registry allows to PICK, with 3-D position
    obstacles - everything else the camera sees (YOLO objects without a
                pickable QR, QR codes marked IGNORE or unknown)

Targets are tracked across frames: a cube becomes "confirmed" only after
CONFIRM_FRAMES consecutive detections, and its position is smoothed.
"""
import math
import time
from collections import deque

import numpy as np

from decision.engine import decide
from vision.pose import cube_pose_in_base


class TrackedTarget:
    def __init__(self, qr_id, item):
        self.qr_id = qr_id
        self.item = item
        self.hits = 0
        self.last_seen = 0.0
        self.xyz = None
        self.cube_yaw = 0.0
        self.history = deque(maxlen=10)
        self.detection = None

    def update(self, measurement, detection, alpha, now):
        xyz = np.asarray(measurement["base_xyz"], dtype=np.float64)
        self.xyz = xyz if self.xyz is None else (1 - alpha) * self.xyz + alpha * xyz
        self.cube_yaw = measurement["cube_yaw_deg"]
        self.history.append(xyz)
        self.hits += 1
        self.last_seen = now
        self.detection = detection
        self.measurement = measurement

    @property
    def distance_mm(self):
        return float(math.hypot(self.xyz[0], self.xyz[1]))

    @property
    def bearing_deg(self):
        """+ = target is to the LEFT of straight ahead."""
        return float(math.degrees(math.atan2(self.xyz[1], self.xyz[0])))

    def spread_mm(self, n):
        pts = list(self.history)[-n:]
        if len(pts) < 2:
            return float("inf")
        pts = np.asarray(pts)
        return float(np.max(np.linalg.norm(pts - pts.mean(axis=0), axis=1)))


class SceneBuilder:
    def __init__(self, settings, registry, camera_model, extrinsics):
        self.s = settings
        self.registry = registry
        self.camera = camera_model
        self.extrinsics = extrinsics
        self.tracks = {}

    def update(self, frame_shape, qr_codes, yolo_detections, now=None):
        now = time.monotonic() if now is None else now
        s = self.s
        h_img, w_img = frame_shape[:2]
        seen_ids = set()
        obstacles = []
        target_boxes = []

        # The same ID seen twice (label on several faces): keep the biggest view.
        best = {}
        for qr in qr_codes:
            if qr["payload"] not in best or qr["side_px"] > best[qr["payload"]]["side_px"]:
                best[qr["payload"]] = qr

        for qr in best.values():
            qr_id = qr["payload"]
            action = decide(qr_id, self.registry, robot_ready=True)
            item = self.registry.get(qr_id, {})
            if action != "PICK":
                obstacles.append(self._qr_obstacle(qr, action, w_img, h_img))
                continue

            qr_size = float(item.get("qr_size_mm") or s.QR_SIZE_MM)
            cube_size = float(item.get("cube_size_mm") or s.CUBE_SIZE_MM)
            pose = cube_pose_in_base(qr["corners"], qr_size, cube_size, self.camera, self.extrinsics)
            if pose is None:
                continue

            track = self.tracks.get(qr_id)
            if track is None or now - track.last_seen > s.TARGET_LOST_TIMEOUT_S:
                track = self.tracks[qr_id] = TrackedTarget(qr_id, item)
            track.update(pose, qr, s.POSITION_SMOOTHING, now)
            seen_ids.add(qr_id)
            target_boxes.append(qr["center"])

        # Reset the consecutive-hit count of targets missed this frame.
        for qr_id, track in list(self.tracks.items()):
            if qr_id not in seen_ids:
                track.hits = 0
                if now - track.last_seen > s.TARGET_LOST_TIMEOUT_S:
                    del self.tracks[qr_id]

        for det in yolo_detections:
            if det["class_name"] in s.VISION_IGNORE_CLASSES:
                continue
            x1, y1, x2, y2 = det["bbox"]
            # A YOLO box around a pickable cube is the cube, not an obstacle.
            if any(x1 <= cx <= x2 and y1 <= cy <= y2 for cx, cy in target_boxes):
                continue
            obstacles.append(self._box_obstacle(det["class_name"], det["confidence"], det["bbox"], w_img, h_img))

        targets = [t for t in self.tracks.values() if t.hits > 0]
        confirmed = [t for t in targets if t.hits >= s.CONFIRM_FRAMES]
        confirmed.sort(key=lambda t: t.distance_mm)
        return {"targets": targets, "confirmed": confirmed, "obstacles": obstacles}

    # ------------------------------------------------------------------ helpers
    def _zone(self, cx, w_img):
        half = self.s.VISION_CORRIDOR_FRAC / 2.0
        if cx < w_img * (0.5 - half):
            return "LEFT"
        if cx > w_img * (0.5 + half):
            return "RIGHT"
        return "CENTER"

    def _box_obstacle(self, label, conf, bbox, w_img, h_img):
        x1, y1, x2, y2 = bbox
        # Use the part of the box that overlaps the corridor to decide the zone,
        # so a wide object partially in front still counts as CENTER.
        half = self.s.VISION_CORRIDOR_FRAC / 2.0
        c_lo, c_hi = w_img * (0.5 - half), w_img * (0.5 + half)
        zone = "CENTER" if (x1 < c_hi and x2 > c_lo) else self._zone((x1 + x2) / 2.0, w_img)
        near = y2 >= h_img * self.s.VISION_OBSTACLE_NEAR_FRAC
        return {"label": label, "confidence": conf, "bbox": [int(v) for v in bbox], "zone": zone, "near": near}

    def _qr_obstacle(self, qr, action, w_img, h_img):
        pts = qr["corners"]
        x1, y1 = pts.min(axis=0)
        x2, y2 = pts.max(axis=0)
        label = f"QR:{qr['payload']}({action})"
        return self._box_obstacle(label, 1.0, [x1, y1, x2, y2], w_img, h_img)
