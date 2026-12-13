"""
Virtual test world: no printed QR codes, no webcam, no robot needed.

A square room with QR-labelled cubes and everyday obstacles (cardboard boxes,
storage bins, buckets, crates, pillars, ...) is rendered from the robot's camera
(same mounting and field of view as config/settings.py). The rendered frames go
through the REAL pipeline: QR detector + camera obstacle detector -> scene ->
mission -> inverse kinematics.
Drive commands move the virtual robot (it cannot drive through walls or
obstacles), the 4 ultrasonic sensors measure the distance to walls AND
obstacles, and picked cubes disappear.

    python main.py --virtual
"""
import math
import random

import cv2
import numpy as np

from vision.pose import CameraExtrinsics, CameraModel

FLOOR_BGR = (170, 175, 180)
GRID_BGR = (140, 145, 150)
WALL_BGR = (95, 105, 120)
TOP_BGR = (225, 225, 225)

WALL_HEIGHT_MM = 300.0
WHEEL_BASE_MM = 200.0
SPEED_SCALE = 1.0          # mm/s per drive unit (DRIVE 150 = 150 mm/s)
SENSOR_OFFSET_MM = {"front": 110.0, "left": 90.0, "right": 90.0, "back": 110.0}
SENSOR_CONE_DEG = (-12.0, 0.0, 12.0)   # ultrasonic beam: a few rays, nearest echo wins
ROBOT_RADIUS_MM = 130.0
NEAR_CLIP_MM = 40.0        # camera near plane for obstacle rendering
LIGHT_DIR = np.array([0.65, 0.35, 0.65]) / np.linalg.norm([0.65, 0.35, 0.65])

# Obstacle catalogue: (label, shape, footprint size range mm, height range mm, BGR colour).
# Box sizes are (width, depth); cylinder sizes are (radius, radius).
# Colours are saturated on purpose: the camera obstacle detector finds coloured
# objects on the grey floor (vision/color_obstacle_detector.py).
OBSTACLE_TYPES = [
    ("cardboard box", "box",      ((220, 380), (200, 340)), (150, 320), (40, 105, 185)),
    ("storage bin",   "cylinder", ((120, 170), None),       (250, 400), (190, 90, 25)),
    ("bucket",        "cylinder", ((100, 140), None),       (200, 300), (25, 200, 230)),
    ("plastic crate", "box",      ((300, 420), (250, 320)), (180, 260), (50, 160, 40)),
    ("toolbox",       "box",      ((300, 400), (150, 200)), (120, 180), (35, 35, 200)),
    ("pillar",        "cylinder", ((90, 120), None),        (600, 800), (150, 50, 130)),
    ("shelf",         "box",      ((500, 700), (220, 300)), (500, 700), (120, 70, 20)),
]


def make_face_texture(qr_id, cube_mm, qr_mm, px=400):
    """White cube face with the QR (black square = qr_mm) in the middle."""
    qr = cv2.QRCodeEncoder.create().encode(qr_id)
    ys, xs = np.where(qr == 0)
    qr = qr[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
    side = int(round(px * qr_mm / cube_mm))
    qr = cv2.resize(qr, (side, side), interpolation=cv2.INTER_NEAREST)
    tex = np.full((px, px), 255, np.uint8)
    o = (px - side) // 2
    tex[o:o + side, o:o + side] = qr
    cv2.rectangle(tex, (0, 0), (px - 1, px - 1), 120, 3)  # cube edge
    return cv2.cvtColor(tex, cv2.COLOR_GRAY2BGR)


def _cross(ax, ay, bx, by):
    return ax * by - ay * bx


def _ray_segment(ox, oy, dx, dy, a, b):
    """Distance along the ray (o, d) to segment a-b, or None."""
    ex, ey = b[0] - a[0], b[1] - a[1]
    den = _cross(dx, dy, ex, ey)
    if abs(den) < 1e-9:
        return None
    wx, wy = a[0] - ox, a[1] - oy
    t = _cross(wx, wy, ex, ey) / den
    u = _cross(wx, wy, dx, dy) / den
    return t if t > 0 and 0.0 <= u <= 1.0 else None


def _point_poly_distance(x, y, poly):
    """Distance from a point to a convex CCW polygon (0 when inside)."""
    inside = True
    best = float("inf")
    n = len(poly)
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        ex, ey = bx - ax, by - ay
        if _cross(ex, ey, x - ax, y - ay) < 0:
            inside = False
        t = max(0.0, min(1.0, ((x - ax) * ex + (y - ay) * ey) / (ex * ex + ey * ey)))
        best = min(best, math.hypot(x - (ax + t * ex), y - (ay + t * ey)))
    return 0.0 if inside else best


def _clip_near(pts, near):
    """Sutherland-Hodgman clip of a camera-frame polygon against z >= near."""
    out = []
    n = len(pts)
    for i in range(n):
        a, b = pts[i], pts[(i + 1) % n]
        a_in, b_in = a[2] >= near, b[2] >= near
        if a_in:
            out.append(a)
        if a_in != b_in:
            out.append(a + (near - a[2]) / (b[2] - a[2]) * (b - a))
    return np.asarray(out)


class VirtualWorld:
    def __init__(self, settings, registry, width=1280, height=720, seed=None):
        self.s = settings
        self.registry = registry
        self.w, self.h = width, height
        self.arena = float(getattr(settings, "VIRTUAL_ARENA_MM", 3000.0))
        self.n_obstacles = int(getattr(settings, "VIRTUAL_OBSTACLES", 8))
        self.cam = CameraModel.load("__virtual__", width, height, settings.CAMERA_HFOV_DEG)
        self.ext = CameraExtrinsics(settings.CAMERA_POSITION_MM, settings.CAMERA_PITCH_DEG, settings.CAMERA_YAW_DEG)
        self.rng = random.Random(seed)
        self.textures = {}
        self._add_virtual_cubes_to_registry()
        self.spawn()

    def _add_virtual_cubes_to_registry(self):
        """Extra simulated cubes so the room is busier than the 3 printed labels.
        Added in memory only; config/object_registry.json is not changed."""
        n_pick = int(getattr(self.s, "VIRTUAL_EXTRA_PICK_CUBES", 5))
        n_ignore = int(getattr(self.s, "VIRTUAL_EXTRA_IGNORE_CUBES", 2))
        for i in range(n_pick):
            self.registry.setdefault(f"SIM_PICK_{i + 1:02d}", {
                "name": f"sim_cube_{i + 1}", "allowed_action": "PICK", "grip_profile": "STANDARD"})
        for i in range(n_ignore):
            self.registry.setdefault(f"SIM_IGNORE_{i + 1:02d}", {
                "name": f"sim_do_not_touch_{i + 1}", "allowed_action": "IGNORE", "grip_profile": None})

    # ------------------------------------------------------------------ world
    def spawn(self):
        """Robot near a corner, obstacles and one cube per registry ID at random free places."""
        half = self.arena / 2
        self.robot = [-half + 350.0, -half + 350.0, math.radians(45.0)]
        self._spawn_obstacles()
        self.cubes = []
        for qr_id, item in self.registry.items():
            for _ in range(300):
                x, y = (self.rng.uniform(-half + 250, half - 250) for _ in range(2))
                far_from_robot = math.hypot(x - self.robot[0], y - self.robot[1]) > 500
                apart = all(math.hypot(x - c["x"], y - c["y"]) > 300 for c in self.cubes)
                # Leave room for the robot to reach the cube next to an obstacle.
                clear = all(_point_poly_distance(x, y, o["poly"]) > ROBOT_RADIUS_MM + 230 for o in self.obstacles)
                if far_from_robot and apart and clear:
                    break
            self.cubes.append({
                "id": qr_id, "x": x, "y": y, "yaw": self.rng.uniform(-45, 45),
                "size": float(item.get("cube_size_mm") or self.s.CUBE_SIZE_MM),
                "qr": float(item.get("qr_size_mm") or self.s.QR_SIZE_MM),
                "pick": item.get("allowed_action") == "PICK",
            })

    def _spawn_obstacles(self):
        half = self.arena / 2
        gap = 2 * ROBOT_RADIUS_MM + 120   # free corridor so the robot can pass between obstacles
        self.obstacles = []
        for k in range(self.n_obstacles):
            label, shape, (s1, s2), (h0, h1), color = OBSTACLE_TYPES[k % len(OBSTACLE_TYPES)]
            height = self.rng.uniform(h0, h1)
            yaw = self.rng.uniform(0, math.pi)
            if shape == "box":
                w, d = self.rng.uniform(*s1) / 2, self.rng.uniform(*s2) / 2
                local = [(w, d), (-w, d), (-w, -d), (w, -d)]
            else:
                r = self.rng.uniform(*s1)
                local = [(r * math.cos(a), r * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 20, endpoint=False)]
            radius = max(math.hypot(px, py) for px, py in local)
            for _ in range(300):
                lim = half - radius - gap
                x, y = self.rng.uniform(-lim, lim), self.rng.uniform(-lim, lim)
                if math.hypot(x - self.robot[0], y - self.robot[1]) < radius + 600:
                    continue
                if all(math.hypot(x - o["x"], y - o["y"]) > radius + o["radius"] + gap for o in self.obstacles):
                    break
            else:
                continue  # room too full, skip this one
            c, s = math.cos(yaw), math.sin(yaw)
            poly = [(x + c * px - s * py, y + s * px + c * py) for px, py in local]  # CCW
            self.obstacles.append({"label": label, "shape": shape, "x": x, "y": y, "radius": radius,
                                   "height": height, "color": color, "poly": poly})

    def remaining_pickable(self):
        return sum(c["pick"] for c in self.cubes)

    def remove(self, qr_id):
        before = len(self.cubes)
        self.cubes = [c for c in self.cubes if c["id"] != qr_id]
        return len(self.cubes) != before

    def _collides(self, x, y):
        lim = self.arena / 2 - ROBOT_RADIUS_MM
        if abs(x) > lim or abs(y) > lim:
            return True
        return any(_point_poly_distance(x, y, o["poly"]) < ROBOT_RADIUS_MM for o in self.obstacles)

    def step(self, dt, drive):
        left, right = drive
        v = (left + right) / 2.0 * SPEED_SCALE
        omega = (right - left) * SPEED_SCALE / WHEEL_BASE_MM
        x, y, th = self.robot
        th += omega * dt
        nx, ny = x + v * math.cos(th) * dt, y + v * math.sin(th) * dt
        # Bumping into something: slide along it if possible, otherwise stay put.
        for cx, cy in ((nx, ny), (nx, y), (x, ny), (x, y)):
            if not self._collides(cx, cy) or (cx, cy) == (x, y):
                x, y = cx, cy
                break
        self.robot = [x, y, th]

    def sensors(self):
        """Ultrasonic distances (cm) from the robot to the nearest wall or obstacle."""
        x, y, th = self.robot
        half = self.arena / 2
        corners = [(-half, -half), (half, -half), (half, half), (-half, half)]
        segments = list(zip(corners, corners[1:] + corners[:1]))
        for o in self.obstacles:
            p = o["poly"]
            segments += list(zip(p, p[1:] + p[:1]))
        out = {}
        for name, rel in (("front", 0), ("left", 90), ("right", -90), ("back", 180)):
            best = float("inf")
            for cone in SENSOR_CONE_DEG:
                a = th + math.radians(rel + cone)
                dx, dy = math.cos(a), math.sin(a)
                for a_pt, b_pt in segments:
                    t = _ray_segment(x, y, dx, dy, a_pt, b_pt)
                    if t is not None and t < best:
                        best = t
            out[name] = max(2.0, (best - SENSOR_OFFSET_MM[name]) / 10.0)
        return out

    # ------------------------------------------------------------------ geometry
    def world_to_base(self, p):
        x, y, th = self.robot
        dx, dy = p[0] - x, p[1] - y
        c, s = math.cos(-th), math.sin(-th)
        return np.array([c * dx - s * dy, s * dx + c * dy, p[2]])

    def project(self, pts_base):
        """Base-frame points -> pixels, or None if any point is behind the camera."""
        pts_cam = (np.asarray(pts_base, float) - self.ext.t) @ self.ext.R  # == R.T @ (p - t)
        if np.any(pts_cam[:, 2] < 30):
            return None
        px, _ = cv2.projectPoints(pts_cam, np.zeros(3), np.zeros(3), self.cam.camera_matrix, self.cam.dist_coeffs)
        px = px.reshape(-1, 2)
        if np.any(np.abs(px) > 20000):
            return None
        return px

    def _fill_world_poly(self, img, pts_world, color, edge=None):
        """Fill a 3-D world polygon, clipped at the camera near plane (stays visible up close)."""
        base = np.array([self.world_to_base(p) for p in pts_world])
        cam = _clip_near((base - self.ext.t) @ self.ext.R, NEAR_CLIP_MM)
        if len(cam) < 3:
            return
        px, _ = cv2.projectPoints(cam, np.zeros(3), np.zeros(3), self.cam.camera_matrix, self.cam.dist_coeffs)
        px = np.clip(px.reshape(-1, 2), -50000, 50000).round().astype(np.int32)
        cv2.fillPoly(img, [px], color, cv2.LINE_AA)
        if edge is not None:
            cv2.polylines(img, [px], True, edge, 1, cv2.LINE_AA)

    # ------------------------------------------------------------------ rendering
    def _draw_segment(self, img, a, b, color, thick=1, n=24):
        pts = [self.world_to_base(a + (b - a) * t) for t in np.linspace(0, 1, n)]
        for p, q in zip(pts, pts[1:]):
            px = self.project([p, q])
            if px is not None:
                cv2.line(img, tuple(px[0].astype(int)), tuple(px[1].astype(int)), color, thick, cv2.LINE_AA)

    def render(self):
        img = np.empty((self.h, self.w, 3), np.uint8)
        img[:] = FLOOR_BGR
        half = self.arena / 2

        # Floor grid (gives a sense of motion).
        for g in np.arange(-half, half + 1, 250.0):
            self._draw_segment(img, np.array([g, -half, 0.0]), np.array([g, half, 0.0]), GRID_BGR)
            self._draw_segment(img, np.array([-half, g, 0.0]), np.array([half, g, 0.0]), GRID_BGR)

        # Walls, drawn as vertical strips.
        corners = [(-half, -half), (half, -half), (half, half), (-half, half)]
        for (x1, y1), (x2, y2) in zip(corners, corners[1:] + corners[:1]):
            for t0, t1 in zip(np.linspace(0, 1, 40)[:-1], np.linspace(0, 1, 40)[1:]):
                a = (x1 + (x2 - x1) * t0, y1 + (y2 - y1) * t0)
                b = (x1 + (x2 - x1) * t1, y1 + (y2 - y1) * t1)
                quad = [self.world_to_base((a[0], a[1], 0)), self.world_to_base((b[0], b[1], 0)),
                        self.world_to_base((b[0], b[1], WALL_HEIGHT_MM)), self.world_to_base((a[0], a[1], WALL_HEIGHT_MM))]
                px = self.project(quad)
                if px is not None:
                    cv2.fillConvexPoly(img, px.astype(np.int32), WALL_BGR, cv2.LINE_AA)

        # Obstacles and cubes, far to near (painter's algorithm).
        cam_world = self._camera_world()
        items = [("cube", c, c["x"], c["y"]) for c in self.cubes] + \
                [("obstacle", o, o["x"], o["y"]) for o in self.obstacles]
        items.sort(key=lambda it: -math.hypot(it[2] - cam_world[0], it[3] - cam_world[1]))
        for kind, obj, _, _ in items:
            if kind == "cube":
                self._draw_cube(img, obj, cam_world)
            else:
                self._draw_obstacle(img, obj, cam_world)
        return img

    def _camera_world(self):
        x, y, th = self.robot
        cx, cy = self.s.CAMERA_POSITION_MM[0], self.s.CAMERA_POSITION_MM[1]
        return (x + cx * math.cos(th) - cy * math.sin(th), y + cx * math.sin(th) + cy * math.cos(th),
                self.s.CAMERA_POSITION_MM[2])

    @staticmethod
    def _shade(color, normal):
        k = 0.45 + 0.55 * max(0.0, float(np.dot(normal, LIGHT_DIR)))
        return tuple(int(c * k) for c in color)

    def _draw_obstacle(self, img, obs, cam_world):
        """Convex prism: visible side faces, then the top if the camera is above it."""
        poly, h, color = obs["poly"], obs["height"], obs["color"]
        edge = tuple(int(c * 0.35) for c in color)
        n = len(poly)
        for i in range(n):
            (ax, ay), (bx, by) = poly[i], poly[(i + 1) % n]
            normal = np.array([by - ay, -(bx - ax), 0.0])
            normal /= np.linalg.norm(normal)
            mid = np.array([(ax + bx) / 2, (ay + by) / 2, h / 2])
            if np.dot(normal, np.asarray(cam_world) - mid) <= 0:
                continue  # facing away from the camera
            quad = [(ax, ay, 0.0), (bx, by, 0.0), (bx, by, h), (ax, ay, h)]
            self._fill_world_poly(img, quad, self._shade(color, normal),
                                  edge if obs["shape"] == "box" else None)
        if cam_world[2] > h:
            self._fill_world_poly(img, [(px, py, h) for px, py in poly],
                                  self._shade(color, np.array([0.0, 0.0, 1.0])), edge)

    def _draw_cube(self, img, cube, cam_world):
        h = cube["size"] / 2
        center = np.array([cube["x"], cube["y"], h])
        yaw = math.radians(cube["yaw"])
        up = np.array([0.0, 0.0, 1.0])
        fwd = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        left = np.array([-math.sin(yaw), math.cos(yaw), 0.0])

        top = [center + up * h + sx * fwd * h + sy * left * h for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
        px = self.project([self.world_to_base(p) for p in top])
        if px is not None:
            cv2.fillConvexPoly(img, px.astype(np.int32), TOP_BGR, cv2.LINE_AA)

        if cube["id"] not in self.textures:
            self.textures[cube["id"]] = make_face_texture(cube["id"], cube["size"], cube["qr"])
        tex = self.textures[cube["id"]]
        n_px = tex.shape[0]
        src = np.float32([[0, 0], [n_px, 0], [n_px, n_px], [0, n_px]])

        for k in range(4):  # QR label on all four sides
            a = yaw + k * math.pi / 2
            n = np.array([math.cos(a), math.sin(a), 0.0])
            face = center + n * h
            if np.dot(n, np.asarray(cam_world) - face) <= 0:
                continue  # facing away from the camera
            x_ax = np.cross(up, n)
            quad = [face - h * x_ax + h * up, face + h * x_ax + h * up,
                    face + h * x_ax - h * up, face - h * x_ax - h * up]
            px = self.project([self.world_to_base(p) for p in quad])
            if px is None:
                continue
            m = cv2.getPerspectiveTransform(src, px.astype(np.float32))
            cv2.warpPerspective(tex, m, (self.w, self.h), dst=img,
                                flags=cv2.INTER_AREA, borderMode=cv2.BORDER_TRANSPARENT)

    def draw_map(self, img, size=260, margin=10):
        """Top-down mini map in the top-right corner of img."""
        m = np.full((size, size, 3), 40, np.uint8)
        scale = (size - 20) / self.arena

        def to_px(x, y):
            return int(size / 2 + x * scale), int(size / 2 - y * scale)

        half = self.arena / 2
        cv2.rectangle(m, to_px(-half, half), to_px(half, -half), (200, 200, 200), 1)
        for o in self.obstacles:
            pts = np.array([to_px(x, y) for x, y in o["poly"]], np.int32)
            cv2.fillPoly(m, [pts], o["color"])
        for c in self.cubes:
            color = (0, 220, 0) if c["pick"] else (0, 0, 230)
            cv2.circle(m, to_px(c["x"], c["y"]), 4, color, -1)
        x, y, th = self.robot
        hf = math.radians(self.s.CAMERA_HFOV_DEG / 2)
        for a in (th - hf, th + hf):
            cv2.line(m, to_px(x, y), to_px(x + 800 * math.cos(a), y + 800 * math.sin(a)), (90, 90, 90), 1)
        cv2.circle(m, to_px(x, y), max(2, int(ROBOT_RADIUS_MM * scale)), (255, 180, 0), 2)
        cv2.line(m, to_px(x, y), to_px(x + 200 * math.cos(th), y + 200 * math.sin(th)), (255, 180, 0), 2)
        cv2.putText(m, "green=PICK red=IGNORE blocks=obstacles", (5, size - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.32, (200, 200, 200), 1)
        img[margin:margin + size, -size - margin:-margin] = m
        return img
