"""
QR-cube picking robot - PC side.

    python main.py                 # test mode: webcam only, everything printed in the terminal
    python main.py --virtual       # no QR printout, no webcam: simulated room + robot + cubes
    python main.py --qr-size 30    # QR shown on a phone screen, black square measured as 30 mm
    python main.py --mode full     # full robot: ESP32 over USB serial (wheels, 4 ultrasonics, 6-servo arm)

Keys in the video window:  q = quit,  p = pause/resume (stops the wheels),
                           r = new random cube layout (virtual mode).
"""
import argparse
import sys
import time

import cv2
import numpy as np

from config import settings as S
from communication.robot import SimulatedRobot, SerialRobot
from decision.mission import Mission, fmt_xyz
from decision.registry import load_registry
from utils.log import log
from vision.camera import open_camera
from vision.pose import CameraModel, CameraExtrinsics, visible_floor_range
from vision.qr_detector import QRDetector
from vision.scene import SceneBuilder


def parse_args():
    p = argparse.ArgumentParser(description="QR-cube picking robot")
    p.add_argument("--mode", choices=["test", "full"], default=S.MODE)
    p.add_argument("--port", help="ESP32 USB serial port (full mode), overrides Wi-Fi")
    p.add_argument("--host", help="ESP32 Wi-Fi IP address (full mode), default from settings")
    p.add_argument("--tcp-port", type=int, help="ESP32 Wi-Fi TCP port (default 8888)")
    p.add_argument("--camera", type=int, default=S.CAMERA_INDEX)
    p.add_argument("--no-yolo", action="store_true", help="QR detection only (faster)")
    p.add_argument("--headless", action="store_true", help="no video window")
    p.add_argument("--sim-sensors", metavar="F[,L,R,B]",
                   help="test mode: fake front ultrasonic reading in cm, e.g. 25 (or F,L,R,B)")
    p.add_argument("--virtual", action="store_true",
                   help="simulated room, robot and QR cubes - no printed QR, webcam or ESP32 needed")
    p.add_argument("--seed", type=int, help="virtual mode: fixed random cube layout")
    p.add_argument("--qr-size", type=float, metavar="MM",
                   help="override the QR side length for every ID, e.g. a QR shown on a phone screen")
    return p.parse_args()


def draw_overlay(frame, scene, decision, mode, sensors, paused):
    h, w = frame.shape[:2]
    half = S.VISION_CORRIDOR_FRAC / 2.0
    for x in (int(w * (0.5 - half)), int(w * (0.5 + half))):
        cv2.line(frame, (x, int(h * S.VISION_OBSTACLE_NEAR_FRAC)), (x, h), (80, 80, 80), 1)
    cv2.line(frame, (0, int(h * S.VISION_OBSTACLE_NEAR_FRAC)), (w, int(h * S.VISION_OBSTACLE_NEAR_FRAC)), (80, 80, 80), 1)

    for o in scene["obstacles"]:
        x1, y1, x2, y2 = o["bbox"]
        color = (0, 0, 255) if o["near"] and o["zone"] == "CENTER" else (0, 165, 255)
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
        cv2.putText(frame, f'OBST {o["label"]} {o["zone"]}{" NEAR" if o["near"] else ""}',
                    (x1, max(15, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

    for t in scene["targets"]:
        pts = t.detection["corners"].astype(np.int32)
        confirmed = t.hits >= S.CONFIRM_FRAMES
        color = (0, 255, 0) if confirmed else (0, 255, 255)
        cv2.polylines(frame, [pts], True, color, 3)
        x, y = t.detection["center"]
        cv2.circle(frame, (x, y), 5, color, -1)
        lines = [f"{t.qr_id} {'CONFIRMED' if confirmed else f'{t.hits}/{S.CONFIRM_FRAMES}'}",
                 f"x{t.xyz[0]:+.0f} y{t.xyz[1]:+.0f} z{t.xyz[2]:+.0f} mm",
                 f"d {t.distance_mm:.0f}mm  b {t.bearing_deg:+.0f}deg"]
        for i, text in enumerate(lines):
            cv2.putText(frame, text, (x + 10, y - 30 + 18 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

    status = [f"MODE {mode.upper()}{'  PAUSED' if paused else ''}",
              f"STATE {decision['state']}  ACTION {decision['action']}",
              decision["reason"][:80]]
    if sensors:
        f_str = "--" if sensors.get("front") is None else f"{sensors['front']:.0f}"
        status.append(f"US front {f_str} cm")
    for i, text in enumerate(status):
        cv2.putText(frame, text, (10, 24 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
        cv2.putText(frame, text, (10, 24 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
    return frame


def log_scene(scene):
    for t in scene["targets"]:
        m = t.measurement
        c = m["camera_xyz"]
        state = "CONFIRMED" if t.hits >= S.CONFIRM_FRAMES else f"confirming {t.hits}/{S.CONFIRM_FRAMES}"
        log("DETECT",
            f"{t.qr_id} ({t.item.get('name', '?')}) PICKABLE | px {t.detection['center']} "
            f"side {t.detection['side_px']:.0f}px | camera (x={c[0]:+.0f}, y={c[1]:+.0f}, z={c[2]:+.0f}) mm | "
            f"base {fmt_xyz(t.xyz)} | dist {t.distance_mm:.0f}mm bearing {t.bearing_deg:+.1f}deg | "
            f"yaw {t.cube_yaw:+.0f}deg label on {m['label_face']} | {state}",
            throttle_key=f"det:{t.qr_id}", every_s=S.PRINT_INTERVAL_S)
    for o in scene["obstacles"]:
        log("OBSTACLE", f"{o['label']} conf {o['confidence']:.2f} zone {o['zone']}"
                        f"{' NEAR' if o['near'] else ''} bbox {o['bbox']} -> avoid",
            throttle_key=f"obs:{o['label']}:{o['zone']}", every_s=S.PRINT_INTERVAL_S * 2)


def main():
    args = parse_args()
    if args.sim_sensors:
        vals = [float(v) for v in args.sim_sensors.split(",")]
        S.SIM_SENSORS_CM = {"front": vals[0], "left": None, "right": None, "back": None}
    show = S.SHOW_WINDOW and not args.headless

    registry = load_registry()
    if args.qr_size:
        S.QR_SIZE_MM = args.qr_size
        for item in registry.values():
            item.pop("qr_size_mm", None)
    if args.virtual and args.mode == "full":
        sys.exit("--virtual cannot be combined with --mode full")
    mode_name = "virtual" if args.virtual else args.mode

    world = camera = None
    if args.virtual:
        from vision.virtual_world import VirtualWorld
        world = VirtualWorld(S, registry, S.FRAME_WIDTH, S.FRAME_HEIGHT, seed=args.seed)
        w, h = S.FRAME_WIDTH, S.FRAME_HEIGHT
        cam_model = world.cam  # must match the renderer, not the real webcam calibration
    else:
        camera = open_camera(args.camera, S.FRAME_WIDTH, S.FRAME_HEIGHT)
        ok, frame = camera.read()
        if not ok:
            sys.exit("Camera opened but returned no frame.")
        h, w = frame.shape[:2]
        cam_model = CameraModel.load(S.CAMERA_CALIBRATION_FILE, w, h, S.CAMERA_HFOV_DEG)
    extrinsics = CameraExtrinsics(S.CAMERA_POSITION_MM, S.CAMERA_PITCH_DEG, S.CAMERA_YAW_DEG)
    scene_builder = SceneBuilder(S, registry, cam_model, extrinsics)
    qr_detector = QRDetector()
    yolo = None
    if args.virtual:
        # COCO YOLO cannot recognise rendered boxes/bins/pillars: find them by colour instead.
        from vision.color_obstacle_detector import ColorObstacleDetector
        yolo = ColorObstacleDetector()
    elif S.USE_YOLO and not args.no_yolo:
        from vision.yolo_detector import YoloDetector
        yolo = YoloDetector(S.MODEL_PATH, S.CONFIDENCE)

    if args.mode == "full":
        robot = SerialRobot(S, port=args.port, host=args.host, tcp_port=args.tcp_port)
        robot.connect()
        mission = Mission(S, robot, require_sensors=True)
    elif args.virtual:
        robot = SimulatedRobot(S, sensor_source=world.sensors)
        mission = Mission(S, robot, require_sensors=True)
    else:
        robot = SimulatedRobot(S)
        mission = Mission(S, robot, require_sensors=False, forget_collected_s=S.TEST_FORGET_COLLECTED_S)

    log("STATE", f"mode={mode_name.upper()} camera={w}x{h} intrinsics: {cam_model.source}")
    near, far = visible_floor_range(cam_model, extrinsics, w, h, z_mm=S.CUBE_SIZE_MM / 2)
    log("STATE", f"camera sees cubes straight ahead from {near:.0f} mm to "
                 f"{'horizon' if far is None else f'{far:.0f} mm'}; arm reach window "
                 f"{S.REACH_MIN_MM:.0f}-{S.REACH_MAX_MM:.0f} mm")
    if near > S.REACH_MIN_MM + 30 or (far is not None and far < S.REACH_MAX_MM):
        log("WARN", "camera does not see the whole reach window: tilt the camera down / mount it "
                    "higher, or update CAMERA_POSITION_MM / CAMERA_PITCH_DEG / REACH_*_MM in settings")
    log("STATE", f"obstacle detector {'off' if not yolo else ('colour (virtual)' if args.virtual else 'YOLO')} | registry: " +
        ", ".join(f"{k}={v.get('allowed_action')}" for k, v in registry.items()))
    if args.virtual:
        log("STATE", f"VIRTUAL MODE: simulated {world.arena / 1000:.0f}x{world.arena / 1000:.0f} m room with "
                     f"{len(world.cubes)} QR cubes and {len(world.obstacles)} obstacles. The robot explores, avoids "
                     "walls and obstacles (camera + simulated ultrasonics), finds cubes with the real QR detector "
                     "and picks them. Keys: q quit, p pause, r new layout.")
    elif args.mode == "test":
        log("STATE", "TEST MODE: no hardware. Commands are printed as [TX] instead of being sent. "
                     "Hold a QR cube in front of the webcam; move it closer/farther/sideways to see the decisions.")

    paused = False
    decision = {"state": "-", "action": "-", "reason": ""}
    last_t = time.monotonic()
    try:
        while True:
            if world is not None:
                now = time.monotonic()
                world.step(min(now - last_t, 0.1), robot.current_drive)
                last_t = now
                frame = world.render()
            else:
                ok, frame = camera.read()
                if not ok:
                    log("ERROR", "camera frame unavailable")
                    break

            qr_codes = qr_detector.detect(frame)
            detections = yolo.detect(frame) if yolo else []
            scene = scene_builder.update(frame.shape, qr_codes, detections)
            log_scene(scene)

            sensors = robot.sensors()
            if args.mode == "full" or args.virtual:
                if sensors:
                    f_str = "--" if sensors.get("front") is None else f"{sensors['front']:.0f}"
                    log("SENSORS", f"front {f_str} cm", throttle_key="sens", every_s=1.0)
                else:
                    log("WARN", "no fresh ultrasonic SENS from ESP32 (wheels stopped)",
                        throttle_key="sens_miss", every_s=2.0)

            if paused:
                robot.stop()
                decision = {"state": mission.state, "action": "PAUSED", "reason": "press p to resume"}
            else:
                decision = mission.tick(scene, scene_builder.tracks)

            if world is not None:
                for qr_id in list(mission.collected):
                    if world.remove(qr_id):
                        log("STATE", f"virtual: {qr_id} removed from the floor "
                                     f"({world.remaining_pickable()} pickable cubes left)")
                if world.remaining_pickable() == 0 and not robot.busy:
                    log("STATE", "virtual: all cubes collected -> new random layout")
                    world.spawn()
                    mission.collected.clear()

            if show:
                view = draw_overlay(frame, scene, decision, mode_name, sensors, paused)
                if world is not None:
                    world.draw_map(view)
                cv2.imshow("QR cube picker", view)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    break
                if key == ord("p"):
                    paused = not paused
                    log("STATE", "PAUSED" if paused else "RESUMED")
                if key == ord("r") and world is not None:
                    world.spawn()
                    mission.collected.clear()
                    log("STATE", "virtual: new random layout")
    except KeyboardInterrupt:
        pass
    finally:
        log("STATE", "shutting down: stopping wheels")
        robot.close()
        if camera is not None:
            camera.release()
        if show:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
