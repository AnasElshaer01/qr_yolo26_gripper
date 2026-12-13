"""
Webcam calibration with a printed chessboard -> config/camera_calibration.json

    python -m tools.calibrate_camera --cols 9 --rows 6 --square 25

--cols/--rows = INNER corners of the chessboard, --square = square size in mm
(measure the printout). Hold the board at different angles and distances:
    c = capture the current view (when corners are drawn)
    k = compute and save (needs at least 10 captures)
    q = quit
"""
import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from config import settings as S  # noqa: E402
from vision.camera import open_camera  # noqa: E402


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--cols", type=int, default=9)
    p.add_argument("--rows", type=int, default=6)
    p.add_argument("--square", type=float, default=25.0, help="square size in mm")
    p.add_argument("--camera", type=int, default=S.CAMERA_INDEX)
    args = p.parse_args()

    pattern = (args.cols, args.rows)
    objp = np.zeros((args.cols * args.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * args.square
    obj_points, img_points = [], []

    cam = open_camera(args.camera, S.FRAME_WIDTH, S.FRAME_HEIGHT)
    size = None
    while True:
        ok, frame = cam.read()
        if not ok:
            break
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        size = gray.shape[::-1]
        found, corners = cv2.findChessboardCornersSB(gray, pattern)
        view = frame.copy()
        if found:
            cv2.drawChessboardCorners(view, pattern, corners, found)
        cv2.putText(view, f"captures: {len(obj_points)}  c=capture k=compute q=quit", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.imshow("calibration", view)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        if key == ord("c") and found:
            obj_points.append(objp)
            img_points.append(corners)
            print(f"captured {len(obj_points)}")
        if key == ord("k"):
            if len(obj_points) < 10:
                print("need at least 10 captures")
                continue
            rms, k, dist, _, _ = cv2.calibrateCamera(obj_points, img_points, size, None, None)
            out = ROOT / S.CAMERA_CALIBRATION_FILE
            out.write_text(json.dumps({
                "image_size": list(size),
                "camera_matrix": k.tolist(),
                "dist_coeffs": dist.reshape(-1).tolist(),
                "rms_px": rms,
            }, indent=2))
            print(f"RMS reprojection error {rms:.3f} px (good < 0.5). Saved {out}")
            break
    cam.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
