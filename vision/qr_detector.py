import cv2
import numpy as np


class QRDetector:
    """Finds and decodes QR codes. Returns the 4 corners in OpenCV order:
    top-left, top-right, bottom-right, bottom-left (as printed on the label).

    OpenCV has two QR detectors that succeed on different images: the classic
    one decodes more reliably, the ArUco-based one locates codes better at
    angles. Both are tried and the results merged by payload."""

    def __init__(self):
        self.detectors = [cv2.QRCodeDetector()]
        if hasattr(cv2, "QRCodeDetectorAruco"):
            self.detectors.append(cv2.QRCodeDetectorAruco())

    @staticmethod
    def _entry(payload, corners):
        pts = np.asarray(corners, dtype=np.float32).reshape(4, 2)
        center = pts.mean(axis=0)
        return {
            "payload": payload.strip(),
            "corners": pts,
            "center": (int(center[0]), int(center[1])),
            "side_px": float(np.mean([np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4)])),
        }

    def detect(self, frame):
        found = {}

        def add(payload, corners):
            if payload and payload.strip() and corners is not None:
                key = (payload.strip(), tuple((np.asarray(corners).reshape(4, 2).mean(axis=0) // 40).astype(int)))
                found.setdefault(key, self._entry(payload, corners))

        for detector in self.detectors:
            try:
                ok, infos, points, _ = detector.detectAndDecodeMulti(frame)
            except cv2.error:
                ok, infos, points = False, (), None
            if ok and points is not None:
                for payload, corners in zip(infos, points):
                    add(payload, corners)
            if found:
                return list(found.values())

        # Last resort: single-code decoding (sometimes succeeds where Multi fails).
        try:
            payload, corners, _ = self.detectors[0].detectAndDecode(frame)
            add(payload, corners)
        except cv2.error:
            pass
        return list(found.values())
