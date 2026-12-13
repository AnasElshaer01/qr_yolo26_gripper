"""
Camera obstacle detector for the virtual world.

The COCO YOLO model does not know rendered boxes, bins and pillars, so in
virtual mode obstacles are found from the image itself: anything clearly
coloured (saturated) on the grey floor / walls is an obstacle. QR cubes are
black and white, so they are never picked up here.

Returns detections in the same format as YoloDetector.detect(), so the scene
builder and navigation treat them exactly like YOLO obstacles.
"""
import cv2
import numpy as np

# OpenCV hue range is 0..179.
HUE_BANDS = [
    ("red", [(0, 8), (165, 179)]),
    ("orange/brown", [(9, 20)]),
    ("yellow", [(21, 35)]),
    ("green", [(36, 85)]),
    ("blue", [(86, 128)]),
    ("purple", [(129, 164)]),
]


class ColorObstacleDetector:
    def __init__(self, min_saturation=80, min_value=35, min_area_px=500):
        self.min_s = min_saturation
        self.min_v = min_value
        self.min_area = min_area_px
        self.open_k = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        self.close_k = cv2.getStructuringElement(cv2.MORPH_RECT, (9, 9))

    def detect(self, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        detections = []
        for name, ranges in HUE_BANDS:
            mask = np.zeros(frame.shape[:2], np.uint8)
            for h0, h1 in ranges:
                mask |= cv2.inRange(hsv, (h0, self.min_s, self.min_v), (h1, 255, 255))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.open_k)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.close_k)
            n, _, stats, _ = cv2.connectedComponentsWithStats(mask)
            for i in range(1, n):
                x, y, w, h, area = stats[i]
                if area < self.min_area:
                    continue
                detections.append({
                    "class_id": -1,
                    "class_name": f"{name} obstacle",
                    "confidence": float(min(1.0, area / float(w * h))),  # how solid the blob is
                    "bbox": [int(x), int(y), int(x + w), int(y + h)],
                })
        return detections
