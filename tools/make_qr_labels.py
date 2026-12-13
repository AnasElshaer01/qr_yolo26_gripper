"""
Make printable QR labels for the cubes.

    python -m tools.make_qr_labels                 # every ID in config/object_registry.json
    python -m tools.make_qr_labels ITEM_001 ITEM_005 --size 40

Writes labels/<ID>.png at 300 dpi. Print at 100 % scale (no "fit to page") and
measure the black square: it must equal QR_SIZE_MM (or the item's qr_size_mm).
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

DPI = 300


def make_label(text, size_mm):
    qr = cv2.QRCodeEncoder.create().encode(text)
    ys, xs = np.where(qr == 0)
    qr = qr[ys.min():ys.max() + 1, xs.min():xs.max() + 1]          # black square only
    side_px = int(round(size_mm / 25.4 * DPI))
    qr = cv2.resize(qr, (side_px, side_px), interpolation=cv2.INTER_NEAREST)
    margin = int(round(side_px * 0.15))                              # white quiet zone
    canvas = np.full((side_px + 2 * margin + 60, side_px + 2 * margin), 255, np.uint8)
    canvas[margin:margin + side_px, margin:margin + side_px] = qr
    cv2.putText(canvas, f"{text}  ({size_mm:g} mm)", (margin, side_px + margin + 40),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, 0, 2)
    return canvas


def main():
    registry = json.loads((ROOT / "config" / "object_registry.json").read_text())
    p = argparse.ArgumentParser()
    p.add_argument("ids", nargs="*", help="QR payloads (default: all registry IDs)")
    p.add_argument("--size", type=float, help="QR side in mm (default: registry / settings)")
    args = p.parse_args()

    out_dir = ROOT / "labels"
    out_dir.mkdir(exist_ok=True)
    for qr_id in args.ids or list(registry):
        size = args.size or float(registry.get(qr_id, {}).get("qr_size_mm") or S.QR_SIZE_MM)
        path = out_dir / f"{qr_id}.png"
        cv2.imwrite(str(path), make_label(qr_id, size))
        print(f"{path}  ({size:g} mm)")


if __name__ == "__main__":
    main()
