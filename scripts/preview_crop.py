"""Generate crop candidates from a captured frame so you can choose the ACT observation ROI.

Produces a side-by-side image in artifacts/pico-teleop/crop-candidates.jpg:
  A  original (480x640)
  B  center crop to 480x480 (drops bottom clutter, minimal)
  C  upper-center crop 400x400 then resize to 480x480 (drops bottom + side clutter)
  D  rotated 90deg CW to landscape 640x480 (if desk runs vertically)

All outputs are resized to 480x480 except D (640x480) so you can compare.
Pick the one where: small box + big box + gripper approach are all visible,
background clutter minimized, and the desk edges are roughly horizontal/vertical.

Usage:
  python -m scripts.preview_crop [frame_path]
"""
import sys
from pathlib import Path

import cv2
import numpy as np

DEFAULT = Path("artifacts/pico-teleop/preflight-frame.jpg")
OUT = Path("artifacts/pico-teleop/crop-candidates.jpg")


def tile(img, label, size=(480, 480)):
    img = cv2.resize(img, size, interpolation=cv2.INTER_AREA)
    canvas = np.full((size[1] + 34, size[0], 3), 245, np.uint8)
    canvas[34:] = img
    cv2.putText(canvas, label, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, .7, (20, 20, 20), 2)
    return canvas


def main():
    src = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT
    im = cv2.imread(str(src))
    if im is None:
        print(f"cannot read {src}")
        return 2
    h, w = im.shape[:2]

    a = im.copy()

    # B: center crop to square, keeping upper 2/3 where the workspace is
    side = min(w, h)
    y0 = int(h * 0.08)
    b = im[y0:y0 + side, (w - side) // 2:(w - side) // 2 + side]

    # C: tighter crop around the observed workspace (box + arm), then square
    x0, x1 = int(w * 0.10), int(w * 0.92)
    y0c, y1c = int(h * 0.18), int(h * 0.72)
    c = im[y0c:y1c, x0:x1]

    # D: rotate so the long desk axis becomes horizontal
    d = cv2.rotate(im, cv2.ROTATE_90_CLOCKWISE)

    tiles = [
        tile(a, "A original"),
        tile(b, "B center square crop"),
        tile(c, "C tight workspace crop"),
        tile(d, "D rotated 90 CW"),
    ]
    # 2x2 grid
    top = np.hstack(tiles[:2])
    bottom = np.hstack(tiles[2:])
    grid = np.vstack([top, bottom])
    OUT.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(OUT), grid)
    print(f"saved {OUT}  size={grid.shape[1]}x{grid.shape[0]}")
    print("crop C params: x=[%d,%d] y=[%d,%d] of %dx%d" % (x0, x1, y0c, y1c, w, h))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
