"""Shared observation cropping for ACT recording AND deployment.

CRITICAL: training and deployment MUST call the same function with the same
preset, otherwise the policy sees a different observation distribution than it
trained on. Never crop only at record time.

Presets (input expected 480x640 BGR/RGB, output square):
  none      - resize whole frame to 480x480 (no crop)
  center    - central 480x480 square
  workspace - tight crop around box + arm, x=[48,393] y=[115,460], then 480x480

Usage in recorder / planner:
    from scripts.act_crop import prepare_frame
    obs = prepare_frame(rgb, preset="workspace")   # -> (480,480,3) uint8
"""
import cv2

WIDTH = HEIGHT = 480


def prepare_frame(rgb, preset="workspace"):
    """Crop/resize a camera frame into the ACT observation tensor.

    Args:
        rgb: uint8 image, HWC, from cv2 (BGR or RGB both fine — no color change here)
        preset: one of none/center/workspace
    Returns:
        uint8 (480,480,3) image
    """
    h, w = rgb.shape[:2]
    if preset == "none":
        out = cv2.resize(rgb, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)
    elif preset == "center":
        side = min(h, w)
        y0 = (h - side) // 2
        x0 = (w - side) // 2
        out = cv2.resize(rgb[y0:y0 + side, x0:x0 + side],
                         (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)
    elif preset == "workspace":
        # Tight square around the observed workspace (scaled from 480x640 frame).
        # x=[48,393], y=[115,460] -> 345x345 square, upscaled to 480x480.
        x0, x1 = int(w * 0.10), int(w * 0.82)
        y0, y1 = int(h * 0.18), int(h * 0.72)
        side = min(x1 - x0, y1 - y0)
        x0 = max(0, min(x0, w - side))
        y0 = max(0, min(y0, h - side))
        out = cv2.resize(rgb[y0:y0 + side, x0:x0 + side],
                         (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)
    else:
        raise ValueError(f"unknown crop preset: {preset}")
    return out
