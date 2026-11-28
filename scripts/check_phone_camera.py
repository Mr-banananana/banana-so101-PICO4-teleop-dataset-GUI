"""Check a phone camera stream over WiFi before ACT recording.

Measures real (decoded) FPS, resolution, frame gaps, and decodes a short
sample so you know the stream is usable for data collection. No robot, no
serial, no lerobot needed.

Usage:
  python -m scripts.check_phone_camera --url http://<camera-ip>:8080/video
  python -m scripts.check_phone_camera --url http://<camera-ip>:8080/video --seconds 15
  python -m scripts.check_phone_camera --index 0        # local webcam fallback
"""
import argparse
import statistics
import sys
import time

import cv2


def probe(url, index, seconds, verbose):
    source = url if url else index
    cap = cv2.VideoCapture(source)
    if not cap.isOpened():
        print(f"[cam] ERROR: cannot open {source}")
        return 2
    reported_fps = cap.get(cv2.CAP_PROP_FPS)
    reported_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    reported_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f"[cam] opened {source}; reported {reported_w}x{reported_h} @ {reported_fps:.1f} fps")

    stamps = []
    shapes = []
    warmup_frames = 5          # skip first frames: LensCast emits a preview-sized first frame
    started = time.monotonic()
    last_print = started
    while time.monotonic() - started < seconds:
        ok, frame = cap.read()
        if not ok:
            print("[cam] read failed mid-stream")
            break
        if len(shapes) < warmup_frames:
            shapes.append(frame.shape[:2][::-1])  # warm up; don't timestamp yet
            continue
        stamps.append(time.monotonic())
        shapes.append(frame.shape[:2][::-1])
        if verbose and stamps[-1] - last_print >= 2.0:
            dt = stamps[-1] - stamps[0] if len(stamps) > 1 else 1.0
            print(f"[cam] {len(stamps)} frames, ~{len(stamps)/dt:.1f} fps")
            last_print = stamps[-1]
    cap.release()

    if len(stamps) < 2:
        print("[cam] ERROR: fewer than 2 frames decoded")
        return 2
    gaps = [b - a for a, b in zip(stamps, stamps[1:])]
    elapsed = stamps[-1] - stamps[0]
    fps = (len(stamps) - 1) / elapsed if elapsed > 0 else 0.0
    unique_shapes = sorted(set(shapes[warmup_frames:]))
    print(f"[cam] decoded {len(stamps)} frames in {elapsed:.2f}s -> {fps:.1f} fps (reported {reported_fps:.1f})")
    print(f"[cam] frame interval: median {statistics.median(gaps)*1000:.1f} ms, "
          f"p95 {sorted(gaps)[int(len(gaps)*0.95)]*1000:.1f} ms, max {max(gaps)*1000:.1f} ms")
    print(f"[cam] resolutions seen: {unique_shapes}")

    problems = []
    if fps < 20:
        problems.append(f"real fps {fps:.1f} < 20; too few distinct images for 30Hz ACT pairing")
    if len(unique_shapes) > 1:
        problems.append("resolution changed mid-stream")
    if reported_fps and fps < reported_fps * 0.6 and not url:
        problems.append("local camera underperforming its reported fps")
    if max(gaps) > 0.2:
        problems.append(f"max gap {max(gaps):.2f}s exceeds 200ms; WiFi jitter too high for 30Hz pairing")

    if problems:
        print("[cam] FAIL:")
        for p in problems:
            print(f"  - {p}")
        return 1
    print("[cam] PASS — stream usable for ACT recording (target 480x640, 30fps)")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--url", help="MJPEG url, e.g. http://<camera-ip>:8080/video")
    src.add_argument("--index", type=int, help="local camera index (fallback test)")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()
    return probe(args.url, args.index, args.seconds, args.verbose)


if __name__ == "__main__":
    raise SystemExit(main())
