"""One-shot preflight check before real-robot ACT recording.

Checks every prerequisite that can be verified from the PC:
  1. Phone MJPEG stream reachable and decodable at usable frame rate
  2. LeRobot importable (dataset writing / training available)
  3. Teleop service health (if started)
  4. Output directory writable

Usage:
  python -m scripts.preflight --camera-url http://<phone-ip>:8080/stream
  python -m scripts.preflight --camera-url ... --export-frame
"""
import argparse
import json
import os
import sys
import time
import urllib.request
from pathlib import Path

import cv2

CAMERA_URL = os.environ.get("SO101_CAMERA_URL", "").strip()  # set it, or pass --camera-url
TELEOP_HEALTH = "http://127.0.0.1:8443/health"
DATA_ROOT = Path(os.environ.get("SO101_DATA_DIR", "data")).expanduser() / "so101_box_vr"


def check(name, ok, detail):
    mark = "PASS" if ok else "FAIL"
    print(f"[{mark}] {name}: {detail}")
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--camera-url", default=CAMERA_URL,
                    help="MJPEG/RTSP camera URL (or set SO101_CAMERA_URL)")
    ap.add_argument("--export-frame", action="store_true",
                    help="save a decoded frame to artifacts/pico-teleop/preflight-frame.jpg")
    args = ap.parse_args()
    if not args.camera_url:
        print("[FAIL] camera url: 未配置。用 --camera-url 或环境变量 SO101_CAMERA_URL 指定推流地址")
        return 1
    fails = 0

    # 1. Phone stream
    try:
        status = json.loads(urllib.request.urlopen(
            args.camera_url.replace("/stream", "/api/status"), timeout=5).read())
        active = status["streaming"]["isActive"]
        fails += check("phone stream active", active,
                       f"isActive={active}, res={status.get('camera')}")
    except Exception as exc:
        fails += check("phone stream active", False, f"{type(exc).__name__}: {exc}")

    try:
        cap = cv2.VideoCapture(args.camera_url)
        stamps = []
        frame = None
        for _ in range(30):
            ok, frame = cap.read()
            if ok and len(stamps) >= 5:
                stamps.append(time.monotonic())
            elif ok:
                stamps.append(time.monotonic())
        cap.release()
        if len(stamps) >= 2:
            elapsed = stamps[-1] - stamps[0]
            fps = (len(stamps) - 1) / elapsed
            fails += check("phone stream decodable", fps >= 20,
                           f"{fps:.1f} fps, shape={None if frame is None else frame.shape[:2][::-1]}")
            if args.export_frame and frame is not None:
                out = Path("artifacts/pico-teleop/preflight-frame.jpg")
                out.parent.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(out), frame)
                print(f"[INFO] frame exported to {out}")
        else:
            fails += check("phone stream decodable", False, "too few frames")
    except Exception as exc:
        fails += check("phone stream decodable", False, f"{type(exc).__name__}: {exc}")

    # 2. LeRobot
    try:
        import lerobot
        from lerobot.datasets import LeRobotDataset
        fails += check("lerobot importable", True, f"v{getattr(lerobot,'__version__','?')}")
    except Exception as exc:
        fails += check("lerobot importable", False, f"{type(exc).__name__}: {exc}")

    # 3. Teleop service (informational: virtual hardware is fine for dry runs)
    try:
        health = json.loads(urllib.request.urlopen(TELEOP_HEALTH, timeout=2).read())
        print(f"[INFO] teleop service: backend={health.get('backend')}, state={health.get('state')}")
    except Exception:
        print("[INFO] teleop service: not running (start PICO真机遥操作.cmd for real data)")

    # 4. Output dir writable
    try:
        DATA_ROOT.mkdir(parents=True, exist_ok=True)
        probe = DATA_ROOT / ".write_test"
        probe.write_text("ok", encoding="utf-8")
        probe.unlink()
        fails += check("output dir writable", True, str(DATA_ROOT))
    except Exception as exc:
        fails += check("output dir writable", False, f"{type(exc).__name__}: {exc}")

    print("\n" + ("=" * 50))
    if fails == 0:
        print("PREFLIGHT PASS — all PC-side prerequisites ready.")
        print("Remaining (physical): power on arm, verify PICO teleop, fix camera angle/background.")
    else:
        print(f"PREFLIGHT FAIL — {fails} check(s) failed; fix before recording.")
    return 0 if fails == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
