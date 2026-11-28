"""Direct trajectory replay fallback for local LeRobot datasets.

WHY THIS EXISTS
---------------
The official ``python -m lerobot.replay`` is always preferred. But it can only
load a dataset whose ``codebase_version`` matches the installed LeRobot:

* a v3.0 dataset (tasks in ``tasks.parquet``) can NOT be loaded by lerobot 0.3.3
  (v2.1), which expects ``tasks.jsonl`` and then calls the Hub even offline;
* a v2.1 dataset can NOT be loaded by lerobot 0.7+.

On a machine with only one LeRobot version installed, the official replay for
the OTHER version starts the robot (it moves to its calibration home pose), then
crashes inside LeRobotDataset and exits — so the arm "goes to default and stops"
with no trajectory played. This module closes that gap.

WHAT IT REUSES (no reinvented motor control)
--------------------------------------------
* The OFFICIAL ``SO101Follower`` driver for connect / send_action / disconnect.
* The project's lerobot-free parquet reader (same one the 回看 tab uses) to get
  the raw action vectors.

It is only selected by ``capture_gui.build_replay_command`` when no interpreter
matching the dataset version is installed. Everything safety-relevant (torque,
calibration, motor protocol) still comes from the official driver.
"""
import argparse
import json
import sys
import time
from pathlib import Path

# Local datasets must never phone home; set before any lerobot/hub import.
import os
os.environ.setdefault("HF_HUB_OFFLINE", "1")
os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")


def _load_actions(root, episode):
    """Return [(frame_index, action_ndarray), ...] for one episode, sorted."""
    import numpy as np
    import pandas as pd

    frames = []
    for f in sorted((Path(root) / "data").rglob("*.parquet")):
        try:
            df = pd.read_parquet(f, columns=["episode_index", "frame_index",
                                             "action", "timestamp"])
        except Exception:
            continue
        sub = df[df["episode_index"] == int(episode)]
        if sub.empty:
            continue
        sub = sub.sort_values("frame_index")
        for _, row in sub.iterrows():
            frames.append((int(row["frame_index"]),
                           np.asarray(row["action"], dtype="float32").ravel()))
    frames.sort(key=lambda x: x[0])
    return frames


def main():
    ap = argparse.ArgumentParser(description="Direct replay fallback")
    ap.add_argument("--root", required=True)
    ap.add_argument("--episode", type=int, default=0)
    ap.add_argument("--port", required=True)
    ap.add_argument("--robot-id", default="so101_replay")
    ap.add_argument("--robot-type", default="so101_follower")
    ap.add_argument("--fps", type=float, default=0,
                    help="override dataset fps (0 = use info.json)")
    ap.add_argument("--dry-run", action="store_true",
                    help="read the dataset and print frame count without motors")
    args = ap.parse_args()

    root = Path(args.root)
    info_path = root / "meta" / "info.json"
    if not info_path.is_file():
        print(f"[replay] 不是数据集（缺 meta/info.json）：{root}", flush=True)
        return 2
    info = json.loads(info_path.read_text(encoding="utf-8"))
    fps = float(args.fps or info.get("fps") or 30)
    names = ((info.get("features") or {}).get("action") or {}).get("names") or []

    frames = _load_actions(root, args.episode)
    if not frames:
        print(f"[replay] episode {args.episode} 没有可回放的帧", flush=True)
        return 3
    print(f"[replay] {root.name} ep{args.episode}: {len(frames)} 帧 @ {fps:.1f}fps"
          + (f"，动作键 {names}" if names else ""), flush=True)

    if args.dry_run:
        return 0

    # Official driver — the same class lerobot.replay uses.
    from lerobot.robots import make_robot_from_config
    if args.robot_type == "so101_follower":
        from lerobot.robots.so101_follower import SO101FollowerConfig as Cfg
    else:
        print(f"[replay] 不支持的 robot.type={args.robot_type}", flush=True)
        return 4
    robot = make_robot_from_config(Cfg(port=args.port, id=args.robot_id,
                                       use_degrees=False))
    try:
        robot.connect()
        print("[replay] 已连接，开始回放轨迹（按 Ctrl+C 中止）", flush=True)
        interval = 1.0 / max(1.0, fps)
        for i, (_fi, act) in enumerate(frames):
            action = {n: float(v) for n, v in zip(names, act)}
            robot.send_action(action)
            if i % 30 == 0:
                print(f"[replay] {i+1}/{len(frames)}", flush=True)
            time.sleep(interval)
        print("[replay] 回放完成", flush=True)
    except KeyboardInterrupt:
        print("[replay] 已中止", flush=True)
    finally:
        try:
            robot.disconnect()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
