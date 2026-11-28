"""把 so101_box_a 回放到真机：直接读 parquet + 自己做单位换算。

为什么不用 `lerobot-replay`：
  1) 本环境 lerobot 0.7.0 的 CODEBASE_VERSION 是 v3.0，而这份数据集是 v2.1，
     LeRobotDataset 会抛 BackwardCompatibilityError（实测）。
  2) 本环境没有 `lerobot.replay` 模块，真实入口是 `lerobot.scripts.lerobot_replay`。
  3) 数据集里 state/action 是「5×弧度 + 夹爪 0~1」，SOFollower 的 send_action 要
     「5×角度 + 夹爪 0~100」。原样喂进去幅度只有 1/57.3，等于原地不动。

前置条件：
  - 遥操作服务已停止（否则串口被占用，报 could not open port）
  - 机械臂上电，串口存在
  - 标定文件 <HF 缓存>/lerobot/calibration/robots/so101_follower/so101_replay.json

用法（在项目根目录执行）：
  .\\.venv-so101-hardware\\Scripts\\python.exe scripts\\replay_so101_direct.py --episode 0 --dry-run
  .\\.venv-so101-hardware\\Scripts\\python.exe scripts\\replay_so101_direct.py --episode 0 --port COM3 --speed 0.5
  .\\.venv-so101-hardware\\Scripts\\python.exe scripts\\replay_so101_direct.py --episode 0 --port COM3 --speed 1.0
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np
import pandas as pd

from lerobot.robots.so_follower import SO101FollowerConfig, SOFollower

MOTORS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
SEND_HZ = 30                 # 靠拢阶段的指令发送频率


def read_episode(root: Path, episode: int):
    """直接按 info.json 的模板拼路径读 parquet，不经过 LeRobotDataset。"""
    info = json.loads((root / "meta" / "info.json").read_text(encoding="utf-8"))
    chunk = episode // int(info["chunks_size"])
    fpath = root / info["data_path"].format(episode_chunk=chunk, episode_index=episode)
    df = pd.read_parquet(fpath, columns=["observation.state", "action"])
    return np.stack(df["action"].values), int(info["fps"])


def to_vec(row: np.ndarray) -> np.ndarray:
    """数据集单位(5×弧度 + 夹爪 0~1) → 驱动单位(5×角度 + 夹爪 0~100)。"""
    out = np.empty(6, dtype=np.float64)
    out[:5] = np.degrees(row[:5])
    out[5] = float(np.clip(row[5], 0.0, 1.0) * 100.0)
    return out


def to_action(vector: np.ndarray) -> dict[str, float]:
    """send_action 只认以 .pos 结尾的键。"""
    return {f"{motor}.pos": float(v) for motor, v in zip(MOTORS, vector)}


def dry_run_report(actions: np.ndarray, fps: int, speed: float) -> None:
    target = np.stack([to_vec(row) for row in actions])
    spread = np.ptp(target, axis=0)
    step = np.abs(np.diff(target, axis=0)).max(axis=0)
    print(f"[dry] 帧数 {len(target)}，原始时长 {len(target) / fps:.2f}s，fps {fps}")
    print("[dry] 首帧 " + " ".join(f"{m}={v:.1f}" for m, v in zip(MOTORS, target[0])))
    print("[dry] 末帧 " + " ".join(f"{m}={v:.1f}" for m, v in zip(MOTORS, target[-1])))
    print("[dry] 行程 " + " ".join(f"{m}={v:.1f}" for m, v in zip(MOTORS, spread)))
    print("[dry] 单帧最大变化 " + " ".join(f"{m}={v:.1f}" for m, v in zip(MOTORS, step))
          + f"（30fps 峰值≈{step.max() * fps:.0f}°/s）")
    print(f"[dry] 按 speed={speed} 播放需 {len(target) / fps / speed:.1f}s")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default=r"D:\WORK\workbuddy_project\遥操作\遥操作项目\data\so101_box_a")
    ap.add_argument("--episode", type=int, default=0)
    ap.add_argument("--port", default="COM3")
    ap.add_argument("--id", default="so101_replay", help="标定文件名（不含 .json）")
    ap.add_argument("--speed", type=float, default=0.5, help="1.0=原速，0.5=半速")
    ap.add_argument("--max-step-deg", type=float, default=8.0, help="单帧单关节最大变化（度）")
    ap.add_argument("--max-relative-target", type=float, default=10.0,
                    help="驱动层每步保护上限（度）")
    ap.add_argument("--ramp-rate", type=float, default=15.0, help="起步靠拢速度（度/秒）")
    ap.add_argument("--dry-run", action="store_true", help="只打印轨迹，不连电机")
    ap.add_argument("--allow-jump", action="store_true", help="首帧偏差>40°时仍允许靠拢")
    args = ap.parse_args()

    actions, fps = read_episode(Path(args.root), args.episode)
    if args.dry_run:
        dry_run_report(actions, fps, args.speed)
        return 0

    cfg = SO101FollowerConfig(
        port=args.port,
        id=args.id,
        use_degrees=True,                          # 关键：驱动按「度」解释 .pos
        max_relative_target=args.max_relative_target,
        disable_torque_on_disconnect=True,         # 退出时松力，别让电机一直顶
        cameras={},
    )
    robot = SOFollower(cfg)
    robot.connect(calibrate=False)                 # 不跑交互式标定，直接用 <id>.json
    try:
        if not robot.bus.is_calibrated:
            print("[abort] 电机内的标定与 so101_replay.json 不一致，角度会整体偏移；先重新标定。")
            return 2

        present = np.array([robot.get_observation()[f"{m}.pos"] for m in MOTORS])
        first = to_vec(actions[0])
        dev = np.abs(first - present)
        print("[check] 当前→首帧 偏差(度): "
              + " ".join(f"{m}={d:.1f}" for m, d in zip(MOTORS, dev)))
        if dev.max() > 40 and not args.allow_jump:
            print(f"[abort] 最大偏差 {dev.max():.0f}° 超过 40°。"
                  "先把臂挪到首帧附近，或确认空间安全后加 --allow-jump。")
            return 3

        # 1) 靠拢：从当前位置线性爬到首帧，速度由 --ramp-rate 控制
        n = max(int(dev.max() / args.ramp_rate * SEND_HZ), 1)
        for k in range(1, n + 1):
            robot.send_action(to_action(present + (first - present) * (k / n)))
            time.sleep(1 / SEND_HZ)

        # 2) 播放：按 fps/speed 定时，逐帧裁剪超速段
        t0 = time.perf_counter()
        last = first.copy()
        clipped = 0
        for i, row in enumerate(actions):
            target = to_vec(row)
            delta = target - last
            if np.any(np.abs(delta) > args.max_step_deg):
                clipped += 1
            last = last + np.clip(delta, -args.max_step_deg, args.max_step_deg)
            deadline = t0 + i / (fps * args.speed)
            lag = deadline - time.perf_counter()
            if lag > 0:
                time.sleep(lag)
            robot.send_action(to_action(last))
            if i % fps == 0:
                print(f"[replay] {i}/{len(actions)} lag={time.perf_counter() - deadline:+.3f}s")
        print(f"[done] 播放 {len(actions)} 帧，限速裁剪 {clipped} 帧")
        return 0
    except KeyboardInterrupt:
        print("\n[stop] 手动中断")
        return 130
    finally:
        robot.disconnect()   # disable_torque_on_disconnect=True → 力矩释放，注意托住臂


if __name__ == "__main__":
    raise SystemExit(main())
