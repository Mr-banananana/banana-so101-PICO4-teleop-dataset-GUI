"""Create an empty LeRobot dataset in a specific codebase version.

Used by the GUI when the running interpreter has a DIFFERENT LeRobot version
from the one requested in the dataset-format selector. This keeps creation on
the official ``LeRobotDataset.create`` implementation — no hand-written meta
files — while letting one GUI manage both v2.1 and v3 datasets.

    python -m scripts.create_dataset --root DIR --repo-id owner/name \
        --fps 30 --format v2.1
"""
import argparse
import sys
from pathlib import Path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    ap.add_argument("--repo-id", required=True)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--format", default="v2.1")
    args = ap.parse_args()

    from scripts.act_features import act_features
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    try:
        from lerobot.datasets.dataset_metadata import CODEBASE_VERSION
    except ImportError:
        from lerobot.datasets.lerobot_dataset import CODEBASE_VERSION

    if CODEBASE_VERSION != args.format:
        print(f"wrong environment: LeRobot writes {CODEBASE_VERSION}, "
              f"needed {args.format}", file=sys.stderr)
        return 2
    root = Path(args.root)
    if root.exists() and any(root.iterdir()):
        print(f"refusing non-empty directory: {root}", file=sys.stderr)
        return 3
    if root.exists():
        root.rmdir()
    root.parent.mkdir(parents=True, exist_ok=True)
    LeRobotDataset.create(
        repo_id=args.repo_id, root=root, fps=args.fps,
        features=act_features(), robot_type="so101_follower", use_videos=True)
    print(CODEBASE_VERSION)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
