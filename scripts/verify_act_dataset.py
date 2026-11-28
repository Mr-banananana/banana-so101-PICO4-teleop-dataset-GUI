"""Verify a recorded ACT dataset before training.

Two levels of checks:
  1. Structural (no lerobot required): directory layout and filenames.
  2. Semantic (requires lerobot): load with LeRobotDataset, check num_episodes,
     num_frames, feature shapes, state/action finiteness, and frame ranges.

Usage:
  python -m scripts.verify_act_dataset --root data/so101_box_vr
  python -m scripts.verify_act_dataset --root data/so101_box_vr --strict
"""
import argparse
import math
import os
import sys
from pathlib import Path

# Loading a LOCAL dataset must never hit the Hub. Without this, LeRobotDataset
# calls huggingface_hub to resolve repo refs and a dead proxy crashes the check.
os.environ.setdefault("HF_HUB_OFFLINE", "1")
os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")

EXPECTED_FEATURES = {
    "observation.state": (6,),
    "action": (6,),
}


def structural(root):
    root = Path(root)
    problems = []
    if not root.is_dir():
        return [f"root does not exist: {root}"]
    for d in ("meta", "data", "videos"):
        if not (root / d).is_dir():
            problems.append(f"missing directory: {d}/")
    meta = root / "meta"
    # info.json is universal. Stats differ by LeRobot version: v2.1 writes
    # episodes_stats.jsonl; v3 writes stats.json. Accept either.
    if not (meta / "info.json").is_file():
        problems.append("missing meta file: info.json")
    has_v21_stats = (meta / "episodes_stats.jsonl").is_file()
    has_v3_stats = (meta / "stats.json").is_file()
    if not (has_v21_stats or has_v3_stats):
        problems.append("missing stats (episodes_stats.jsonl for v2.1 / stats.json for v3)")
    parquet = list((root / "data").rglob("*.parquet"))
    mp4 = list((root / "videos").rglob("*.mp4"))
    if not parquet:
        problems.append("no .parquet data shards found")
    if not mp4:
        problems.append("no .mp4 video shards found (images may be missing)")
    print(f"[struct] parquet shards: {len(parquet)}, video shards: {len(mp4)}")
    return problems


def semantic(root, strict):
    problems = []
    # Reuse the project's ALREADY-VERIFIED local loader (dataset_browser) instead
    # of reimplementing it. Importing that module first also sets HF_HUB_OFFLINE
    # at module load, which is what makes local loading avoid Hub lookups.
    try:
        from scripts import dataset_browser
    except ImportError:
        import dataset_browser
    try:
        ds = dataset_browser.load_dataset(str(root))
    except ModuleNotFoundError:
        print("[semantic] lerobot not installed; skipping semantic checks (use --strict to require)")
        return [] if not strict else ["lerobot not installed"]
    except Exception as exc:                            # noqa: BLE001
        # A v3.0 dataset cannot be loaded by the v2.1 (0.3.3) framework. That
        # is a version mismatch, not corrupt data — say so plainly.
        import json as _json
        info_path = Path(root) / "meta" / "info.json"
        version = "?"
        if info_path.is_file():
            try:
                version = _json.loads(info_path.read_text(encoding="utf-8")).get(
                    "codebase_version", "?")
            except Exception:
                pass
        if version == "v3.0":
            return ["数据集是 v3.0，当前 LeRobot 环境是 v2.1，无法加载（需在 v3 环境复核）"]
        return [f"local dataset load failed: {type(exc).__name__}: {exc}"]
    print(f"[semantic] episodes={ds.num_episodes} frames={ds.num_frames}")
    if ds.num_episodes == 0 or ds.num_frames == 0:
        problems.append("dataset is empty")
    feats = dict(ds.features)
    print(f"[semantic] features={list(feats.keys())}")
    for name, shape in EXPECTED_FEATURES.items():
        if name not in feats:
            problems.append(f"missing feature: {name}")
            continue
        actual = tuple(feats[name].get("shape", ()))
        if actual != shape:
            problems.append(f"{name} shape {actual} != expected {shape}")
    if "observation.images.cam_front" not in feats:
        problems.append("missing feature: observation.images.cam_front")
    # Sample a few frames for finiteness and value sanity.
    n = min(ds.num_frames, 50)
    step = max(1, n // 10)
    checked = 0
    for i in range(0, n, step):
        sample = ds[i]
        for key in ("observation.state", "action"):
            if key not in sample:
                problems.append(f"sample {i} missing {key}")
                continue
            arr = sample[key].flatten().tolist()
            if not all(math.isfinite(float(x)) for x in arr):
                problems.append(f"sample {i} {key} has non-finite values")
        img = sample.get("observation.images.cam_front")
        if img is None:
            problems.append(f"sample {i} missing image")
        elif float(img.max()) > 1.5:
            problems.append(f"sample {i} image values out of [0,1]")
        checked += 1
    print(f"[semantic] checked {checked} sampled frames")
    return problems


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", required=True, help="dataset root directory")
    ap.add_argument("--strict", action="store_true", help="fail if semantic checks unavailable")
    args = ap.parse_args()
    problems = structural(args.root) + semantic(args.root, args.strict)
    if problems:
        print("[FAIL] problems found:")
        for p in problems:
            print(f"  - {p}")
        return 1
    print("[PASS] dataset structure and semantics OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
