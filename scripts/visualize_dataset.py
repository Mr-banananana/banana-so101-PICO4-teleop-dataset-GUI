"""Visualize a collected LeRobotDataset: contact sheets + joint curves.

No Hub upload needed — reads local dataset and writes PNGs you can open.

Outputs (into <dataset_root>/visualization/):
  episode_000.jpg  - 8 sampled frames from episode 0 with state/action labels
  episode_001.jpg  - ...
  joints_ep000.png - joint trajectories (state solid, action dashed) for ep 0

Usage:
  ./.venv-so101-hardware/Scripts/python.exe -m scripts.visualize_dataset --root data/so101_box_v1
"""
import argparse
from pathlib import Path

import cv2
import numpy as np

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    HAS_MPL = True
except ImportError:
    HAS_MPL = False


def sample_indices(dataset, ep, n=8):
    idxs = [i for i in range(len(dataset)) if int(dataset[i]["episode_index"]) == ep]
    if not idxs:
        return []
    step = max(1, len(idxs) // n)
    return idxs[::step][:n]


def frame_image(dataset, i):
    s = dataset[i]
    img = s["observation.images.cam_front"]
    arr = (img.permute(1, 2, 0).numpy() * 255).astype(np.uint8)
    return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR), s


def make_contact_sheet(dataset, ep, idxs, out):
    cols = 4
    rows = (len(idxs) + cols - 1) // cols
    cw, ch = 320, 320
    sheet = np.full((rows * (ch + 34), cols * cw, 3), 240, np.uint8)
    for k, i in enumerate(idxs):
        img, s = frame_image(dataset, i)
        img = cv2.resize(img, (cw, ch), interpolation=cv2.INTER_AREA)
        r, c = divmod(k, cols)
        y0 = r * (ch + 34)
        sheet[y0 + 34:y0 + 34 + ch, c * cw:(c + 1) * cw] = img
        st = np.asarray(s["observation.state"]).ravel()
        act = np.asarray(s["action"]).ravel()
        label = f"f{int(s['frame_index'])}  q={np.round(st[:3], 2)} a={np.round(act[:3], 2)}"
        cv2.putText(sheet, label[:46], (c * cw + 6, y0 + 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (20, 20, 20), 1)
    cv2.imwrite(str(out), sheet)
    print(f"[viz] {out}  ({cols}x{rows}, frames={len(idxs)})")


def make_joint_curves(dataset, ep, out):
    if not HAS_MPL:
        print("[viz] matplotlib not available; skip joint curves")
        return
    idxs = [i for i in range(len(dataset)) if int(dataset[i]["episode_index"]) == ep]
    states, actions = [], []
    for i in idxs:
        s = dataset[i]
        states.append(np.asarray(s["observation.state"]).ravel())
        actions.append(np.asarray(s["action"]).ravel())
    states = np.asarray(states)
    actions = np.asarray(actions)
    names = ["shoulder_pan", "shoulder_lift", "elbow", "wrist_flex", "wrist_roll", "gripper"]
    fig, axes = plt.subplots(3, 2, figsize=(12, 9))
    t = np.arange(len(idxs)) / 30.0
    for d, ax in zip(range(6), axes.ravel()):
        ax.plot(t, states[:, d], "-", label="state", linewidth=1)
        ax.plot(t, actions[:, d], "--", label="action", linewidth=1, alpha=.7)
        ax.set_title(names[d])
        ax.set_xlabel("s")
        ax.grid(alpha=.3)
    axes[0, 0].legend()
    fig.suptitle(f"Episode {ep}: state (solid) vs action (dashed), {len(idxs)} frames")
    fig.tight_layout()
    fig.savefig(str(out), dpi=110)
    plt.close(fig)
    print(f"[viz] {out}")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", required=True)
    ap.add_argument("--episodes", type=int, nargs="*", help="which episodes (default: all)")
    args = ap.parse_args()

    from lerobot.datasets import LeRobotDataset
    root = Path(args.root)
    ds = LeRobotDataset(str(root), root=str(root))
    out_dir = root / "visualization"
    out_dir.mkdir(exist_ok=True)

    total_eps = ds.meta.total_episodes
    eps = args.episodes or list(range(total_eps))
    for ep in eps:
        idxs = sample_indices(ds, ep)
        if not idxs:
            print(f"[viz] episode {ep}: no frames, skip")
            continue
        make_contact_sheet(ds, ep, idxs, out_dir / f"episode_{ep:03d}.jpg")
        if ep == eps[0]:
            make_joint_curves(ds, ep, out_dir / f"joints_ep{ep:03d}.png")
    print(f"[viz] done. Open images in {out_dir}")


if __name__ == "__main__":
    raise SystemExit(main() or 0)
