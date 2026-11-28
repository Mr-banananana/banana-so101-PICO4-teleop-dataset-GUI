"""Read-only frame browser for local LeRobot datasets.

Design note
-----------
The first version instantiated ``LeRobotDataset`` to decode frames. That tied
frame review to whichever lerobot happened to be importable in the GUI process.
Real machines often have a v3+ lerobot on sys.path (a ``.pth`` pointing at
``deps/lerobot``) while the data is v2.1 — lerobot then raises
``BackwardCompatibilityError`` and the review tab goes blank.

This module reads the dataset directly instead:

* ``meta/info.json``   — episode/frame counts, fps, image key
* ``data/**/*.parquet``— episode_index, frame_index, state, action
* ``videos/**/*.mp4``  — the camera frames

No lerobot import, no Hub access, no version check. Works for v2.1 (one parquet
+ mp4 per episode) and v3 (chunked) alike, and cannot be broken by whichever
lerobot version is installed next to the GUI.
"""
import json
import os
import threading
from collections import OrderedDict
from pathlib import Path

import cv2
import numpy as np

os.environ.setdefault("HF_HUB_OFFLINE", "1")
os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")

IMAGE_KEY = "observation.images.cam_front"


def read_info(root):
    p = Path(root) / "meta" / "info.json"
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def load_dataset(root):
    """Validate that *root* looks like a LeRobot dataset; no third-party loader."""
    info = read_info(root)
    if info is None:
        raise ValueError(f"不是 LeRobot 数据集（缺 meta/info.json）：{root}")
    return info


class EpisodeBrowser:
    """Index parquet once; decode mp4 frames on demand. No lerobot dependency.

    THREAD SAFETY (this used to crash the whole GUI): the HTTP server is
    threaded and the page requests frames while the user drags the slider, so
    several requests hit this object at once. ``cv2.VideoCapture`` is a native
    ffmpeg decoder and is NOT reentrant — two threads seeking/reading the same
    capture segfault the process (no Python traceback, window just disappears).
    Every decode therefore runs under one lock, and the cache is bounded so we
    don't keep a decoder per episode alive.
    """

    MAX_OPEN_VIDEOS = 3           # AV1 decoders are heavy; 3 is plenty for A/B

    def __init__(self, root):
        self.root = Path(root)
        self.info_json = load_dataset(self.root)
        self._lock = threading.RLock()
        self._episodes = None      # ep -> sorted global row offsets
        self._rows = None          # global offset -> (parquet path, local row)
        self._video_cache = OrderedDict()   # ep -> cv2.VideoCapture (LRU)
        self._video_paths = {}     # ep -> mp4 path (avoids rglob per frame)
        self._df_cache = OrderedDict()      # parquet path -> DataFrame
        self._build_index()

    # -- index ---------------------------------------------------------
    def _build_index(self):
        import pandas as pd
        frames = sorted((self.root / "data").rglob("*.parquet"))
        episodes, rows = {}, []
        offset = 0
        for f in frames:
            try:
                df = pd.read_parquet(f, columns=["episode_index"])
            except Exception:
                continue
            col = df["episode_index"].to_numpy()
            for i, e in enumerate(col):
                ep = int(e)
                episodes.setdefault(ep, []).append(offset + i)
                rows.append((f, i))
            offset += len(col)
        self._episodes = episodes
        self._rows = rows

    def episode_indices(self, ep):
        return self._episodes.get(int(ep), [])

    # -- public API used by capture_gui --------------------------------
    def count(self, ep):
        return len(self.episode_indices(ep))

    def info(self):
        meta = self.info_json or {}
        # The on-disk index is authoritative; info.json can be stale if a
        # recording was interrupted before its metadata was finalised.
        episodes = len(self._episodes) if self._episodes is not None \
            else int(meta.get("total_episodes") or 0)
        frames = len(self._rows) if self._rows is not None \
            else int(meta.get("total_frames") or 0)
        return {"episodes": episodes, "frames": frames}

    def frame(self, ep, n):
        """Return (jpeg_bytes, state_list, action_list, frame_index) or None.

        Serialised on ``self._lock``: the decoded frame + the shared
        ``VideoCapture`` must never be touched by two request threads at once.
        """
        with self._lock:
            idxs = self.episode_indices(ep)
            if not idxs:
                return None
            n = max(0, min(int(n), len(idxs) - 1))
            parquet, local_row = self._rows[idxs[n]]

            import pandas as pd
            try:
                df = self._df_cache.get(parquet)
                if df is None:
                    df = pd.read_parquet(parquet)
                    self._df_cache[parquet] = df
                    self._df_cache.move_to_end(parquet)
                    if len(self._df_cache) > 4:   # bounded: long datasets stay light
                        self._df_cache.popitem(last=False)
                else:
                    self._df_cache.move_to_end(parquet)
                row = df.iloc[local_row]
            except Exception:
                return None
            state = [round(float(x), 4)
                     for x in np.asarray(row.get("observation.state", [])).ravel()]
            action = [round(float(x), 4)
                      for x in np.asarray(row.get("action", [])).ravel()]
            try:
                frame_index = int(row.get("frame_index", 0))
            except (TypeError, ValueError):
                frame_index = n

            img = self._read_video_frame(int(ep), frame_index)
            if img is None:
                return None
            bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            ok, enc = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 82])
            if not ok:
                return None
            return enc.tobytes(), state, action, frame_index

    # -- video ---------------------------------------------------------
    def _video_path(self, ep):
        ep = int(ep)
        if ep in self._video_paths:
            return self._video_paths[ep]
        pattern = f"episode_{ep:06d}.mp4"
        hits = sorted((self.root / "videos").rglob(pattern))
        path = hits[0] if hits else None
        if path is None:
            for p in (self.root / "videos").rglob("*.mp4"):
                if str(ep) in p.stem:
                    path = p
                    break
        self._video_paths[ep] = path
        return path

    def _capture(self, ep, path):
        """LRU-managed capture; evicted decoders are released immediately."""
        cap = self._video_cache.get(ep)
        if cap is not None:
            self._video_cache.move_to_end(ep)
            return cap
        cap = cv2.VideoCapture(str(path))
        if not cap.isOpened():
            cap.release()
            return None
        self._video_cache[ep] = cap
        self._video_cache.move_to_end(ep)
        while len(self._video_cache) > self.MAX_OPEN_VIDEOS:
            _, old = self._video_cache.popitem(last=False)
            try:
                old.release()
            except Exception:                            # noqa: BLE001
                pass
        return cap

    def _read_video_frame(self, ep, frame_index):
        """Decode one frame. Caller must hold ``self._lock``."""
        path = self._video_path(ep)
        if path is None:
            return None
        cap = self._capture(ep, path)
        if cap is None:
            return None
        try:
            cap.set(cv2.CAP_PROP_POS_FRAMES, frame_index)
            ok, bgr = cap.read()
        except Exception:                                # noqa: BLE001
            ok, bgr = False, None
        if not ok:                       # some AV1 streams need sequential decode
            try:
                cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                # Bounded: seeking to frame 20000 by decoding everything is a
                # minute-long stall that looks like a freeze. Give up instead.
                for _ in range(min(frame_index, 600)):
                    ok, bgr = cap.read()
                    if not ok:
                        return None
            except Exception:                            # noqa: BLE001
                return None
            if not ok:
                return None
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

    def close(self):
        with self._lock:
            for cap in self._video_cache.values():
                try:
                    cap.release()
                except Exception:                        # noqa: BLE001
                    pass
            self._video_cache.clear()
            self._video_paths.clear()
            self._df_cache.clear()
