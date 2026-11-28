"""Dataset management for the ACT capture GUI: create / pick / archive.

Design follows the official LeRobot tooling instead of inventing a new layout:

* ``meta/info.json`` is the source of truth. Any folder containing one is a
  LeRobot dataset we can browse, and (schema permitting) keep recording into.
* "Create" is ``LeRobotDataset.create`` — it writes ``meta/info.json`` and lets
  ``data/`` and ``videos/`` fill up episode by episode.
* "Continue" is the resume pattern used by lerobot >= 0.4: instantiate
  ``LeRobotDataset(repo_id, root)`` on the existing folder and keep calling
  ``add_frame`` / ``save_episode``. lerobot 0.3.3 has no ``resume()`` classmethod
  so we do exactly that explicitly (see ``open_for_append``).
* "Delete" is really archive: the folder is moved into ``<parent>/_trash/``
  with a timestamp, so a mis-click can never destroy recorded episodes.

On top of that we keep a small JSON registry so the GUI can remember datasets
outside the project tree and which one was used last.

Nothing here touches the robot or the camera.
"""
import json
import os
import re
import shutil
import sys
import time
from pathlib import Path

try:
    from scripts.act_features import OBS_SIZE, act_features, feature_mismatch
    from scripts import runtime_env
except ImportError:  # direct execution from scripts/
    from act_features import OBS_SIZE, act_features, feature_mismatch
    import runtime_env

# Local-only: never let a bad path silently trigger a Hub download.
os.environ.setdefault("HF_HUB_OFFLINE", "1")
os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")

ROOT = Path(__file__).resolve().parents[1]
INFO_PATH = Path("meta") / "info.json"
TASKS_PATH = Path("meta") / "tasks.jsonl"
EPISODES_PATH = Path("meta") / "episodes.jsonl"
EPISODES_STATS_PATH = Path("meta") / "episodes_stats.jsonl"
TRASH_DIRNAME = "_trash"


def dataset_trash_dir(root):
    """Trash for one dataset, kept OUTSIDE its root.

    LeRobot 0.3.3 ends save_episode() with
    ``assert len(root.rglob("*.parquet")) == num_episodes`` (and the same for
    mp4). A ``_trash`` folder inside the dataset makes every later save fail
    that assert *after* writing the files. Trash therefore lives next to the
    dataset: ``<parent>/_trash/<dataset-name>/``.
    """
    root = Path(root)
    return root.parent / TRASH_DIRNAME / root.name


def migrate_legacy_trash(root):
    """Move an old in-dataset ``_trash`` out before LeRobot touches it.

    Returns the number of top-level entries moved. Best-effort: a file held
    open by a preview/replay thread is left in place (the caller retries on
    the next save/open), never deleted.
    """
    root = Path(root)
    legacy = root / TRASH_DIRNAME
    if not legacy.is_dir():
        return 0
    target = dataset_trash_dir(root)
    target.mkdir(parents=True, exist_ok=True)
    moved = 0
    for item in list(legacy.iterdir()):
        dest = target / item.name
        if dest.exists():
            dest = target / f"{item.name}-{time.strftime('%Y%m%d-%H%M%S')}"
        try:
            shutil.move(str(item), str(dest))
            moved += 1
        except OSError:
            continue
    try:
        legacy.rmdir()
    except OSError:
        pass
    return moved
REGISTRY_VERSION = 1
ROBOT_TYPE = "so101_follower"

# name is used as a folder name and as repo_id suffix
_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,63}$")
_RESERVED = {"CON", "PRN", "AUX", "NUL",
             *{f"COM{i}" for i in range(1, 10)},
             *{f"LPT{i}" for i in range(1, 10)}}


class DatasetError(RuntimeError):
    """User-facing problem (bad name, missing dataset, schema mismatch...)."""


class EmptyDataset(DatasetError):
    """Dataset exists but holds 0 episodes — safe to recreate from scratch."""


# ---------------------------------------------------------------- helpers
def validate_name(name):
    """Validate a dataset name used as a folder name. Returns it unchanged."""
    name = (name or "").strip()
    if not name:
        raise DatasetError("数据集名称不能为空")
    if name in (".", "..") or "/" in name or "\\" in name:
        raise DatasetError("名称不能包含路径分隔符")
    if not _NAME_RE.match(name):
        raise DatasetError(
            "名称只能包含字母/数字/点/下划线/短横线，且以字母或数字开头（≤64 字符）")
    if name.split(".")[0].upper() in _RESERVED:
        raise DatasetError(f"'{name}' 是 Windows 保留名，换一个")
    return name


def normalize_parent(parent=None, default=None):
    """Resolve a parent folder (relative paths are relative to the project)."""
    p = parent or default or (ROOT / "data")
    p = Path(p).expanduser()
    if not p.is_absolute():
        p = ROOT / p
    try:
        p = p.resolve()
    except OSError:
        pass
    if p.exists() and not p.is_dir():
        raise DatasetError(f"父目录是一个文件：{p}")
    return p


def resolve_repo_id(repo_id, name):
    repo_id = (repo_id or "").strip() or runtime_env.default_repo_id(name)
    if not re.match(r"^[A-Za-z0-9][A-Za-z0-9._-]*/[A-Za-z0-9][A-Za-z0-9._-]*$", repo_id):
        raise DatasetError("repo_id 需形如 owner/name（只能含字母数字点下划线短横线）")
    return repo_id


def read_info(root):
    """Return parsed meta/info.json, or None when the folder isn't a dataset."""
    p = Path(root) / INFO_PATH
    if not p.is_file():
        return None
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None


def dataset_format(root, default="v2.1"):
    """codebase_version of a dataset, used for the V2.1 / V3 format switch."""
    info = read_info(root)
    v = str((info or {}).get("codebase_version") or "").strip()
    return v if v.startswith("v") else default


def action_names(root):
    """Action feature names recorded in meta/info.json (may be legacy/bare)."""
    info = read_info(root) or {}
    return list(((info.get("features") or {}).get("action") or {}).get("names") or [])


def needs_name_fix(root):
    """True when action names would be ignored by the official SO101 driver."""
    names = action_names(root)
    return bool(names) and not all(str(n).endswith(".pos") for n in names)


def normalize_action_names(root):
    """Patch action/state names to LeRobot's canonical ``*.pos`` form.

    Metadata-only and reversible: a timestamped copy of info.json is kept next
    to the original. The action VALUES (parquet) are untouched — the names are
    only how ``lerobot.replay`` maps columns to motors. This turns a legacy
    dataset into one that runs on the untouched official replay tool.
    """
    root = Path(root)
    info_path = root / INFO_PATH
    info = read_info(root)
    if info is None:
        raise DatasetError(f"不是 LeRobot 数据集（缺 meta/info.json）：{root}")
    features = info.get("features") or {}
    action = features.get("action") or {}
    names = list(action.get("names") or [])
    if not needs_name_fix(root):
        return {"changed": False, "backup": None}
    backup = info_path.with_name(
        f"info.json.pre-pos-{time.strftime('%Y%m%d-%H%M%S')}")
    backup.write_bytes(info_path.read_bytes())
    action["names"] = [n if str(n).endswith(".pos") else f"{n}.pos" for n in names]
    state = features.get("observation.state") or {}
    if state.get("names"):
        state["names"] = [n if str(n).endswith(".pos") else f"{n}.pos"
                          for n in state["names"]]
    info_path.write_text(json.dumps(info, ensure_ascii=False, indent=2), encoding="utf-8")
    invalidate_summary(root)
    return {"changed": True, "backup": str(backup)}


# ------------------------------------------------- episode-level deletion
def _read_jsonl(path):
    out = []
    try:
        text = Path(path).read_text(encoding="utf-8")
    except OSError:
        return out
    for line in text.splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            out.append(json.loads(line))
        except ValueError:
            continue
    return out


def _write_jsonl(path, rows):
    tmp = Path(str(path) + ".tmp")
    tmp.write_text("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in rows),
                   encoding="utf-8")
    os.replace(tmp, path)


def _episode_chunk(info, episode):
    size = int(info.get("chunks_size") or 1000)
    return int(episode) // max(1, size)


def _episode_files(root, info, episode):
    """(data parquet, [video mp4 ...]) for one episode of a v2.1 dataset."""
    root = Path(root)
    episode = int(episode)
    chunk = _episode_chunk(info, episode)
    data = root / str(info["data_path"]).format(
        episode_chunk=chunk, episode_index=episode)
    videos = []
    for key, feat in (info.get("features") or {}).items():
        if str((feat or {}).get("dtype")) != "video":
            continue
        template = info.get("video_path")
        if not template:
            continue
        videos.append(root / str(template).format(
            episode_chunk=chunk, video_key=key, episode_index=episode))
    return data, videos


def _video_frame_count(video):
    """Number of frames encoded in an mp4, or None when it cannot be read."""
    try:
        import cv2
        cap = cv2.VideoCapture(str(video))
        try:
            return int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
        finally:
            cap.release()
    except Exception:                                    # noqa: BLE001
        return None


def episode_alignment(root, episode):
    """Check one V2.1 episode: stored actions vs frames in its video.

    Used right after saving so a corrupted episode (e.g. a stale mp4 reused
    at the same index) can be dropped immediately, before the operator moves
    on. ``aligned`` is None when the video is missing or undecodable — those
    cases are reported, never silently treated as corruption.
    """
    root = Path(root)
    info = read_info(root)
    if info is None:
        raise DatasetError(f"不是 LeRobot 数据集（缺 meta/info.json）：{root}")
    if not str(info.get("codebase_version") or "").startswith("v2"):
        # V3 packs episodes into shared chunk files; per-episode mp4 counting
        # does not apply, so never "correct" a V3 dataset with this check.
        return {"ok": True, "episode": episode, "aligned": None,
                "detail": "V3 数据集不做单条视频校验"}
    try:
        ep = int(episode)
    except (TypeError, ValueError):
        raise DatasetError(f"非法轨迹编号：{episode!r}")
    length = None
    for r in _read_jsonl(root / EPISODES_PATH):
        try:
            if int(r.get("episode_index")) == ep:
                length = int(r.get("length") or 0)
                break
        except (TypeError, ValueError):
            continue
    if length is None:
        raise DatasetError(f"数据集里没有第 {ep} 条轨迹：{root}")
    _, videos = _episode_files(root, info, ep)
    video = videos[0] if videos else None
    if video is None or not video.is_file():
        return {"ok": True, "episode": ep, "frames": length,
                "video_frames": None, "aligned": None,
                "detail": "没有视频文件，无法校验画面与动作是否对齐"}
    n = _video_frame_count(video)
    aligned = None if n in (None, 0) else (n == length)
    detail = (f"视频 {n} 帧 / 动作 {length} 帧"
              if aligned is not False else
              f"视频 {n} 帧与动作 {length} 帧不符")
    return {"ok": True, "episode": ep, "frames": length,
            "video_frames": n, "aligned": aligned, "detail": detail}


def list_episodes(root):
    """Episodes of a dataset as [{episode, frames, task}] (metadata only)."""
    root = Path(root)
    info = read_info(root)
    if info is None:
        raise DatasetError(f"不是 LeRobot 数据集（缺 meta/info.json）：{root}")
    rows = _read_jsonl(root / EPISODES_PATH)
    out = []
    for r in rows:
        try:
            idx = int(r.get("episode_index"))
        except (TypeError, ValueError):
            continue
        tasks = r.get("tasks") or []
        out.append({"episode": idx,
                    "frames": int(r.get("length") or 0),
                    "task": tasks[0] if tasks else ""})
    out.sort(key=lambda e: e["episode"])
    # Detect the classic "回看只有开头" corruption: the mp4 has more frames
    # than the parquet has actions (an old mp4 from a discarded take at the
    # same index was reused). The GUI flags these rows so the operator can
    # delete and re-record instead of trusting a misleading preview.
    for e in out:
        _, videos = _episode_files(root, info, e["episode"])
        video = videos[0] if videos else None
        if video is None or not video.is_file():
            e["video_frames"] = None
            e["aligned"] = None
            continue
        n = _video_frame_count(video)
        e["video_frames"] = n
        e["aligned"] = None if n in (None, 0) else (n == e["frames"])
    return {"ok": True, "format": info.get("codebase_version"),
            "root": str(root), "fps": int(info.get("fps") or 30),
            "total_frames": int(info.get("total_frames") or 0),
            "episodes": out}


def _rewrite_episode_ids(path, episode_index, index_shift):
    """Rewrite only episode_index / index inside a parquet, schema untouched.

    pyarrow keeps the arrow types (fixed-size list floats) exactly; a pandas
    round-trip would turn them into objects and break the official loader.
    """
    try:
        import pyarrow as pa
        import pyarrow.parquet as pq
    except ImportError:                                  # pragma: no cover
        import pandas as pd
        df = pd.read_parquet(path)
        df["episode_index"] = int(episode_index)
        if "index" in df.columns:
            df["index"] = df["index"].astype("int64") - int(index_shift)
        tmp = Path(str(path) + ".tmp")
        df.to_parquet(tmp, index=False)
        os.replace(tmp, path)
        return
    table = pq.read_table(path)
    names = table.schema.names
    values = list(table.columns)
    if "episode_index" in names:
        pos = names.index("episode_index")
        values[pos] = pa.array([int(episode_index)] * table.num_rows,
                               type=table.schema.field(pos).type)
    if "index" in names and index_shift:
        pos = names.index("index")
        old = table.column(pos).to_pylist()
        values[pos] = pa.array([int(v) - int(index_shift) for v in old],
                               type=table.schema.field(pos).type)
    tmp = Path(str(path) + ".tmp")
    pq.write_table(pa.Table.from_arrays(values, schema=table.schema), tmp)
    os.replace(tmp, path)


def _rewrite_episode_ids_absolute(path, episode_index, index_start):
    """Set episode_index and rewrite index to index_start + row number.

    Used when compacting a dataset with a numbering hole: the global frame
    index must be continuous again for the official LeRobot loader.
    """
    try:
        import pyarrow as pa
        import pyarrow.parquet as pq
    except ImportError:                                  # pragma: no cover
        import pandas as pd
        df = pd.read_parquet(path)
        df["episode_index"] = int(episode_index)
        df["index"] = list(range(int(index_start), int(index_start) + len(df)))
        tmp = Path(str(path) + ".tmp")
        df.to_parquet(tmp, index=False)
        os.replace(tmp, path)
        return
    table = pq.read_table(path)
    names = table.schema.names
    values = list(table.columns)
    if "episode_index" in names:
        pos = names.index("episode_index")
        values[pos] = pa.array([int(episode_index)] * table.num_rows,
                               type=table.schema.field(pos).type)
    if "index" in names:
        pos = names.index("index")
        values[pos] = pa.array(
            list(range(int(index_start), int(index_start) + table.num_rows)),
            type=table.schema.field(pos).type)
    tmp = Path(str(path) + ".tmp")
    pq.write_table(pa.Table.from_arrays(values, schema=table.schema), tmp)
    os.replace(tmp, path)


def compact_episode_numbering(root, dry_run=False):
    """Close holes left by a half-finished delete (V2.1 only).

    LeRobot enumerates episode_000000…N-1, so a gap makes the dataset
    unreadable and makes the GUI's "current episode" disagree with the files.
    Remaining episodes are renumbered in ascending order; meta files are
    rewritten consistently. Nothing is deleted — moved files keep their old
    names under _trash only if the caller already removed them.
    """
    root = Path(root)
    info = read_info(root)
    if info is None:
        raise DatasetError(f"不是 LeRobot 数据集（缺 meta/info.json）：{root}")
    if not str(info.get("codebase_version") or "").startswith("v2"):
        raise DatasetError("轨迹重新编号目前只支持 V2.1 数据集")
    rows = _read_jsonl(root / EPISODES_PATH)
    by_idx = {}
    for r in rows:
        try:
            by_idx[int(r.get("episode_index"))] = r
        except (TypeError, ValueError):
            continue
    olds = sorted(by_idx)
    if not olds:
        return {"ok": True, "changed": False, "detail": "数据集没有轨迹"}
    new_of = {old: new for new, old in enumerate(olds)}
    changes = [(old, new_of[old]) for old in olds if new_of[old] != old]
    if not changes:
        return {"ok": True, "changed": False, "detail": "编号已连续，无需修复"}
    lengths = {old: int(by_idx[old].get("length") or 0) for old in olds}
    for old in olds:
        data, videos = _episode_files(root, info, old)
        missing = [p for p in [data, *videos] if not p.is_file()]
        if missing:
            raise DatasetError(
                f"第 {old} 条轨迹缺文件：{'、'.join(p.name for p in missing)}；"
                "请先用「从回收站修复」恢复")
    if dry_run:
        return {"ok": True, "dry_run": True, "changed": True,
                "mapping": changes,
                "detail": f"可把 {len(changes)} 条轨迹重新编号为连续序号"}
    moves = []
    for old, new in changes:                       # ascending: slot is free
        src_data, src_videos = _episode_files(root, info, old)
        dst_data, dst_videos = _episode_files(root, info, new)
        if src_data.is_file():
            shutil.move(str(src_data), str(dst_data))
        for s, d in zip(src_videos, dst_videos):
            if s.is_file():
                shutil.move(str(s), str(d))
        moves.append((src_data, dst_data))
    # Rewrite global frame indices from scratch: cumulative lengths of the
    # surviving episodes in their new order.
    start = 0
    for old in olds:
        new = new_of[old]
        data, _ = _episode_files(root, info, new)
        if data.is_file():
            _rewrite_episode_ids_absolute(data, new, start)
        start += lengths[old]
    out_rows = []
    for old in olds:
        row = dict(by_idx[old])
        row["episode_index"] = new_of[old]
        out_rows.append(row)
    out_rows.sort(key=lambda r: int(r["episode_index"]))
    _write_jsonl(root / EPISODES_PATH, out_rows)

    stats_rows = _read_jsonl(root / EPISODES_STATS_PATH)
    if stats_rows:
        out_stats = []
        for s in stats_rows:
            try:
                old = int(s.get("episode_index"))
            except (TypeError, ValueError):
                continue
            if old not in new_of:
                continue
            row = dict(s)
            row["episode_index"] = new_of[old]
            out_stats.append(row)
        out_stats.sort(key=lambda r: int(r["episode_index"]))
        _write_jsonl(root / EPISODES_STATS_PATH, out_stats)

    info["total_episodes"] = len(olds)
    info["total_frames"] = sum(lengths.values())
    if isinstance(info.get("splits"), dict):
        info["splits"]["train"] = f"0:{len(olds)}"
    if "total_videos" in info:
        video_keys = [k for k, v in (info.get("features") or {}).items()
                      if str((v or {}).get("dtype")) == "video"]
        info["total_videos"] = len(olds) * len(video_keys)
    (root / INFO_PATH).write_text(
        json.dumps(info, ensure_ascii=False, indent=2), encoding="utf-8")
    invalidate_summary(root)
    return {"ok": True, "changed": True, "episodes": len(olds),
            "mapping": changes, "total_frames": info["total_frames"],
            "detail": f"已把 {len(changes)} 条轨迹重新编号，现有 {len(olds)} 条连续轨迹"}


def delete_episodes(root, episodes, confirm=False, dry_run=False):
    """Delete several episodes in ONE reindex pass (V2.1, recoverable).

    LeRobot v2.1 enumerates ``episode_000000 ... episode_<total-1>`` by number
    (``get_episodes_file_paths`` asserts every file exists), so a hole in the
    numbering makes the whole dataset unreadable. All remaining episodes are
    therefore shifted down by the number of deleted earlier ones: files are
    renamed, parquet ``episode_index``/``index`` columns rewritten, and the
    meta jsonl files renumbered. Doing it in a single pass keeps the dataset
    loadable throughout a multi-select deletion and avoids rewriting the same
    files over and over.

    Nothing is destroyed: removed files, plus copies of the three meta files,
    go to ``<dataset>/_trash/episodes_XXXXXX-XXXXXX-<timestamp>/`` (single
    deletions keep the old ``episode_XXXXXX-<timestamp>`` name).
    """
    root = Path(root)
    info = read_info(root)
    if info is None:
        raise DatasetError(f"不是 LeRobot 数据集（缺 meta/info.json）：{root}")
    version = str(info.get("codebase_version") or "")
    if not version.startswith("v2"):
        raise DatasetError(
            f"删除轨迹目前支持 V2.1 数据集（当前是 {version or '未知'}）。"
            "V3 的元数据是分片 parquet，请用官方工具或训练侧脚本处理。")
    total = int(info.get("total_episodes") or 0)
    raw = [episodes] if isinstance(episodes, (int, str)) else list(episodes or [])
    if not raw:
        raise DatasetError("没有选中要删除的轨迹")
    eps = []
    for value in raw:
        try:
            ep = int(value)
        except (TypeError, ValueError):
            raise DatasetError(f"非法轨迹编号：{value!r}")
        if ep not in eps:
            eps.append(ep)
    eps.sort()

    rows = _read_jsonl(root / EPISODES_PATH)
    by_idx = {}
    for r in rows:
        try:
            by_idx[int(r.get("episode_index"))] = r
        except (TypeError, ValueError):
            continue
    missing = [ep for ep in eps if ep not in by_idx]
    if missing:
        span = f"0–{total - 1}" if total else "（空数据集）"
        raise DatasetError(
            f"数据集里没有第 {'/'.join(map(str, missing))} 条轨迹"
            f"（共 {total} 条，编号 {span}）")

    lengths = {ep: int(by_idx[ep].get("length") or 0) for ep in eps}
    files_by_ep = {}
    video_counts = {}
    for ep in eps:
        data, videos = _episode_files(root, info, ep)
        expected = [data, *videos]
        # All-or-nothing preflight. Moving a partial set used to leave the
        # metadata pointing at an episode whose parquet was already in _trash,
        # which made the whole dataset "不完整" and unrecoverable from the UI.
        missing = [p for p in expected if not p.is_file()]
        if missing:
            raise DatasetError(
                f"第 {ep} 条轨迹缺少文件：{'、'.join(p.name for p in missing)}；"
                "请先用「从回收站修复」恢复，再执行删除")
        files_by_ep[ep] = expected
        video_counts[ep] = len(videos)
    removed_frames = sum(lengths.values())
    remaining = max(0, total - len(eps))

    def _shift(ep):
        """How many earlier episodes were deleted before ``ep``."""
        return sum(1 for e in eps if e < ep)

    def _frame_shift(ep):
        """How many action frames were deleted before ``ep`` (parquet index)."""
        return sum(lengths[e] for e in eps if e < ep)

    if dry_run:
        return {"ok": True, "dry_run": True, "episodes": eps,
                "episode": eps[0], "frames": removed_frames,
                "remaining": remaining,
                "shifted": max(0, total - eps[-1] - 1),
                "files": [str(p) for ep in eps for p in files_by_ep[ep]]}
    if confirm is not True:
        raise DatasetError("删除轨迹需要确认：会给后续轨迹重新编号")

    stamp = time.strftime("%Y%m%d-%H%M%S")
    name = (f"episode_{eps[0]:06d}-{stamp}" if len(eps) == 1 else
            f"episodes_{eps[0]:06d}-{eps[-1]:06d}-{stamp}")
    trash = dataset_trash_dir(root) / name
    trash.mkdir(parents=True, exist_ok=True)
    for rel in (INFO_PATH, EPISODES_PATH, EPISODES_STATS_PATH):
        src = root / rel
        if src.is_file():
            shutil.copy2(src, trash / f"{src.name}.bak")

    try:
        # 1. Remove every selected episode first, so every lower slot is free.
        for ep in eps:
            for p in files_by_ep[ep]:
                # Multiple camera keys share the mp4 basename; keep them apart.
                dest_name = p.name if len(eps) == 1 else f"{p.parent.name}__{p.name}"
                shutil.move(str(p), str(trash / dest_name))
        # 2. Compact the survivors upward in ascending order — a destination
        #    slot is always free by the time we write it.
        for j in range(total):
            if j in eps:
                continue
            new_j = j - _shift(j)
            if new_j == j:
                continue
            src_data, src_videos = _episode_files(root, info, j)
            dst_data, dst_videos = _episode_files(root, info, new_j)
            if src_data.is_file():
                dst_data.parent.mkdir(parents=True, exist_ok=True)
                shutil.move(str(src_data), str(dst_data))
                _rewrite_episode_ids(dst_data, new_j, _frame_shift(j))
            for s, d in zip(src_videos, dst_videos):
                if s.is_file():
                    d.parent.mkdir(parents=True, exist_ok=True)
                    shutil.move(str(s), str(d))
    except OSError as exc:
        raise DatasetError(
            f"删除中断（文件被占用？）：{exc}；已删除的文件在 {trash}，"
            "meta 文件尚未修改，可手动恢复") from exc

    epset = set(eps)
    new_rows = []
    for r in rows:
        try:
            i = int(r.get("episode_index"))
        except (TypeError, ValueError):
            continue
        if i in epset:
            continue
        row = dict(r)
        row["episode_index"] = i - _shift(i)
        new_rows.append(row)
    new_rows.sort(key=lambda r: int(r["episode_index"]))
    _write_jsonl(root / EPISODES_PATH, new_rows)

    stats_rows = _read_jsonl(root / EPISODES_STATS_PATH)
    if stats_rows:
        out = []
        for s in stats_rows:
            try:
                i = int(s.get("episode_index"))
            except (TypeError, ValueError):
                continue
            if i in epset:
                continue
            row = dict(s)
            row["episode_index"] = i - _shift(i)
            out.append(row)
        out.sort(key=lambda s: int(s["episode_index"]))
        _write_jsonl(root / EPISODES_STATS_PATH, out)

    info["total_episodes"] = remaining
    info["total_frames"] = max(
        0, int(info.get("total_frames") or 0) - removed_frames)
    if "total_videos" in info:
        info["total_videos"] = max(
            0, int(info["total_videos"]) - sum(video_counts.values()))
    (root / INFO_PATH).write_text(
        json.dumps(info, ensure_ascii=False, indent=2), encoding="utf-8")
    invalidate_summary(root)
    label = "/".join(map(str, eps))
    if len(eps) == 1:
        detail = (f"已删除第 {eps[0]} 条（{removed_frames} 帧），"
                  f"剩余 {remaining} 条；文件已移到 {trash.name}")
    else:
        detail = (f"已删除 {len(eps)} 条轨迹（第 {label} 条，共 {removed_frames} 帧），"
                  f"剩余 {remaining} 条；文件已移到 {trash.name}")
    return {"ok": True, "episode": eps[0], "episodes": eps,
            "frames": removed_frames,
            "remaining": int(info["total_episodes"]),
            "total_frames": int(info["total_frames"]),
            "trash": str(trash), "detail": detail}


def delete_episode(root, episode, confirm=False, dry_run=False):
    """Delete ONE episode, keeping the dataset loadable by official LeRobot."""
    return delete_episodes(root, [episode], confirm=confirm, dry_run=dry_run)


def _repair_candidate_ok(src, dst, length, episode):
    """A _trash file is only reusable if its contents match the metadata."""
    try:
        if src.suffix.lower() == ".parquet":
            import pyarrow.parquet as pq
            table = pq.read_table(src)
            if length is not None and table.num_rows != length:
                return False
            if "episode_index" in table.schema.names:
                if set(table.column("episode_index").to_pylist()) != {episode}:
                    return False
            return True
        if src.suffix.lower() == ".mp4":
            n = _video_frame_count(src)
            return bool(n) and (length is None or n == length)
    except Exception:                                    # noqa: BLE001
        return False
    return False


def repair_from_trash(root, dry_run=False):
    """Restore episode files the metadata still references from ``_trash``.

    A half-finished delete can move a parquet to the trash without updating
    meta/info.json, leaving a dataset that looks "不完整". This restores only
    files that are actually missing and validates row/frame counts first.
    Trash copies are kept (copy, not move), so the repair is reversible.
    """
    root = Path(root)
    info = read_info(root)
    if info is None:
        raise DatasetError(f"不是 LeRobot 数据集（缺 meta/info.json）：{root}")
    if not str(info.get("codebase_version") or "").startswith("v2"):
        raise DatasetError("从回收站修复目前只支持 V2.1 数据集")
    total = int(info.get("total_episodes") or 0)
    lengths = {}
    for r in _read_jsonl(root / EPISODES_PATH):
        try:
            lengths[int(r.get("episode_index"))] = int(r.get("length") or 0)
        except (TypeError, ValueError):
            continue
    trash_dirs = [dataset_trash_dir(root), root / TRASH_DIRNAME]
    backups = [f for d in trash_dirs if d.is_dir()
               for f in d.rglob("*") if f.is_file()]
    actions = []
    missing = []
    for ep in range(total):
        data, videos = _episode_files(root, info, ep)
        for dst in [data, *videos]:
            if dst.is_file():
                continue
            matches = [f for f in backups
                       if f.name == dst.name or f.name.endswith("__" + dst.name)]
            matches.sort(key=lambda f: f.stat().st_mtime, reverse=True)
            good = next((f for f in matches
                         if _repair_candidate_ok(f, dst, lengths.get(ep), ep)), None)
            if good is None:
                missing.append(str(dst))
            else:
                actions.append((good, dst))
    restored = [str(dst) for _, dst in actions]
    if dry_run:
        return {"ok": True, "dry_run": True, "restored": restored,
                "sources": [str(src) for src, _ in actions],
                "missing": missing,
                "detail": f"可恢复 {len(restored)} 个文件，仍缺 {len(missing)} 个"}
    for src, dst in actions:
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
    if actions:
        invalidate_summary(root)
    return {"ok": True, "restored": restored,
            "sources": [str(src) for src, _ in actions],
            "missing": missing,
            "detail": (f"已从回收站恢复 {len(restored)} 个文件"
                       + (f"；仍缺 {len(missing)} 个，需重录"
                          if missing else "；数据集已完整"))}


def first_task(root):
    p = Path(root) / TASKS_PATH
    try:
        with p.open(encoding="utf-8") as fh:
            for line in fh:
                line = line.strip()
                if line:
                    return json.loads(line).get("task")
    except (OSError, json.JSONDecodeError):
        pass
    return None


def count_files(root, pattern):
    d = Path(root) / "data"
    if not d.is_dir():
        return 0
    return len(list(d.rglob(pattern)))


def count_videos(root):
    d = Path(root) / "videos"
    if not d.is_dir():
        return 0
    return len(list(d.rglob("*.mp4")))


def dir_size_mb(root):
    total = 0
    try:
        for f in Path(root).rglob("*"):
            try:
                if f.is_file():
                    total += f.stat().st_size
            except OSError:
                pass
    except OSError:
        pass
    return total / (1024 * 1024)


EPISODES_PATH = Path("meta") / "episodes.jsonl"

# ``summarize`` walks every parquet + mp4 to report file counts and total size.
# On a dataset with hundreds of episodes that walk is slow, and one "set
# current" click used to repeat it three times across every registered dataset
# (select -> get -> list, twice, plus the status refresh). Cache the result and
# key it on the mtime/size of the three small metadata files that change when
# episodes are added — so a cached summary is never stale after recording, but
# repeated reads of an unchanged dataset are free.
_SUMMARY_CACHE = {}   # str(root) -> (signature, summary)


def _dataset_signature(root):
    """Cheap fingerprint; changes whenever the dataset's contents change."""
    sig = []
    for rel in (INFO_PATH, EPISODES_PATH, TASKS_PATH):
        try:
            st = (Path(root) / rel).stat()
            sig.append((st.st_mtime_ns, st.st_size))
        except OSError:
            sig.append((-1, -1))
    return tuple(sig)


def invalidate_summary(root=None):
    """Drop cached summaries after a create/archive/import mutation."""
    if root is None:
        _SUMMARY_CACHE.clear()
    else:
        _SUMMARY_CACHE.pop(str(Path(root)), None)


def summarize(root, name=None):
    """Live description of a dataset folder, or None if it isn't one."""
    root = Path(root)
    info = read_info(root)
    if info is None:
        return None
    key = str(root)
    sig = _dataset_signature(root)
    hit = _SUMMARY_CACHE.get(key)
    if hit is not None and hit[0] == sig:
        result = dict(hit[1])
        if name is not None:
            result["name"] = name
        return result
    episodes = int(info.get("total_episodes") or 0)
    version = str(info.get("codebase_version") or "?")
    parquet = count_files(root, "*.parquet")
    video_keys = [k for k, v in (info.get("features") or {}).items()
                  if v.get("dtype") == "video"]
    videos = count_videos(root)
    problems = feature_mismatch(info.get("features") or {}, OBS_SIZE)
    # v2.1 writes one parquet + one video per episode, so file counts must match
    # the index exactly. v3 packs episodes into shared chunk files, so a single
    # parquet for N episodes is normal — counting files there gave false
    # "incomplete" and hid perfectly readable datasets.
    chunked = version.startswith("v3")
    files_ok = parquet >= 1 if chunked else (
        parquet == episodes and videos == episodes * len(video_keys))
    result = {
        "name": root.name,          # cached without the caller's label
        "root": str(root),
        "version": version,
        "fps": info.get("fps"),
        "episodes": episodes,
        "frames": int(info.get("total_frames") or 0),
        "parquet_files": parquet,
        "videos": videos,
        "size_mb": round(dir_size_mb(root), 2),
        "task": first_task(root),
        "chunked": chunked,
        "action_names": list(((info.get("features") or {}).get("action") or {}).get("names") or []),
        "needs_name_fix": needs_name_fix(root),
        "complete": episodes > 0 and files_ok,
        "schema_ok": not problems,
        "schema_problems": problems,
    }
    _SUMMARY_CACHE[key] = (sig, result)
    if name is not None and name != root.name:
        result = dict(result)
        result["name"] = name
    return result


def playable(item, env_version=None):
    """Can this dataset be browsed/replayed *right now*, in this environment?

    The UI must not offer a dataset that would open to an empty screen, so this
    is deliberately strict: files present, index non-empty, layout complete,
    and the dataset version equal to the running LeRobot version.
    """
    return not playable_reason(item, env_version)


def playable_reason(item, env_version=None):
    """Why a dataset is NOT playable, as a user-facing sentence ('' = fine)."""
    if not item:
        return "数据集不存在"
    # `summarize()` returning a dict already proves meta/info.json parses, so
    # only an explicit False (from DatasetManager.list) means "not a dataset".
    if item.get("exists") is False:
        return "数据集目录不存在"
    if item.get("valid") is False:
        return "目录不是 LeRobot 数据集（缺 meta/info.json）"
    if int(item.get("episodes") or 0) <= 0:
        return "还没有采集到轨迹（0 条）"
    if not item.get("complete"):
        return "数据文件不完整（parquet/视频数量与索引对不上）"
    if env_version and str(item.get("version")) != str(env_version):
        return (f"数据集是 {item.get('version')}，当前回放环境是 {env_version}，"
                "版本不一致无法读取")
    return ""


def list_local(parent, recursive=False):
    """Every LeRobot dataset directly under `parent` (or one level deeper)."""
    parent = Path(parent)
    out = []
    if not parent.is_dir():
        return out
    dirs = parent.rglob("meta/info.json") if recursive else parent.glob("*/meta/info.json")
    for info_file in sorted(dirs):
        root = info_file.parent.parent
        if TRASH_DIRNAME in root.parts:
            continue
        s = summarize(root)
        if s:
            out.append(s)
    return out


def runtime_format():
    """Codebase version of the LeRobot importable by THIS interpreter.

    Read the version from site-packages first: importing lerobot loads torch
    and takes seconds, which used to be paid on every dataset creation and made
    the button feel stuck before any work had started.
    """
    fast = runtime_env.installed_lerobot_version(sys.executable)
    if fast:
        return str(fast)
    try:
        from lerobot.datasets.dataset_metadata import CODEBASE_VERSION
    except ImportError:
        from lerobot.datasets.lerobot_dataset import CODEBASE_VERSION
    return str(CODEBASE_VERSION)


def create_official(root, repo_id, fps, dataset_format="v2.1"):
    """Create a skeleton with LeRobot's own API, in the requested version.

    One GUI can manage v2.1 and v3 datasets even when its own Python has a
    different LeRobot: creation is dispatched to the interpreter that actually
    writes the requested version. Only the official ``LeRobotDataset.create``
    ever writes meta files.
    """
    root = Path(root)
    t0 = time.monotonic()
    # Resolve the writer FIRST (disk-only version read, no lerobot import).
    # The old code imported lerobot just to ask "which version am I?", which
    # cost seconds before any work started.
    py = runtime_env.lerobot_python_for_version(dataset_format)
    if not py:
        raise DatasetError(
            f"找不到能写入 {dataset_format} 数据的 LeRobot 环境。"
            "请安装配套环境（v2.1 用 lerobot==0.3.3），或用 SO101_PYTHON 指向它。")
    same = os.path.normcase(os.path.abspath(py)) == os.path.normcase(
        os.path.abspath(sys.executable))
    if same:
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
        out = LeRobotDataset.create(
            repo_id=repo_id, root=root, fps=fps,
            features=act_features(OBS_SIZE), robot_type=ROBOT_TYPE,
            use_videos=True)
        print(f"[create] {dataset_format} in-process: "
              f"{time.monotonic()-t0:.1f}s", flush=True)
        return out
    import subprocess
    print(f"[create] {dataset_format} dispatched to {py} "
          f"(resolve {time.monotonic()-t0:.1f}s)", flush=True)
    if root.exists() and any(root.iterdir()):
        raise DatasetError(f"目录非空，无法创建数据集：{root}")
    if root.exists():
        root.rmdir()
    root.parent.mkdir(parents=True, exist_ok=True)
    cmd = [py, "-m", "scripts.create_dataset", "--root", str(root),
           "--repo-id", repo_id, "--fps", str(fps), "--format", dataset_format]
    got = subprocess.run(cmd, cwd=str(ROOT), capture_output=True, text=True,
                         timeout=300)
    if got.returncode != 0:
        tail = (got.stderr or got.stdout or "").strip().splitlines()
        raise DatasetError(f"创建 {dataset_format} 数据集失败："
                           + (tail[-1] if tail else f"rc={got.returncode}"))
    print(f"[create] {dataset_format} child done: "
          f"{time.monotonic()-t0:.1f}s total", flush=True)
    return None


# ---------------------------------------------------------------- registry
class DatasetRegistry:
    """Tiny JSON registry: {"version", "current", "entries": [...]}."""

    def __init__(self, path=None, default_parent=None):
        self.path = Path(path) if path else runtime_env.config_file("datasets.json")
        if not self.path.is_absolute():
            self.path = ROOT / self.path
        self.default_parent = normalize_parent(default_parent)
        self._data = self._load()

    # -- io
    def _load(self):
        if self.path.is_file():
            try:
                data = json.loads(self.path.read_text(encoding="utf-8"))
                if isinstance(data, dict) and isinstance(data.get("entries"), list):
                    data.setdefault("current", None)
                    return data
            except (OSError, json.JSONDecodeError):
                pass
        return {"version": REGISTRY_VERSION, "current": None, "entries": []}

    def save(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(self._data, ensure_ascii=False, indent=2), encoding="utf-8")
        os.replace(tmp, self.path)

    # -- entries
    @property
    def entries(self):
        return list(self._data.get("entries") or [])

    @property
    def current(self):
        return self._data.get("current")

    def set_current(self, root):
        # Keep project-internal paths portable: no absolute home/drive letter
        # is written into a file that travels with the source tree.
        self._data["current"] = runtime_env.display_path(root) if root else None
        self.save()

    def upsert(self, entry):
        root = path_key(entry["root"])
        entries = [e for e in self.entries if path_key(e.get("root", "")) != root]
        merged = {**next((e for e in self.entries if path_key(e.get("root", "")) == root), {}),
                  **entry}
        entries.append(merged)
        entries.sort(key=lambda e: str(e.get("name", "")).lower())
        self._data["entries"] = entries
        self.save()
        return merged

    def remove(self, root):
        root_key = path_key(root)
        before = len(self.entries)
        self._data["entries"] = [e for e in self.entries
                                 if path_key(e.get("root", "")) != root_key]
        if self.current and path_key(resolve_stored(self.current)) == root_key:
            self._data["current"] = None
        self.save()
        return len(self._data["entries"]) != before


def resolve_stored(path):
    """Resolve a registry path; relative ones are relative to the project."""
    p = Path(str(path)).expanduser()
    return p if p.is_absolute() else ROOT / p


def path_key(path):
    """Case-insensitive identity for a path (Windows-safe)."""
    try:
        return str(Path(path).resolve()).replace("\\", "/").lower()
    except (OSError, ValueError):
        return str(path).replace("\\", "/").lower()


# ---------------------------------------------------------------- manager
def open_for_append(root, expected_version=None, obs_size=OBS_SIZE, repo_id=None):
    """Open an existing dataset so new episodes can be appended to it.

    This is the same thing lerobot >= 0.4 does in ``LeRobotDataset.resume``:
    load the existing dataset from disk, then keep calling add_frame /
    save_episode (episode_index continues from ``meta.total_episodes``).

    Raises EmptyDataset when the folder holds no episodes — the caller may then
    recreate the skeleton, because lerobot cannot resume a 0-episode folder
    without trying to reach the HuggingFace Hub.
    """
    root = Path(root)
    info = read_info(root)
    if info is None:
        raise DatasetError(f"不是 LeRobot 数据集（缺 meta/info.json）：{root}")
    version = info.get("codebase_version")
    if expected_version and version != expected_version:
        raise DatasetError(
            f"数据集版本 {version} 与当前 LeRobot {expected_version} 不一致，"
            "混写会产出无法训练的目录；请新建 v2.1 数据集或先转换版本")
    problems = feature_mismatch(info.get("features") or {}, obs_size)
    if problems:
        raise DatasetError("数据集 schema 与本项目不一致：" + "；".join(problems))

    episodes = int(info.get("total_episodes") or 0)
    parquet = count_files(root, "*.parquet")
    if episodes == 0:
        if parquet or count_videos(root):
            raise DatasetError(
                f"数据集元数据记录 0 条，但含 {parquet} 个 parquet / "
                f"{count_videos(root)} 个视频，疑似损坏，拒绝写入：{root}")
        raise EmptyDataset(f"空数据集：{root}")
    if parquet != episodes:
        raise DatasetError(
            f"数据集不完整：info 记录 {episodes} 条，实际 {parquet} 个 parquet，"
            "拒绝写入（避免续录把索引写乱）")

    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    return LeRobotDataset(repo_id=repo_id or runtime_env.default_repo_id(root.name), root=str(root),
                          download_videos=False)


class DatasetManager:
    def __init__(self, registry):
        self.registry = registry

    # -- listing ---------------------------------------------------------
    def list(self, scan_extra=False):
        """Registered datasets with live stats.

        By default this does NOT scan the filesystem: a parent folder with many
        large datasets made the list take tens of seconds on every page load.
        The list shows only datasets the user explicitly created / imported /
        scanned in. Pass ``scan_extra=True`` (or use the 扫描 button) to walk
        ``default_parent`` once and discover untracked datasets.
        """
        items, seen = [], set()
        for e in self.registry.entries:
            root = Path(e["root"])
            k = path_key(root)
            seen.add(k)
            s = summarize(root, name=e.get("name"))
            item = dict(e)
            item.update({k2: v for k2, v in (s or {}).items() if v is not None})
            item.setdefault("format", e.get("format") or (s or {}).get("version"))
            item.update({
                "tracked": True,
                "exists": root.is_dir(),
                "valid": s is not None,
                "status": "ok" if s and s["complete"] else
                          ("empty" if s else ("missing" if not root.is_dir() else "invalid")),
            })
            items.append(item)
        if scan_extra:
            for s in list_local(self.registry.default_parent):
                k = path_key(s["root"])
                if k in seen:
                    continue
                seen.add(k)
                item = dict(s)
                item.update({"tracked": False, "exists": True, "valid": True,
                             "status": "ok" if s["complete"] else "empty"})
                items.append(item)
        current = (resolve_stored(self.registry.current)
                   if self.registry.current else None)
        items.sort(key=lambda i: (0 if current and path_key(i["root"]) == path_key(current) else 1,
                                  str(i.get("name", "")).lower()))
        return items

    def get(self, key):
        """Look up by name, absolute path, or repo_id. Returns entry or None."""
        if not key:
            return None
        raw = str(key).strip().strip('"')
        candidates = []
        p = Path(raw)
        for base in (p, ROOT / p):
            try:
                if base.exists():
                    candidates.append(path_key(base))
            except OSError:
                pass
        if os.path.isabs(raw):
            candidates.append(path_key(p))
        for item in self.list():
            if (path_key(item["root"]) in candidates
                    or str(item.get("name", "")).lower() == raw.lower()
                    or str(item.get("repo_id", "")).lower() == raw.lower()):
                return item
        # last resort: an existing folder that was never registered
        for base in (p, ROOT / p):
            if base.is_dir() and read_info(base):
                s = summarize(base)
                if s:
                    s.update({"tracked": False, "exists": True, "valid": True,
                              "status": "ok" if s["complete"] else "empty"})
                    return s
        return None

    # -- mutation --------------------------------------------------------
    def create(self, name, parent=None, fps=30, task=None, repo_id=None,
               obs_size=OBS_SIZE, reuse=False, set_current=False, dry_run=False,
               dataset_format="v2.1"):
        """Create an empty dataset (or reuse an existing one) and register it."""
        name = validate_name(name)
        parent = normalize_parent(parent, self.registry.default_parent)
        root = parent / name
        repo_id = resolve_repo_id(repo_id, name)
        fmt = str(dataset_format or "v2.1")

        if root.exists():
            info = read_info(root)
            if info is not None:
                if not reuse:
                    raise DatasetError(
                        f"'{root}' 已是一个数据集（{info.get('total_episodes', 0)} 条）。"
                        "勾选『复用已有数据集』即可继续往里录。")
                problems = feature_mismatch(info.get("features") or {}, obs_size)
                if problems:
                    raise DatasetError("已有数据集 schema 不兼容：" + "；".join(problems))
                existing_format = str(info.get("codebase_version") or "v2.1")
                if (not dry_run and existing_format.startswith("v")
                        and existing_format != fmt):
                    raise DatasetError(
                        f"已有数据集是 {existing_format}，不能按 {fmt} 复用；"
                        "请换一个名称或选择与已有数据相同的格式。")
                entry = self._register(root, info, repo_id, task or first_task(root))
                if set_current:
                    self.registry.set_current(root)
                return entry
            if any(root.iterdir()):
                raise DatasetError(f"目录已存在且不是 LeRobot 数据集（非空）：{root}")
            root.rmdir()          # empty leftover from an aborted run

        parent.mkdir(parents=True, exist_ok=True)
        task = (task or "").strip() or "Pick up the small box and place it into the big box"
        try:
            if dry_run:
                self._create_dry_run(root, fps, obs_size)
            else:
                create_official(root, repo_id, fps, fmt)
        except DatasetError:
            raise
        except Exception as exc:
            raise DatasetError(f"创建数据集失败：{type(exc).__name__}: {exc}") from exc

        entry = self._register(root, read_info(root), repo_id, task, fps=fps, obs_size=obs_size)
        if set_current:
            self.registry.set_current(root)
        return entry

    def _create_dry_run(self, root, fps, obs_size):
        root.mkdir(parents=True, exist_ok=False)
        (root / "meta").mkdir()
        info = {"codebase_version": "jsonl", "dry_run": True, "fps": fps,
                "robot_type": ROBOT_TYPE, "total_episodes": 0, "total_frames": 0,
                "features": act_features(obs_size)}
        (root / INFO_PATH).write_text(json.dumps(info, indent=2), encoding="utf-8")

    def _register(self, root, info, repo_id, task, fps=None, obs_size=OBS_SIZE):
        existing = next((e for e in self.registry.entries
                         if path_key(e.get("root", "")) == path_key(root)), {})
        entry = {
            "name": Path(root).name,
            "root": str(Path(root)),
            "repo_id": repo_id,
            "format": dataset_format(root) if read_info(root) else None,
            "task": task,
            "fps": fps or (info or {}).get("fps") or existing.get("fps") or 30,
            "obs_size": obs_size,
            "created_at": existing.get("created_at") or time.strftime("%Y-%m-%d %H:%M:%S"),
        }
        self.registry.upsert(entry)
        return {**self.get(str(root)), **entry}

    def select(self, key, must_exist=True):
        """Make a dataset the recording target."""
        item = self.get(key)
        if item is None:
            raise DatasetError(f"找不到数据集：{key}")
        root = Path(item["root"])
        if must_exist:
            if not root.is_dir():
                raise DatasetError(f"数据集目录不存在：{root}")
            info = read_info(root)
            if info is None:
                raise DatasetError(f"不是 LeRobot 数据集（缺 meta/info.json）：{root}")
            problems = feature_mismatch(info.get("features") or {}, OBS_SIZE)
            if problems:
                raise DatasetError("数据集 schema 与本项目不一致：" + "；".join(problems))
        if not item.get("tracked"):
            self._register(root, read_info(root), item.get("repo_id") or runtime_env.default_repo_id(root.name),
                           item.get("task"))
        self.registry.set_current(root)
        return self.get(str(root))

    def import_path(self, path):
        """Register a dataset that lives outside the default parent folder."""
        p = Path(str(path).strip().strip('"')).expanduser()
        if not p.is_absolute():
            p = ROOT / p
        if not p.is_dir():
            raise DatasetError(f"目录不存在：{p}")
        info = read_info(p)
        if info is None:
            raise DatasetError(f"该目录不是 LeRobot 数据集（缺 meta/info.json）：{p}")
        problems = feature_mismatch(info.get("features") or {}, OBS_SIZE)
        entry = self._register(p, info, runtime_env.default_repo_id(p.name), first_task(p))
        return {**entry, "schema_problems": problems}

    def delete_episodes(self, key, episodes, confirm=False, dry_run=False):
        """Remove several episodes from a dataset (recoverable via _trash)."""
        item = self.get(key)
        if item is None:
            raise DatasetError(f"找不到数据集：{key}")
        root = Path(item["root"])
        if not root.is_dir():
            raise DatasetError(f"目录已不存在：{root}")
        return delete_episodes(root, episodes, confirm=confirm, dry_run=dry_run)

    def delete_episode(self, key, episode, confirm=False, dry_run=False):
        """Remove one episode from a dataset (recoverable: files go to _trash)."""
        return self.delete_episodes(key, [episode], confirm=confirm, dry_run=dry_run)

    def repair_from_trash(self, key, dry_run=False):
        """Restore missing episode files from the dataset's _trash folder."""
        item = self.get(key)
        if item is None:
            raise DatasetError(f"找不到数据集：{key}")
        root = Path(item["root"])
        if not root.is_dir():
            raise DatasetError(f"目录已不存在：{root}")
        return repair_from_trash(root, dry_run=dry_run)

    def compact_episode_numbering(self, key, dry_run=False):
        """Renumber episodes 0..N-1 after a failed delete left a hole."""
        item = self.get(key)
        if item is None:
            raise DatasetError(f"找不到数据集：{key}")
        root = Path(item["root"])
        if not root.is_dir():
            raise DatasetError(f"目录已不存在：{root}")
        return compact_episode_numbering(root, dry_run=dry_run)

    def archive(self, key):
        """Move the dataset folder into <parent>/_trash (recoverable delete)."""
        item = self.get(key)
        if item is None:
            raise DatasetError(f"找不到数据集：{key}")
        root = Path(item["root"]).resolve()
        if not root.is_dir():
            self.registry.remove(root)
            raise DatasetError(f"目录已不存在，已从列表移除：{root}")
        if read_info(root) is None:
            raise DatasetError(f"拒绝删除：不是 LeRobot 数据集目录：{root}")
        if root == ROOT or root.parent == root:
            raise DatasetError("拒绝删除项目根目录或磁盘根目录")
        trash = root.parent / TRASH_DIRNAME
        trash.mkdir(parents=True, exist_ok=True)
        target = trash / f"{root.name}-{time.strftime('%Y%m%d-%H%M%S')}"
        try:
            shutil.move(str(root), str(target))
        except OSError as exc:
            raise DatasetError(f"移动到回收站失败（文件被占用？）：{exc}") from exc
        self.registry.remove(root)
        return {"ok": True, "detail": f"已移入回收站：{target}", "trash": str(target)}
