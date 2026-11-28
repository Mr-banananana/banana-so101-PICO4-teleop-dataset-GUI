"""Tests for scripts/dataset_manager.py — dataset create / pick / resume / archive.

Groups:
  A. name & path validation
  B. registry persistence (upsert / dedupe / current / remove)
  C. create (fresh, duplicate, reuse, leftover empty dir, junk dir, dry-run)
  D. listing / scanning / live summary
  E. resume: append an episode to an existing dataset (the real recording path)
  F. schema + version guards (wrong shape, wrong LeRobot version)
  G. import a dataset that lives outside the default parent
  H. archive (moves to _trash, data stays recoverable)
  I. empty-dataset handling
  J. lookup by name / path / repo_id
  K. single-episode delete (renumber, keep LeRobot loadable)
  L. video/action alignment check + multi-select batch delete

Usage:
  python -m scripts.test_dataset_manager
"""
import json
import shutil
import sys
from pathlib import Path

import numpy as np

sys.argv = ["test"]
from scripts import dataset_manager as dm
from scripts.act_features import OBS_SIZE

TMP = Path("artifacts/dsm-tests")
PASS, FAIL = [], []


def check(name, cond, detail=""):
    (PASS if cond else FAIL).append(name)
    print(f"[{'PASS' if cond else 'FAIL'}] {name}" + (f" — {detail}" if detail else ""))
    return bool(cond)


def expect_error(name, fn, exc=dm.DatasetError, contains=""):
    try:
        fn()
    except exc as e:
        ok = contains.lower() in str(e).lower()
        check(name, ok, f"raised: {e}" if not ok else str(e)[:60])
        return True
    except Exception as e:                      # noqa: BLE001
        check(name, False, f"wrong exception {type(e).__name__}: {e}")
        return False
    check(name, False, "no exception raised")
    return False


def record(root, episodes=2, frames=4, task="probe task"):
    """Write episodes with the real sink so files match the GUI's output."""
    from scripts.recorder import LeRobotSink

    class A:
        dataset_root = str(root)
        repo_id = f"user/{Path(root).name}"
        fps = 30
    A.task = task

    sink = LeRobotSink(A())
    img = np.zeros((OBS_SIZE, OBS_SIZE, 3), np.uint8)
    for ep in range(episodes):
        for i in range(frames):
            img[:] = (i * 40 + ep * 10) % 255
            sink.add_frame({
                "observation.state": np.full(6, 0.1 * ep, np.float32),
                "action": np.full(6, 0.5, np.float32),
                "observation.images.cam_front": img,
                "task": task,
            })
        sink.save_episode()
    sink.close()


def fresh():
    if TMP.exists():
        try:
            shutil.rmtree(TMP)
        except Exception:
            pass
    TMP.mkdir(parents=True, exist_ok=True)
    return TMP


def main():
    fresh()
    data = TMP / "data"
    data.mkdir()
    reg = dm.DatasetRegistry(TMP / "registry.json", default_parent=data)
    mgr = dm.DatasetManager(reg)

    # ---------------- A. validation ----------------
    for good in ("so101_box_a", "A1", "a.b-c_d", "x" * 64):
        try:
            dm.validate_name(good)
            check(f"A ok name {good[:12]!r}", True)
        except dm.DatasetError as e:
            check(f"A ok name {good[:12]!r}", False, str(e))
    for bad in ("", "  ", "a/b", "a\\b", "..", ".hidden", "-lead", "中文",
                "a b", "x" * 65, "CON", "lpt3"):
        expect_error(f"A reject {bad[:12]!r}", lambda b=bad: dm.validate_name(b))
    check("A normalize relative parent -> project root",
          str(dm.normalize_parent("data")) == str((dm.ROOT / "data").resolve()))
    a_file = TMP / "afile.txt"
    a_file.write_text("x", encoding="utf-8")
    expect_error("A parent that is a file rejected",
                 lambda: dm.normalize_parent(a_file))
    expect_error("A bad repo_id rejected",
                 lambda: dm.resolve_repo_id("no-slash", "x"))
    check("A auto repo_id uses configured namespace",
          dm.resolve_repo_id(None, "x") == f"{dm.runtime_env.repo_namespace()}/x",
          dm.resolve_repo_id(None, "x"))

    # ---------------- B. registry ----------------
    check("B empty registry load", reg.entries == [] and reg.current is None)
    reg.upsert({"name": "x", "root": str(data / "x"), "repo_id": "user/x"})
    reg.upsert({"name": "x", "root": str(data / "x"), "task": "t"})
    check("B upsert dedupes by path", len(reg.entries) == 1, str(reg.entries))
    check("B upsert merges fields",
          reg.entries[0].get("repo_id") == "user/x" and reg.entries[0].get("task") == "t")
    reg.set_current(data / "x")
    reg2 = dm.DatasetRegistry(TMP / "registry.json", default_parent=data)
    check("B persists across reload",
          len(reg2.entries) == 1 and reg2.current.endswith("x"), reg2.current)
    check("B remove drops entry + current",
          reg2.remove(data / "x") and reg2.entries == [] and reg2.current is None)

    # ---------------- C. create ----------------
    e = mgr.create("ds-a", parent=data, task="pick", set_current=True)
    root_a = data / "ds-a"
    check("C1 folder created", root_a.is_dir())
    check("C2 meta/info.json written", (root_a / "meta/info.json").is_file())
    info = dm.read_info(root_a)
    check("C3 version v2.1", info.get("codebase_version") == "v2.1", info.get("codebase_version"))
    check("C4 fps + episodes", info.get("fps") == 30 and info.get("total_episodes") == 0)
    check("C5 entry registered",
          e["name"] == "ds-a" and dm.path_key(e["root"]) == dm.path_key(root_a),
          f"{e.get('name')} @ {e.get('root')}")
    check("C6 set_current", dm.path_key(reg.current) == dm.path_key(root_a))
    check("C7 schema matches project",
          dm.feature_mismatch(info["features"], OBS_SIZE) == [])

    expect_error("C8 duplicate refused", lambda: mgr.create("ds-a", parent=data),
                 contains="已是一个数据集")
    e_reuse = mgr.create("ds-a", parent=data, reuse=True)
    check("C9 reuse accepted", e_reuse["name"] == "ds-a" and dm.path_key(e_reuse["root"]) == dm.path_key(root_a))
    expect_error("C10 bad name in create",
                 lambda: mgr.create("bad name", parent=data))
    expect_error("C11 bad repo_id in create",
                 lambda: mgr.create("ds-repo", parent=data, repo_id="nope"))

    leftover = data / "ds-leftover"
    leftover.mkdir()
    e_left = mgr.create("ds-leftover", parent=data)
    check("C12 empty leftover dir reclaimed",
          (Path(e_left["root"]) / "meta/info.json").is_file())

    junk = data / "ds-junk"
    junk.mkdir()
    (junk / "keep.txt").write_text("user data", encoding="utf-8")
    expect_error("C13 non-empty non-dataset dir refused",
                 lambda: mgr.create("ds-junk", parent=data), contains="非空")
    check("C14 junk dir untouched", (junk / "keep.txt").is_file())

    dry = mgr.create("ds-dry", parent=TMP / "dry", dry_run=True)
    check("C15 dry-run dataset", dm.read_info(dry["root"])["codebase_version"] == "jsonl")

    # new parent folder is created on demand
    e_nested = mgr.create("ds-nested", parent=TMP / "deep" / "er", task="t")
    check("C16 nested parent created", (TMP / "deep" / "er" / "ds-nested" / "meta/info.json").is_file())

    # ---------------- D. listing ----------------
    record(root_a, episodes=2, frames=4)
    items = {i["name"]: i for i in mgr.list()}
    a = items.get("ds-a", {})
    check("D1 live episodes", a.get("episodes") == 2, str(a.get("episodes")))
    check("D2 live frames", a.get("frames") == 8, str(a.get("frames")))
    check("D3 complete flag", a.get("complete") is True)
    check("D4 parquet/video counts", a.get("parquet_files") == 2 and a.get("videos") == 2)
    check("D5 tracked + current first",
          a.get("tracked") is True and mgr.list()[0]["name"] == "ds-a",
          str([i["name"] for i in mgr.list()][:3]))
    check("D6 size reported", (a.get("size_mb") or 0) > 0, str(a.get("size_mb")) + " MB")
    check("D7 empty dataset status", items["ds-nested"]["status"] == "empty",
          items["ds-nested"]["status"])

    untracked = data / "ds-untracked"
    record(untracked, episodes=1, frames=3)
    # Default list() no longer auto-scans (it was slow on big parents); the
    # scan button / scan_extra=True is the explicit discovery path.
    items = {i["name"]: i for i in mgr.list(scan_extra=True)}
    check("D8 scan finds untracked dataset",
          items.get("ds-untracked", {}).get("tracked") is False)
    check("D8b default list does NOT auto-scan the parent",
          "ds-untracked" not in {i["name"] for i in mgr.list()})
    check("D9 list_local finds all",
          {d["name"] for d in dm.list_local(data)} >= {"ds-a", "ds-untracked"})

    # ---------------- E. resume (append) ----------------
    from scripts.recorder import LeRobotSink

    class A:
        dataset_root = str(root_a)
        repo_id = "user/ds-a"
        fps = 30
        task = "probe task"

    sink = LeRobotSink(A())                      # auto mode -> resume
    check("E1 sink resumed existing dataset", getattr(sink, "resumed", False) is True)
    check("E2 totals seeded", sink.total_episodes == 2 and sink.total_frames == 8,
          f"{sink.total_episodes}/{sink.total_frames}")
    img = np.zeros((OBS_SIZE, OBS_SIZE, 3), np.uint8)
    for i in range(3):
        sink.add_frame({"observation.state": np.full(6, 0.9, np.float32),
                        "action": np.full(6, 0.9, np.float32),
                        "observation.images.cam_front": img, "task": "probe task"})
    sink.save_episode()
    sink.close()

    info = dm.read_info(root_a)
    check("E3 episode appended", info["total_episodes"] == 3, str(info["total_episodes"]))
    check("E4 frames appended", info["total_frames"] == 11, str(info["total_frames"]))
    check("E5 one parquet per episode", dm.count_files(root_a, "*.parquet") == 3)
    check("E6 one video per episode", dm.count_videos(root_a) == 3)
    check("E7 splits updated", info.get("splits", {}).get("train") == "0:3", str(info.get("splits")))

    # the browser reads the appended episodes back
    from scripts import dataset_browser
    b = dataset_browser.EpisodeBrowser(str(root_a))
    check("E8 browser sees 3 episodes", b.info()["episodes"] == 3)
    check("E9 appended episode readable", b.count(2) == 3, str(b.count(2)))
    frame = b.frame(2, 1)
    check("E10 frame decodes", frame is not None and frame[0][:2] == b"\xff\xd8")

    # mode=create must refuse an existing dataset
    try:
        LeRobotSink(A(), mode="create")
        check("E11 mode=create refuses existing", False)
    except ValueError as exc:
        check("E11 mode=create refuses existing", "already holds a dataset" in str(exc))

    # ---------------- F. schema / version guards ----------------
    bad_shape = data / "ds-badshape"
    record(bad_shape, episodes=1, frames=2)
    p = bad_shape / "meta/info.json"
    inf = json.loads(p.read_text(encoding="utf-8"))
    inf["features"]["observation.images.cam_front"]["shape"] = [256, 256, 3]
    p.write_text(json.dumps(inf), encoding="utf-8")
    check("F1 summarize flags schema", dm.summarize(bad_shape)["schema_ok"] is False)
    expect_error("F2 select rejects schema", lambda: mgr.select(bad_shape), contains="schema")
    expect_error("F3 open_for_append rejects schema",
                 lambda: dm.open_for_append(bad_shape, expected_version="v2.1"),
                 contains="schema")

    v3 = data / "ds-v3"
    record(v3, episodes=1, frames=2)
    p = v3 / "meta/info.json"
    inf = json.loads(p.read_text(encoding="utf-8"))
    inf["codebase_version"] = "v3.0"
    p.write_text(json.dumps(inf), encoding="utf-8")
    expect_error("F4 version mismatch rejected",
                 lambda: dm.open_for_append(v3, expected_version="v2.1"),
                 contains="版本")

    # ---------------- G. import ----------------
    outside = TMP / "outside"
    outside.mkdir()
    record(outside / "ds-import", episodes=1, frames=2)
    e_imp = mgr.import_path(outside / "ds-import")
    check("G1 import registers", e_imp["tracked"] is True and e_imp["name"] == "ds-import")
    check("G2 import visible in list",
          any(i["name"] == "ds-import" for i in mgr.list()))
    sel = mgr.select(e_imp["root"])
    check("G3 select imported dataset",
          dm.path_key(reg.current) == dm.path_key(outside / "ds-import"), str(sel["name"]))
    expect_error("G4 import missing dir",
                 lambda: mgr.import_path(outside / "nope"))
    plain = TMP / "plain"
    plain.mkdir()
    expect_error("G5 import non-dataset dir", lambda: mgr.import_path(plain))
    check("G6 import does not copy data",
          (outside / "ds-import" / "meta/info.json").is_file())

    # ---------------- H. archive ----------------
    res = mgr.archive(outside / "ds-import")
    check("H1 archive moves folder", not (outside / "ds-import").exists())
    moved = Path(res["trash"])
    check("H2 trash keeps data", (moved / "meta/info.json").is_file()
          and dm.count_files(moved, "*.parquet") == 1)
    check("H3 trash under parent/_trash",
          dm.path_key(moved.parent) == dm.path_key(outside / dm.TRASH_DIRNAME),
          f"{moved.parent}")
    check("H4 registry entry removed",
          all(i["name"] != "ds-import" for i in mgr.list()))
    expect_error("H5 archive non-dataset refused", lambda: mgr.archive(plain))
    expect_error("H6 archive missing dataset refused", lambda: mgr.archive(data / "nope"))

    # ---------------- I. empty dataset ----------------
    nested = TMP / "deep" / "er" / "ds-nested"
    expect_error("I1 open empty raises EmptyDataset",
                 lambda: dm.open_for_append(nested, expected_version="v2.1"),
                 exc=dm.EmptyDataset)

    class A2:
        dataset_root = str(nested)
        repo_id = "user/ds-nested"
        fps = 30
        task = "t"

    sink2 = LeRobotSink(A2())        # empty skeleton -> recreated, not an error
    check("I2 empty dataset reopened for writing", getattr(sink2, "resumed", False) is False)
    sink2.add_frame({"observation.state": np.zeros(6, np.float32),
                     "action": np.zeros(6, np.float32),
                     "observation.images.cam_front": img, "task": "t"})
    sink2.save_episode()
    sink2.close()
    check("I3 first episode written into recreated dataset",
          dm.read_info(nested)["total_episodes"] == 1)

    # ---------------- J. lookup ----------------
    check("J1 get by name", (mgr.get("ds-a") or {}).get("name") == "ds-a")
    check("J2 get by absolute path", (mgr.get(str(root_a)) or {}).get("name") == "ds-a")
    ds_a_repo = (mgr.get("ds-a") or {}).get("repo_id")
    check("J3 get by repo_id", (mgr.get(ds_a_repo) or {}).get("name") == "ds-a",
          f"repo_id={ds_a_repo}")
    check("J4 path_key case-insensitive",
          dm.path_key("C:/Foo/Bar") == dm.path_key("c:/foo/bar"))
    check("J5 get unknown returns None", mgr.get("nope-nope") is None)

    # ---------- K. episode-level delete (renumber, keep LeRobot loadable) ----
    del_root = data / "ds-episode-delete"
    record(del_root, episodes=4, frames=5)
    eps = dm.list_episodes(del_root)
    check("K1 lists every episode with its length",
          [e["episode"] for e in eps["episodes"]] == [0, 1, 2, 3]
          and all(e["frames"] == 5 for e in eps["episodes"]), str(eps["episodes"]))
    info_before = dm.read_info(del_root)
    try:
        dm.delete_episode(del_root, 1)
        check("K2 delete without confirm is refused", False, "no exception")
    except dm.DatasetError:
        check("K2 delete without confirm is refused",
              dm.read_info(del_root)["total_episodes"] == 4)

    dry = dm.delete_episode(del_root, 1, dry_run=True)
    check("K3 dry-run reports without touching files",
          dry.get("dry_run") and dry.get("shifted") == 2
          and dm.read_info(del_root)["total_episodes"] == 4)

    res = dm.delete_episode(del_root, 1, confirm=True)
    info_after = dm.read_info(del_root)
    left = [e["episode"] for e in dm.list_episodes(del_root)["episodes"]]
    check("K4 remaining episodes renumbered contiguously",
          left == [0, 1, 2] and info_after["total_episodes"] == 3, str(left))
    check("K5 frame total drops by the deleted length",
          info_after["total_frames"] == info_before["total_frames"] - 5,
          f"{info_before['total_frames']} -> {info_after['total_frames']}")
    files = sorted(p.name for p in (del_root / "data" / "chunk-000").glob("*.parquet"))
    check("K6 parquet files renumbered without holes",
          files == ["episode_000000.parquet", "episode_000001.parquet",
                    "episode_000002.parquet"], str(files))
    check("K7 deleted episode moved to _trash with meta backups",
          Path(res["trash"]).is_dir()
          and any(Path(res["trash"]).glob("*.parquet"))
          and (Path(res["trash"]) / "info.json.bak").is_file())
    import pandas as pd
    df = pd.read_parquet(del_root / "data/chunk-000/episode_000001.parquet")
    check("K8 parquet episode_index rewritten, index compacted",
          set(df["episode_index"].unique()) == {1}
          and df["index"].iloc[0] == 5, f"index0={df['index'].iloc[0]}")
    try:
        dm.delete_episode(del_root, 9, confirm=True)
        check("K9 out-of-range episode refused", False, "no exception")
    except dm.DatasetError:
        check("K9 out-of-range episode refused", True)

    # ---------- L. alignment check + multi-select delete -------------------
    batch_root = data / "ds-batch-delete"
    record(batch_root, episodes=5, frames=4)
    good = dm.episode_alignment(batch_root, 0)
    check("L1 healthy episode passes alignment check",
          good.get("aligned") is True and good.get("video_frames") == 4,
          str(good))
    # Swap in a longer mp4 at the same index: the classic stale-video bug that
    # makes replay show only the opening seconds.
    long_root = data / "ds-long-video"
    record(long_root, episodes=1, frames=9)
    info_b = dm.read_info(batch_root)
    info_l = dm.read_info(long_root)
    _, videos_b = dm._episode_files(batch_root, info_b, 0)
    _, videos_l = dm._episode_files(long_root, info_l, 0)
    shutil.copy2(videos_l[0], videos_b[0])
    bad = dm.episode_alignment(batch_root, 0)
    check("L2 stale mp4 flagged as misaligned",
          bad.get("aligned") is False and bad.get("video_frames") == 9, str(bad))

    expect_error("L3 empty selection refused",
                 lambda: dm.delete_episodes(batch_root, [], confirm=True))
    dry_multi = dm.delete_episodes(batch_root, [1, 3], dry_run=True)
    check("L4 batch dry-run leaves files alone",
          dry_multi.get("dry_run") and dry_multi.get("episodes") == [1, 3]
          and dm.read_info(batch_root)["total_episodes"] == 5)
    info_b = dm.read_info(batch_root)
    res_multi = dm.delete_episodes(batch_root, [3, 1, 3], confirm=True)
    left_multi = [e["episode"] for e in dm.list_episodes(batch_root)["episodes"]]
    check("L5 multi-delete dedupes, renumbers contiguously",
          left_multi == [0, 1, 2]
          and dm.read_info(batch_root)["total_episodes"] == 3, str(left_multi))
    check("L6 multi-delete subtracts every removed episode's frames",
          dm.read_info(batch_root)["total_frames"] ==
          info_b["total_frames"] - 8, str(dm.read_info(batch_root)["total_frames"]))
    trash_multi = Path(res_multi["trash"])
    check("L7 both removed episodes are recoverable in _trash",
          "episodes_000001-000003" in trash_multi.name
          and len(list(trash_multi.glob("*episode_*.parquet*"))) == 2,
          trash_multi.name)
    df_multi = pd.read_parquet(
        batch_root / "data/chunk-000/episode_000001.parquet")
    # New episode 1 was old episode 2: only episode 1 (4 frames) was deleted
    # before it, so its global frame index shifts from 8 down to 4.
    check("L8 survivor parquet index compacted by the earlier deletion",
          set(df_multi["episode_index"].unique()) == {1}
          and df_multi["index"].iloc[0] == 4,
          f"index0={df_multi['index'].iloc[0]}")
    check("L9 official loader still sees every remaining file",
          dm.summarize(batch_root)["complete"] is True,
          str(dm.summarize(batch_root)))

    # ---------- M. repair a half-finished delete ---------------------------
    rep_root = data / "ds-repair"
    record(rep_root, episodes=2, frames=4)
    parquet = rep_root / "data/chunk-000/episode_000001.parquet"
    sim_trash = rep_root / "_trash/sim-failed-delete"
    sim_trash.mkdir(parents=True, exist_ok=True)
    shutil.move(str(parquet), str(sim_trash / parquet.name))
    check("M1 missing parquet is reported as incomplete",
          dm.summarize(rep_root)["complete"] is False)
    expect_error("M2 delete refuses a partially broken episode",
                 lambda: dm.delete_episodes(rep_root, [1], dry_run=True),
                 contains="缺少文件")
    plan = dm.repair_from_trash(rep_root, dry_run=True)
    check("M3 dry-run finds the trash copy without writing",
          len(plan["restored"]) == 1 and not parquet.is_file()
          and not plan["missing"])
    fixed = dm.repair_from_trash(rep_root)
    check("M4 repair restores the file and keeps the trash backup",
          parquet.is_file() and (sim_trash / parquet.name).is_file()
          and len(fixed["restored"]) == 1, fixed["detail"])
    check("M5 dataset is complete and aligned again",
          dm.summarize(rep_root)["complete"] is True
          and all(e["aligned"] for e in dm.list_episodes(rep_root)["episodes"]))

    # ---------- N. close a numbering hole from a half-finished delete -------
    hole_root = data / "ds-number-hole"
    record(hole_root, episodes=3, frames=4)
    info_hole = dm.read_info(hole_root)
    for old, new in (
        (hole_root / "data/chunk-000/episode_000002.parquet",
         hole_root / "data/chunk-000/episode_000003.parquet"),
        (hole_root / "videos/chunk-000/observation.images.cam_front/episode_000002.mp4",
         hole_root / "videos/chunk-000/observation.images.cam_front/episode_000003.mp4"),
    ):
        shutil.move(str(old), str(new))
    for rel in (dm.EPISODES_PATH, dm.EPISODES_STATS_PATH):
        p = hole_root / rel
        rows = dm._read_jsonl(p)
        for r in rows:
            if int(r.get("episode_index") or -1) == 2:
                r["episode_index"] = 3
        dm._write_jsonl(p, rows)
    check("N1 numbering hole is detected",
          dm.compact_episode_numbering(hole_root, dry_run=True).get("changed") is True)
    plan_hole = dm.compact_episode_numbering(hole_root, dry_run=True)
    check("N2 dry-run reports the renumbering without writing",
          plan_hole.get("changed") and plan_hole.get("mapping") == [(3, 2)]
          and (hole_root / "data/chunk-000/episode_000002.parquet").exists() is False)
    fixed_hole = dm.compact_episode_numbering(hole_root)
    info_hole = dm.read_info(hole_root)
    check("N3 numbering is continuous again",
          fixed_hole.get("changed")
          and [e["episode"] for e in dm.list_episodes(hole_root)["episodes"]] == [0, 1, 2]
          and info_hole["total_episodes"] == 3 and info_hole["total_frames"] == 12,
          str(info_hole.get("total_episodes")))
    import pandas as pd
    df_hole = pd.read_parquet(
        hole_root / "data/chunk-000/episode_000002.parquet")
    check("N4 compacted parquet has continuous global indices",
          set(df_hole["episode_index"].unique()) == {2}
          and df_hole["index"].tolist() == list(range(8, 12)),
          str(df_hole["index"].tolist()[:3]))
    check("N5 official loader sees a complete dataset",
          dm.summarize(hole_root)["complete"] is True
          and all(e["aligned"] for e in dm.list_episodes(hole_root)["episodes"]))

    # ---------- O. trash must live OUTSIDE the dataset root ----------------
    # LeRobot save_episode() asserts that root.rglob("*.parquet") equals the
    # episode count; an internal _trash made every subsequent save fail.
    trash_root = data / "ds-trash-outside"
    record(trash_root, episodes=2, frames=3)
    legacy = trash_root / "_trash" / "old-failed-delete"
    legacy.mkdir(parents=True)
    shutil.copy2(trash_root / "data/chunk-000/episode_000000.parquet",
                 legacy / "old.parquet")
    moved_out = dm.migrate_legacy_trash(trash_root)
    check("O1 legacy in-dataset trash is moved outside",
          moved_out == 1 and not (trash_root / "_trash").exists()
          and dm.dataset_trash_dir(trash_root).is_dir())
    check("O2 root file counts match what LeRobot asserts",
          len(list(trash_root.rglob("*.parquet"))) == 2
          and len(list(trash_root.rglob("*.mp4"))) == 2)
    res_trash = dm.delete_episode(trash_root, 0, confirm=True)
    check("O3 deletion keeps trash outside and counts consistent",
          Path(res_trash["trash"]).is_relative_to(dm.dataset_trash_dir(trash_root))
          and len(list(trash_root.rglob("*.parquet"))) == 1
          and len(list(trash_root.rglob("*.mp4"))) == 1,
          str(res_trash["trash"]))

    print("\n" + "=" * 56)
    print(f"RESULT: {len(PASS)} passed, {len(FAIL)} failed")
    if FAIL:
        print("FAILED TESTS:")
        for f in FAIL:
            print("  -", f)
    else:
        print("ALL DATASET MANAGER TESTS PASSED")

    try:
        shutil.rmtree(TMP)
    except Exception:
        pass
    return 1 if FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())
