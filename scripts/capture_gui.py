"""Browser GUI for ACT data collection + replay.

Runs its own local HTTP server with:
  - a control page (live camera preview, teleop state, record/discard/save buttons)
  - a JSON status endpoint polled by the page
  - command endpoints that drive the recorder (start / save / discard / quit)

It REUSES the existing recorder core (Recorder, LeRobotSink, session discovery)
and the teleop status WebSocket — it does not reimplement data writing.

Why not LeLab: LeLab pins lerobot v0.7.0 (v3 datasets) and SO-101 leader arm;
this project uses a PICO4 teleoperator + phone MJPEG + a v2.1 (lerobot 0.3.3)
training environment. A thin purpose-built GUI is the correct fit.

Usage (run it with the Python that has LeRobot installed):
  python -m scripts.capture_gui --port 8765
Then open http://localhost:8765/ in a browser.

Nothing about a specific machine is required: cameras are added in the GUI
(auto-detected USB cameras or a network stream URL), the dataset defaults to
<project>/data/dataset, and the replay binary/port are discovered at runtime.
See docs/采集GUI.md for overrides and supported platforms.
"""
import argparse
import asyncio
import json
import os
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

# Silence FFmpeg's "[tcp] Connection failed" spam when the phone stream is
# offline. Must be set BEFORE cv2 is imported.
os.environ.setdefault("OPENCV_FFMPEG_LOGLEVEL", "-8")

import cv2
import numpy as np

try:
    from scripts import session_discovery
    from scripts import dataset_browser
    from scripts import dataset_manager
    from scripts import camera_sources
    from scripts import runtime_env
    from scripts.recorder import Recorder, LeRobotSink, JsonlSink, OBS_SIZE, prepare_frame
except ImportError:
    import session_discovery
    import dataset_browser
    import dataset_manager
    import camera_sources
    import runtime_env
    from recorder import Recorder, LeRobotSink, JsonlSink, OBS_SIZE, prepare_frame

ROOT = Path(__file__).resolve().parents[1]
GUI_HTML = Path(__file__).parent / "capture_gui.html"


class PreviewSlot:
    """Per-camera preview state: one frame buffer + a new-frame condition.

    Field names intentionally mirror AppState's legacy single-stream fields
    (preview_cond / preview_seq / preview_jpeg) so the HTTP handlers and
    set_preview() work identically for the legacy "self" slot and for any
    per-camera slot — no special-casing, no divergent code paths.
    """
    def __init__(self):
        self.preview_cond = threading.Condition()
        self.preview_seq = 0
        self.preview_jpeg = None
        self.thread = None
        self.stop = threading.Event()
        self.health = "starting"       # starting / live / retrying / offline


class AppState:
    """Thread-safe bridge between the recorder threads and the HTTP handlers."""
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self._dataset_lock = threading.Lock()

        # --- dataset management -------------------------------------------
        # Resolution order: explicit --dataset-root > last used (registry) >
        # <data>/dataset. A fresh clone has no registry, so no machine-specific
        # folder is assumed; an existing setup reopens where it left off.
        raw_root = getattr(args, "dataset_root", None)
        explicit_root = None
        if raw_root:
            p = Path(raw_root).expanduser()
            explicit_root = p if p.is_absolute() else dataset_manager.ROOT / p
        self.registry = dataset_manager.DatasetRegistry(
            getattr(args, "registry", None) or runtime_env.config_file("datasets.json"),
            default_parent=(explicit_root.parent if explicit_root
                            else runtime_env.data_dir()))
        root = explicit_root
        if root is None and self.registry.current:
            last = Path(self.registry.current).expanduser()
            if not last.is_absolute():
                last = dataset_manager.ROOT / last
            if last.is_dir():
                root = last
        if root is None:
            root = runtime_env.default_dataset_root()
        self.current_root = root
        if getattr(args, "repo_id", None) is None:
            args.repo_id = runtime_env.default_repo_id(root.name)
        self.manager = dataset_manager.DatasetManager(self.registry)

        # --- camera sources ------------------------------------------------
        # Registry persists user-added cameras across restarts (one GUI for
        # many users/machines). Legacy --camera-url seeds the first source.
        self.cameras = camera_sources.CameraRegistry(
            getattr(args, "camera_registry", None) or runtime_env.config_file("cameras.json"))
        try:
            self.cameras.ensure_default(getattr(args, "camera_url", None))
        except camera_sources.CameraError as exc:
            # A malformed legacy --camera-url must not block startup: sources can
            # be added in the UI, so warn once and start with an empty registry.
            print(f"[gui] ignoring --camera-url: {exc}", flush=True)
        self.preview_slots = {}          # cam id -> PreviewSlot (lazy)
        self._preview_lock = threading.Lock()
        self.discovered = []             # last local-camera scan result

        # Authoritative LeRobot codebase version of the running interpreter.
        # Starts at the project's pinned v2.1; the background warm-up replaces
        # it with the imported CODEBASE_VERSION. Never infer it from the
        # currently selected DATASET — that made a v3 folder look like a v3
        # environment and hid real version mismatches.
        self.runtime_version = "v2.1"
        # --- teleop link ---------------------------------------------------
        # The teleop service is often started from a DIFFERENT checkout than
        # this GUI, so its session file is elsewhere. We remember the last URL
        # that worked (or one the user pasted) and otherwise discover the live
        # service by port + /health.
        self._teleop_cfg = runtime_env.config_file("teleop.json")
        self.teleop = {"url": self._load_manual_url(), "source": None,
                       "hint": "正在连接遥操作服务…", "port": None,
                       "backend": "-", "connected": False}
        self.status = {
            "backend": "-", "teleop_state": "OFFLINE", "hz": 0,
            "q_deg": [0]*5, "gripper": 0.0,
            "recording": False, "episode": 0, "episode_frames": 0,
            "total_frames": 0, "matched": 0, "dropped": 0,
            "dataset": str(root), "dataset_name": root.name,
            "dataset_path": str(root), "dataset_episodes": 0,
            "dataset_frames": 0, "dataset_status": "new",
            "dataset_version": "-", "version": "-",
            "message": "starting",
            "skipped_state": 0, "episode_skipped": 0, "episode_dropped": 0,
            "stream_age": None, "capture_camera_ok": True,
            "capture_camera_detail": "-",
            "auto_discard_mismatch": not bool(getattr(args, "keep_mismatched", False)),
            "video_offset_ms": int(getattr(args, "video_offset_ms", 0) or 0),
            "teleop_hint": self.teleop["hint"], "teleop_port": None,
            "teleop_backend": "-", "teleop_source": None,
        }
        self.preview_jpeg = None
        # One lock doubles as the "new frame" condition for the MJPEG stream:
        # set_preview() bumps preview_seq and notifies, so a streaming client
        # wakes exactly once per produced frame (no busy-wait, no dup frames).
        self.preview_cond = threading.Condition()
        self.preview_seq = 0
        self.recorder = None
        self.sink = None
        self._url = None
        self.stop = threading.Event()
        self._last_status_t = 0
        self.browser = None          # cached EpisodeBrowser for replay/browse
        self.browser_path = None
        self.browser_sig = None
        self.replay = {"running": False, "dataset": "", "episode": 0,
                       "frame": 0, "total": 0, "message": ""}
        self.replay_proc = None     # tracked so a GUI exit can't strand motors
        self._teleop_stop = None
        self._teleop_thread = None
        self._teleop_started = False
        self._folder_picker = None       # NativeFolderPicker, created on first use
        self._refresh_dataset_status()

    # ---------------------------------------------------------- teleop
    def _subscriber_alive(self):
        t = getattr(self, "_teleop_thread", None)
        return bool(t is not None and t.is_alive())

    def _load_manual_url(self):
        try:
            data = json.loads(self._teleop_cfg.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return None
        return (data.get("url") or "").strip() or None

    def save_manual_url(self, url):
        """Persist a pasted desktop/ws link so a restart reconnects directly."""
        url = (url or "").strip()
        self.teleop["url"] = url or None
        try:
            self._teleop_cfg.parent.mkdir(parents=True, exist_ok=True)
            self._teleop_cfg.write_text(
                json.dumps({"url": url}, ensure_ascii=False, indent=2),
                encoding="utf-8")
        except OSError:
            pass

    def set_teleop_hint(self, hint, port=None, backend=None):
        """Record why the UI is (or isn't) connected — shown next to the state."""
        self.teleop["hint"] = hint or ""
        if port is not None:
            self.teleop["port"] = port
        if backend:
            self.teleop["backend"] = backend
        self.status["teleop_hint"] = self.teleop["hint"]
        self.status["teleop_port"] = self.teleop["port"]
        self.status["teleop_backend"] = self.teleop["backend"]
        self.status["teleop_source"] = self.teleop.get("source")

    def connect_once(self):
        """Attach to the teleop status stream, discovering the live service.

        Discovery is checkout-independent. The service writes its session file
        under ITS OWN project root, which is often a different folder from this
        GUI — searching only next to the GUI reported OFFLINE forever. So we
        look at the session files we know, then at local LISTENING ports
        (/health) and the working directory of the service process.

        No health gate on the auto path: a service that just started may not
        answer instantly, and the user decides whether the arm is operable.
        """
        if self.args.synthetic:
            self._url = None
            run_teleop_subscription(self, None)
            self.status["message"] = "synthetic test mode"
            return True

        url, src = None, None
        manual = self.teleop.get("url")
        if manual:
            # A remembered/pasted link is tried first, but only while it works;
            # a stale token must never block the automatic discovery below.
            url, src = session_discovery.discover(
                real_only=False, check_alive=True, manual_url=manual)
            if url:
                src = "手动链接" if not src else src
        if not url:
            url, src = session_discovery.discover(
                real_only=not self.args.allow_any_state, check_alive=False)
        if not url and not self.args.allow_any_state:
            url, src = session_discovery.discover(
                real_only=False, check_alive=False)
        if not url:
            try:
                info = session_discovery.explain()
            except Exception:                            # noqa: BLE001
                info = {"reason": "未找到遥操作服务"}
            self.set_teleop_hint(info.get("reason") or "未找到遥操作服务",
                                 info.get("port"), info.get("backend"))
            self.status["message"] = "waiting for teleop service"
            return False

        self._url = url
        self.teleop["source"] = src
        try:
            port = urlparse(url).port
        except ValueError:
            port = None
        self.set_teleop_hint(f"已连接 {src or ''}".strip(), port)
        run_teleop_subscription(self, url)
        # Remember the link that worked, so the next start connects instantly
        # even if port discovery is slow (tokens change per service run, so a
        # stale one is simply re-discovered above).
        if url != manual:
            self.save_manual_url(url)
        # A background reconnect must not erase the operator's last save /
        # discard result from the message line.
        if self.status.get("message") in (
                "starting", "waiting for teleop service", "teleop connected"):
            self.status["message"] = "teleop connected"
        return True

    # ---------------------------------------------------------- datasets
    def _refresh_dataset_status(self):
        """Refresh the read-only dataset summary shown in the UI (never hot-path)."""
        root = self.current_root
        summary = dataset_manager.summarize(root) or {}
        entry = self.manager.get(root) or {}
        self.status.update({
            "dataset": str(root),
            "dataset_name": entry.get("name") or root.name,
            "dataset_path": str(root),
            "dataset_episodes": summary.get("episodes", 0),
            "dataset_frames": summary.get("frames", 0),
            "dataset_version": summary.get("version", "-"),
            "dataset_size_mb": summary.get("size_mb", 0),
            "dataset_status": (entry.get("status")
                               or ("new" if not summary else
                                   ("ok" if summary.get("complete") else "empty"))),
        })

    def datasets_payload(self):
        """Everything the dataset tab needs, in one round-trip.

        Each item carries two independent verdicts, because the two jobs differ:
          playable   — browse/replay right now (files present, index non-empty,
                       layout complete, version matches this environment)
          recordable — can be a recording target (exists, valid, version matches)
                       An empty-but-valid dataset IS recordable, which is how you
                       start a new collection run.
        """
        items = self.manager.list()
        cur = dataset_manager.path_key(self.current_root)
        env_version = env_dataset_version(self)
        for it in items:
            it["current"] = dataset_manager.path_key(it["root"]) == cur
            it["playable"] = dataset_manager.playable(it, env_version)
            it["playable_reason"] = dataset_manager.playable_reason(it, env_version)
            it["format"] = it.get("format") or it.get("version")
            # "设为当前" is for browsing/replay AND recording: a version that
            # this Python cannot WRITE must not disable it. The write path
            # below refuses with an explicit reason instead.
            it["recordable"] = bool(it.get("exists")) and bool(it.get("valid")) \
                and str(it.get("version")) == env_version
            it["selectable"] = bool(it.get("exists")) and bool(it.get("valid"))
        current = next((it for it in items if it["current"]), None)
        return {
            "current": current,
            "items": items,
            "env_version": env_version,
            "runtime_version": self.runtime_version,
            "formats": ["v2.1", "v3.0"],
            "default_format": getattr(self.args, "dataset_format", None) or "v2.1",
            "default_parent": runtime_env.display_path(self.registry.default_parent),
            "auto_scan": False,
            "busy": bool(self.recorder and self.recorder.recording),
            "dry_run": bool(self.args.dry_run),
        }

    def create_dataset(self, name, parent=None, fps=None, task=None, repo_id=None,
                       reuse=False, set_current=True, dataset_format=None):
        if self.recorder and self.recorder.recording:
            return {"ok": False, "detail": "正在录制：先结束或丢弃当前 episode 再新建数据集"}
        try:
            with self._dataset_lock:
                entry = self.manager.create(
                    name=name, parent=parent, fps=int(fps or self.args.fps),
                    task=task or self.args.task, repo_id=repo_id, reuse=reuse,
                    set_current=False, dry_run=bool(self.args.dry_run),
                    dataset_format=(dataset_format
                                    or getattr(self.args, "dataset_format", "v2.1")))
        except dataset_manager.DatasetError as exc:
            return {"ok": False, "detail": str(exc)}
        except Exception as exc:      # defensive: never 500 the UI
            return {"ok": False, "detail": f"{type(exc).__name__}: {exc}"}
        if set_current:
            res = self.select_dataset(entry["root"])
            if not res["ok"]:
                return {"ok": False,
                        "detail": f"已创建 {entry['name']}，但切换失败：{res['detail']}",
                        "entry": entry}
            return {"ok": True, "detail": f"已创建并切换到 {entry['name']}", "entry": res.get("entry")}
        return {"ok": True, "detail": f"已创建 {entry['name']}", "entry": entry}

    def select_dataset(self, key):
        """Point the recorder at another dataset (swaps the sink, no restart)."""
        if self.recorder and self.recorder.recording:
            return {"ok": False, "detail": "正在录制：先按 e 保存或 r 丢弃，再切换数据集"}
        try:
            with self._dataset_lock:
                entry = self.manager.select(key)
        except dataset_manager.DatasetError as exc:
            return {"ok": False, "detail": str(exc)}
        new_root = Path(entry["root"])
        if dataset_manager.path_key(new_root) == dataset_manager.path_key(self.current_root):
            self.current_root = new_root
            self._refresh_dataset_status()
            return {"ok": True, "detail": f"当前数据集已是 {entry['name']}", "entry": entry}

        if self.recorder is None:
            # Nothing opened yet: just remember the target, it is created/resumed
            # lazily on the first 'start'.
            self.current_root = new_root
            self.args.dataset_root = str(new_root)
            self._refresh_dataset_status()
            return {"ok": True,
                    "detail": f"已设为当前数据集 {entry['name']}（首次开始采集时打开）",
                    "entry": entry}

        # A recorder is already open. Do NOT build the new sink here: that
        # imports lerobot (+torch) and opens the dataset, which froze the click
        # for ~10 s on a cold start. Tear the old one down instead — instant —
        # and let the next 开始采集 re-open lazily against the new root.
        with self._dataset_lock:
            old_recorder = self.recorder
            self.recorder = None
            self.sink = None
            self.current_root = new_root
            self.args.dataset_root = str(new_root)
            self._sync_status()
        if old_recorder is not None:
            try:
                old_recorder.close()     # stops the frame thread, closes the sink
            except Exception:
                pass
        self._refresh_dataset_status()
        eps = self.status.get("dataset_episodes", 0)
        return {"ok": True,
                "detail": f"已切换到 {entry['name']}（磁盘上 {eps} 条，"
                          "下次开始采集时打开）",
                "entry": self.manager.get(new_root)}

    def import_dataset(self, path):
        try:
            with self._dataset_lock:
                entry = self.manager.import_path(path)
        except dataset_manager.DatasetError as exc:
            return {"ok": False, "detail": str(exc)}
        note = ""
        if entry.get("schema_problems"):
            note = "；注意 schema 不兼容：" + "，".join(entry["schema_problems"])
        return {"ok": True, "detail": f"已加入 {entry['name']}{note}", "entry": entry}

    def archive_dataset(self, key):
        if self.recorder and self.recorder.recording:
            return {"ok": False, "detail": "正在录制：先结束或丢弃当前 episode 再归档数据集"}
        with self._dataset_lock:
            entry = self.manager.get(key)
            # Compare against current_root directly, NOT against self.sink: the
            # sink is created lazily (and dropped when switching datasets), so a
            # sink-based guard lets you archive the dataset you are about to
            # write into.
            if (entry and dataset_manager.path_key(entry["root"]) ==
                    dataset_manager.path_key(self.current_root)):
                return {"ok": False,
                        "detail": "不能归档当前数据集，请先切换到别的数据集再归档"}
            try:
                return {**self.manager.archive(key)}
            except dataset_manager.DatasetError as exc:
                return {"ok": False, "detail": str(exc)}

    # ---------------------------------------------------------- recorder
    def _make_sink(self, root, mode="auto"):
        """Build a sink for `root`: JSONL in dry-run, else LeRobot create/resume."""
        if self.args.dry_run:
            p = Path(self.args.dry_run)
            if not p.is_absolute():
                p = dataset_manager.ROOT / p
            # Keep dry-run usable with dataset switching: one JSONL per dataset.
            return JsonlSink(p.parent / p.stem / f"{Path(root).name}.jsonl")
        # Authoritative check right where the dataset is opened. A v3 folder
        # can be selected for browsing/replay, but writing it from a v2.1
        # interpreter would produce an unusable mixture — refuse clearly.
        try:
            self.runtime_version = dataset_manager.runtime_format()
        except Exception:                                # noqa: BLE001
            pass
        fmt = dataset_manager.dataset_format(root)
        if fmt != self.runtime_version:
            raise ValueError(
                f"数据集是 {fmt}，当前采集环境是 LeRobot {self.runtime_version}，"
                "不能混写。请用匹配的环境启动 GUI，或新建对应格式的数据集。")
        # Legacy metadata used bare action names; normalize once so every
        # episode written from now on is replayable by the OFFICIAL tool.
        # The change is metadata-only and backed up next to info.json.
        if dataset_manager.needs_name_fix(root):
            fixed = dataset_manager.normalize_action_names(root)
            print(f"[rec] normalized action names for official replay; "
                  f"backup: {fixed['backup']}", flush=True)
            self.status["message"] = "已把 action 名称规范化为官方 *.pos（原 info.json 已备份）"
        ns = argparse.Namespace(**vars(self.args))
        ns.dataset_root = str(root)
        ns.sink_mode = mode
        entry = self.manager.get(root) or {}
        ns.repo_id = entry.get("repo_id") or self.args.repo_id
        return LeRobotSink(ns, mode=mode)

    def _recorder_args(self):
        """Args copy whose camera points at the selected capture source.

        The ACT schema keeps ONE image key (cam_front); choosing a capture
        source only decides which physical camera fills it. Synthetic/dry-run
        keep their original args untouched (no camera involved).
        """
        ns = argparse.Namespace(**vars(self.args))
        if self.args.synthetic or self.args.dry_run:
            return ns
        cap = self.cameras.capture_source()
        if not cap:
            return ns
        addr = camera_sources.source_address(cap)
        if cap.get("kind") == "local":
            ns.camera_url = None
            ns.camera_index = int(addr) if str(addr).isdigit() else None
            if ns.camera_index is None:       # /dev/videoN path
                ns.camera_url = str(addr)
        else:
            ns.camera_url = str(addr)
            ns.camera_index = None
        return ns

    def _ensure_recorder(self):
        """Lazily create sink+recorder on first use. Returns (recorder_or_None, error)."""
        if self.recorder is not None:
            return self.recorder, None
        try:
            self.sink = self._make_sink(self.current_root)
            self.recorder = Recorder(self._recorder_args(), self.sink)
            self._refresh_dataset_status()
            return self.recorder, None
        except Exception as exc:
            self.sink = None
            return None, f"{type(exc).__name__}: {exc}"

    def init_recorder(self):
        """Attach the teleop data stream once; never create the sink here."""
        return self.connect_once()

    def on_status(self, msg):
        st = self.status
        st["teleop_state"] = msg.get("state", "-")
        q = msg.get("q_deg")
        if q and len(q) >= 5:
            st["q_deg"] = [round(float(x), 2) for x in q[:5]]
        g = msg.get("gripper")
        if g is not None:
            st["gripper"] = round(float(g), 3)
        st["backend"] = msg.get("backend", st["backend"])
        # Data is flowing: the "why is it offline" hint is stale now.
        if self.teleop.get("hint") or self.teleop.get("backend") != st["backend"]:
            self.teleop["backend"] = st["backend"]
            self.set_teleop_hint("", self.teleop.get("port"), st["backend"])
        # Mirror counters WITHOUT taking episode_lock. That lock is held for
        # seconds while a video is encoded / an episode is reindexed; making
        # the status reader wait for it used to freeze this WebSocket consumer
        # and fire a false "数据流中断" even though teleop kept driving.
        if self.recorder:
            self._sync_status()
    def _sync_status(self):
        """Mirror recorder counters into status immediately (call under episode_lock)."""
        r = self.recorder
        st = self.status
        if r is None:                    # nothing open yet, or just torn down
            st.update({"recording": False, "episode": 0, "episode_frames": 0,
                       "total_frames": 0, "matched": 0, "dropped": 0,
                       "skipped_state": 0, "stream_age": None,
                       "capture_camera_ok": True,
                       "capture_camera_detail": "-"})
            return
        st["recording"] = r.recording
        st["episode"] = r.episode_count + (1 if r.recording else 0)
        st["episode_frames"] = r.episode_frames
        st["total_frames"] = r.frame_count
        st["matched"] = r.matched
        st["dropped"] = r.dropped
        # Live "is the take healthy" signals: how many status messages were
        # skipped because teleop wasn't FOLLOWING, and how stale the stream is.
        st["skipped_state"] = r.skipped_state
        st["episode_skipped"] = r.episode_skipped
        st["episode_dropped"] = r.episode_dropped
        st["stream_age"] = (None if r.stream_age() is None
                            else round(r.stream_age(), 1))
        camera = getattr(r, "camera", None)
        st["capture_camera_ok"] = bool(camera and camera.healthy())
        st["capture_camera_detail"] = camera.status() if camera else "-"

    def _resync_recorder_after_dataset_change(self):
        """Reload the sink after files were deleted/renumbered on disk.

        Without this, LeRobot's in-memory meta still points at the old episode
        count: the next save writes at a stale index (creating a hole) and the
        UI's "当前 episode" stays frozen at the old number.
        """
        r = self.recorder
        if r is None or r.sink is None \
                or not hasattr(r.sink, "resync_after_delete"):
            return False
        try:
            with r.episode_lock:
                r.sink.resync_after_delete()
                r.episode_count = int(
                    getattr(r.sink, "total_episodes", 0) or 0)
                r.frame_count = int(
                    getattr(r.sink, "total_frames", 0) or 0)
                self._sync_status()
            return True
        except Exception:                              # noqa: BLE001
            return False

    def command(self, cmd):
        if not self.recorder:
            if cmd == "start":
                r, err = self._ensure_recorder()
                if err:
                    return f"采集器初始化失败：{err}"
                start_preview(self)
                # If the stream died (service restarted), re-attach silently.
                if not self._subscriber_alive() and not self.args.synthetic:
                    self.connect_once()
            elif cmd == "quit":
                # Quit must always work, even after switching capture source
                # tore down the recorder (it is recreated lazily on start).
                self.stop.set()
                self.status["message"] = "quitting"
                return "quit"
            else:
                return "采集器尚未初始化（先点开始采集）"
        r = self.recorder
        # Episode transitions are delegated to Recorder methods so the lock
        # discipline and counter bookkeeping live in exactly one place. The
        # methods return a status string; command() only mirrors it into the
        # UI status dict and triggers the dataset-tab refresh.
        result = None
        if cmd == "start":
            camera = getattr(r, "camera", None)
            if camera is not None and not camera.healthy():
                return ("采集相机不可达：" + camera.status() +
                        "。先到「摄像头」页修正地址/网络，否则会录到大量缺帧")
            result = r.start_episode()
            if result == "started":
                self.status["message"] = "RECORDING"
        elif cmd == "save":
            result = r.save_episode()
            if result != "not recording":
                self.status["message"] = result
        elif cmd == "discard":
            result = r.discard_episode()
            if result == "discarded":
                self.status["message"] = "episode discarded"
        elif cmd == "quit":
            if r.recording:
                result = "still recording; save or discard first"
            else:
                self.stop.set()
                self.status["message"] = "quitting"
                result = "quit"
        else:
            result = "unknown command"
        # Always mirror counters synchronously so the UI never shows stale
        # counts after save/discard (no dependence on the async status loop).
        self._sync_status()
        if cmd in ("save", "discard"):
            # Dataset totals on disk changed — drop any cached summary first,
            # otherwise the record tab can keep showing the pre-save counts.
            if self.current_root is not None:
                dataset_manager.invalidate_summary(self.current_root)
            self._refresh_dataset_status()
        return result

    # ---------------------------------------------------------- cameras
    def preview_slot(self, cam_id=None):
        """Get/create the preview slot for a camera id.

        cam_id=None maps to the legacy single-stream fields so old callers and
        tests (which call set_preview(jpeg) with no id) keep working unchanged.
        """
        if cam_id in (None, "", "default"):
            return self                      # legacy fields act as default slot
        with self._preview_lock:
            slot = self.preview_slots.get(str(cam_id))
            if slot is None:
                slot = PreviewSlot()
                self.preview_slots[str(cam_id)] = slot
            return slot

    def set_preview(self, jpeg, cam_id=None, health=None):
        slot = self.preview_slot(cam_id)
        with slot.preview_cond:
            slot.preview_jpeg = jpeg
            slot.preview_seq += 1
            if health:
                slot.health = health
            elif slot is not self:
                slot.health = "live"
            slot.preview_cond.notify_all()

    def cameras_payload(self):
        """Everything the camera tab needs, in one round-trip."""
        cap = self.cameras.capture_source()
        cap_id = str(cap["id"]) if cap else None
        items = []
        for s in self.cameras.sources:
            sid = str(s["id"])
            slot = self.preview_slots.get(sid)
            items.append(dict(s, is_capture=(sid == cap_id),
                              health=(slot.health if slot else "idle"),
                              has_frame=bool(slot and slot.preview_jpeg)))
        return {"capture_id": cap_id, "sources": items,
                "discovered": self.discovered}

    def add_camera(self, kind, address, name=None, enable=True):
        try:
            src = self.cameras.add(kind, address, name=name, enabled=enable)
        except camera_sources.CameraError as exc:
            return {"ok": False, "detail": str(exc)}
        self._sync_preview_threads()
        return {"ok": True, "detail": f"已添加相机 {src['name']}", "source": src}

    def remove_camera(self, cam_id):
        try:
            self.cameras.remove(cam_id)
        except camera_sources.CameraError as exc:
            return {"ok": False, "detail": str(exc)}
        slot = self.preview_slots.pop(str(cam_id), None)
        if slot:
            slot.stop.set()
        self._sync_preview_threads()
        return {"ok": True, "detail": f"已移除相机 {cam_id}"}

    def select_capture(self, cam_id):
        try:
            cap = self.cameras.set_capture(cam_id)
        except camera_sources.CameraError as exc:
            return {"ok": False, "detail": str(exc)}
        # A recorder may already exist with the old source: rebuild it so the
        # next episode writes frames from the newly selected camera.
        if self.recorder is not None:
            old = self.recorder
            if old.recording:
                return {"ok": False,
                        "detail": "录制中不能切换采集相机，请先保存或丢弃"}
            self.recorder = None
            self.sink = None
            try:
                old.close()
            except Exception:
                pass
        return {"ok": True,
                "detail": f"采集源已切换为 {cap['name']}（下次开始时生效）"}

    def set_camera_enabled(self, cam_id, enabled):
        try:
            self.cameras.set_enabled(cam_id, enabled)
        except camera_sources.CameraError as exc:
            return {"ok": False, "detail": str(exc)}
        self._sync_preview_threads()
        return {"ok": True, "detail": "已更新相机启用状态"}

    def rename_camera(self, cam_id, name):
        try:
            self.cameras.rename(cam_id, name)
        except camera_sources.CameraError as exc:
            return {"ok": False, "detail": str(exc)}
        return {"ok": True, "detail": f"已重命名为 {name}"}

    def discover_cameras(self):
        """Scan local USB cameras (blocking, but bounded; called from a thread)."""
        self.discovered = camera_sources.discover_local_cameras()
        return self.discovered

    def probe_camera(self, cam_id):
        src = self.cameras.get(cam_id)
        if not src:
            return {"ok": False, "detail": "没有这个相机源"}
        ok, detail = camera_sources.probe_source(src)
        return {"ok": ok, "detail": detail}

    def _sync_preview_threads(self):
        """Start/stop one preview thread per enabled camera source."""
        if self.args.synthetic:
            return                          # synthetic uses the single loop
        wanted = {}
        for src in self.cameras.sources:
            if src.get("enabled"):
                wanted[str(src["id"])] = src
        for cid in list(self.preview_slots):
            if cid not in wanted:
                slot = self.preview_slots.pop(cid)
                slot.stop.set()
        for cid, src in wanted.items():
            slot = self.preview_slots.setdefault(cid, PreviewSlot())
            if slot.thread and slot.thread.is_alive():
                continue
            slot.stop = threading.Event()
            t = threading.Thread(target=preview_loop,
                                 args=(self, src, slot.stop),
                                 daemon=True, name=f"preview-{cid}")
            slot.thread = t
            slot.health = "starting"
            t.start()


# Cap the preview loop at this rate when a stream returns cached frames
# instantly (backlog draining). A normally-behaving network stream blocks in
# read() until the next frame arrives, so it is unaffected by this ceiling.
MIN_PREVIEW_INTERVAL = 1.0 / 60.0


def _open_camera(url, kind="network"):
    """Open a camera source with a 1-frame buffer for the lowest lag.

    On Windows the DirectShow backend avoids the MSMF stalls that plague local
    USB webcams. Network streams go through FFmpeg with the 1-frame buffer so
    read() hands back the newest frame instead of the oldest buffered one.
    """
    if kind == "local" and os.name == "nt" and hasattr(cv2, "CAP_DSHOW"):
        cap = cv2.VideoCapture(url, cv2.CAP_DSHOW)
    else:
        cap = cv2.VideoCapture(url)
    try:
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    except Exception:                                    # noqa: BLE001
        pass                       # older backends ignore it; harmless
    # Cap FFmpeg's read timeout so a dead network stream doesn't block read()
    # for 30+ seconds on every reconnect attempt (the source of the repeated
    # "[tcp] Stream timeout triggered after 30003 ms" spam). Microseconds.
    if kind == "network":
        for prop in ("CAP_PROP_FFMPEG_RW_TIMEOUT", "CAP_PROP_FFMPEG_FLAGS"):
            p = getattr(cv2, prop, None)
            if p is not None:
                try:
                    cap.set(p, 5_000_000)   # 5s
                except Exception:           # noqa: BLE001
                    pass
    return cap


def preview_loop(state, source, stop):
    """Read one camera source and publish frames into its preview slot.

    ``source`` is a dict {id, kind, address, name} (see camera_sources). The
    synthetic mode (no camera) still drives the legacy default slot so the
    existing self-tests are unchanged.
    """
    cam_id = str(source.get("id", "default"))
    synthetic = bool(state.args.synthetic)
    address = camera_sources.source_address(source)
    kind = source.get("kind", "network")
    label = source.get("name", cam_id)
    slot = state.preview_slot(cam_id)
    state.status["message"] = f"preview {label}"

    cap = None if synthetic else _open_camera(address, kind)
    tick = 0
    failures = 0
    warned = False
    # Reconnect backoff: a camera that is unplugged/offline must not be
    # re-opened once a second forever (each attempt also makes OpenCV/FFmpeg
    # print a "[tcp] Connection failed" line, which used to flood the console).
    backoff = 1.0
    try:
        while not stop.is_set() and not state.stop.is_set():
            t_frame = time.monotonic()
            if synthetic:
                tick += 1
                bgr = np.full((OBS_SIZE, OBS_SIZE, 3), 128, np.uint8)
                cv2.circle(bgr, (100 + (tick*3) % 280, 240), 30, (200,100,50), -1)
                rgb = bgr
            else:
                ok, bgr = cap.read() if cap else (False, None)
                if not ok:
                    failures += 1
                    if not warned:
                        warned = True
                        print(f"[gui] camera {label} not reachable ({address}); "
                              "check the source address / connection, then use "
                              "the Camera tab to fix or remove it.", flush=True)
                        state.set_preview(None, cam_id, health="retrying")
                    if failures >= 20:            # ~1s of failures -> reopen
                        if cap is not None:
                            try:
                                cap.release()
                            except Exception:
                                pass
                            cap = None
                        time.sleep(backoff)
                        backoff = min(backoff * 2, 8.0)
                        cap = _open_camera(address, kind)
                        failures = 0
                    else:
                        time.sleep(0.05)
                    continue
                failures = 0
                backoff = 1.0                 # recovered: reset the backoff
                rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            cropped = prepare_frame(rgb, "workspace")
            out = cv2.cvtColor(cropped, cv2.COLOR_RGB2BGR)
            ok, enc = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if ok:
                state.set_preview(enc.tobytes(), cam_id)
            # Real mode: NO fixed 50ms sleep. read() blocks until the next
            # network frame, so consumption tracks the stream and never lags.
            # Only a cached-frame flood is throttled (60fps ceiling), to avoid
            # burning CPU while draining a backlog. Synthetic is capped ~30fps.
            if synthetic:
                time.sleep(0.033)
            else:
                dt = time.monotonic() - t_frame
                if dt < MIN_PREVIEW_INTERVAL:
                    time.sleep(MIN_PREVIEW_INTERVAL - dt)
    finally:
        if cap:
            cap.release()
        state.set_preview(None, cam_id, health="offline")


def legacy_preview_loop(state, camera_url, stop):
    """Adapter for the old single-camera signature (synthetic self-tests)."""
    preview_loop(state, {"id": "default", "kind": "network",
                         "address": camera_url, "name": "default"}, stop)


async def teleop_loop(state, url, stop):
    import websockets
    try:
        async with websockets.connect(url, max_size=1 << 20, open_timeout=5) as ws:
            await asyncio.wait_for(ws.recv(), 5)  # hello
            while not stop.is_set() and not state.stop.is_set():
                try:
                    raw = await asyncio.wait_for(ws.recv(), 0.5)
                except asyncio.TimeoutError:
                    continue
                msg = json.loads(raw)
                if msg.get("type") == "status":
                    # Mark the stream alive the instant a message is RECEIVED,
                    # before any UI work or recording lock. Motor control lives
                    # entirely in the teleop service (serial), so a busy GUI
                    # must not be reported as a broken teleop data stream.
                    r = state.recorder
                    if r is not None:
                        r.last_status_t = time.time()
                    state.on_status(msg)
                    if r is not None:
                        r.on_status(msg, time.time())
    except Exception:
        # Silent: the watchdog re-subscribes when the service comes back.
        pass


def synthetic_status_loop(state, stop):
    """Feed fake teleop status in synthetic mode so the UI is exercisable."""
    tick = 0
    while not stop.is_set() and not state.stop.is_set():
        tick += 1
        msg = {
            "type": "status", "backend": "synthetic", "state": "FOLLOWING",
            "q_deg": [10 + 2*np.sin(tick/5), 20, 30, 90, 5], "gripper": 0.5,
            "command": [0.1, 0.2, 0.3, 1.5, 0.1, 0.5],
        }
        state.on_status(msg)
        if state.recorder:
            state.recorder.on_status(msg, time.time())
        time.sleep(0.1)


def start_preview(state):
    """Start preview threads: one per enabled camera source.

    Synthetic mode keeps the single legacy loop. Real mode reconciles a thread
    per source in the registry; adding/removing cameras calls the same routine.
    """
    if getattr(state, "_preview_started", False):
        return
    if state.args.synthetic:
        t = threading.Thread(target=legacy_preview_loop,
                             args=(state, state.args.camera_url, state.stop),
                             daemon=True, name="preview-synthetic")
        t.start()
    else:
        state._sync_preview_threads()
    state._preview_started = True


def run_teleop_subscription(state, url):
    """Run teleop subscription in a dedicated thread (restartable on reconnect).

    Each subscription gets its own stop Event; starting a new one stops the old
    thread first so reconnects never pile up duplicate status consumers.
    """
    if state._teleop_stop is not None:
        state._teleop_stop.set()
    stop = threading.Event()
    state._teleop_stop = stop

    def _run():
        asyncio.set_event_loop(asyncio.new_event_loop())
        if state.args.synthetic:
            synthetic_status_loop(state, stop)
        else:
            asyncio.get_event_loop().run_until_complete(teleop_loop(state, url, stop))
    t = threading.Thread(target=_run, daemon=True, name="teleop-sub")
    t.start()
    state._teleop_thread = t
    state._teleop_started = True


def subscription_watchdog(state, period=3.0):
    """Re-attach the teleop stream, re-discovering the live service each time.

    A service restart changes its token and port, so re-using the old URL would
    fail forever. Discovery is cheap (~10 ms: session file read + /health on the
    few local listeners), so it runs on every retry.
    """
    while not state.stop.wait(period):
        if state.args.synthetic:
            continue
        rec = state.recorder
        stale = bool(rec and rec.recording
                     and (rec.stream_age() or 0.0) > 5.0)
        if state._subscriber_alive() and not stale:
            continue
        # Either the reader thread died, or it is alive but the stream went
        # silent mid-take (service restarted / socket stalled). Re-discover
        # instead of reusing the old URL: a restart changes port and token.
        if state.connect_once():
            continue
        try:
            info = session_discovery.explain()
            state.set_teleop_hint(info.get("reason") or "未找到遥操作服务",
                                  info.get("port"), info.get("backend"))
        except Exception:                                # noqa: BLE001
            pass


def background(state, url):
    start_preview(state)
    run_teleop_subscription(state, url)


def dataset_root_for(state, name=None):
    """Resolve a dataset name / path to its folder (falls back to current)."""
    if not name:
        return state.current_root
    entry = state.manager.get(name)
    if entry:
        return Path(entry["root"])
    candidate = Path(name)
    if candidate.is_absolute():
        return candidate
    # A bare, unregistered name is NOT "the current dataset" — falling back to
    # it made a typo look like someone else's data. Try the configured dataset
    # parent first (where created datasets live), then the project root; if
    # neither has a dataset, the caller reports it as missing.
    for base in (state.registry.default_parent / candidate,
                 dataset_manager.ROOT / candidate):
        if (base / "meta/info.json").is_file():
            return base
    return dataset_manager.ROOT / candidate


def detect_robot_ports(deep=False):
    """Detect serial ports that could be an SO-101 follower arm.

    Two levels, both READ-ONLY (never moves a motor, never changes torque):
      * shallow (default): enumerate serial ports and rank by the VID/PID + chip
        signatures used by the motor driver. Instant, safe even while the
        teleop service is running (it only reads the OS device list).
      * deep=True: additionally open each candidate and probe the six servo
        registers via the project's verified motor_bus probe. This can
        conflict with a running teleop service that holds the port, so the UI
        only calls it on explicit user request.

    Returns {"ports": [...], "best": device_or_None, "message": ...}.
    """
    ports = runtime_env.serial_ports()
    if not ports:
        return {"ports": [], "best": None,
                "message": "未发现串口（或未安装 pyserial）"}
    for p in ports:
        vid = int(p.get("vid") or 0)
        pid = int(p.get("pid") or 0)
        p["vid_pid"] = f"{vid:04X}:{pid:04X}" if vid or pid else ""
        p["candidate"] = runtime_env._port_score(p) > 0
    candidates = [p["device"] for p in ports if p["candidate"]]
    best = candidates[0] if len(candidates) == 1 else None

    if not candidates:
        return {"ports": ports, "best": None,
                "message": "未发现可用串口控制板（CH340/CH343/FTDI 等）；检查 USB 线"}
    if len(candidates) > 1 and not deep:
        return {"ports": ports, "best": None,
                "message": f"发现 {len(candidates)} 个候选串口（{', '.join(candidates)}）；"
                           "点「深度识别」确认哪一个是机械臂"}

    if deep:
        # Reuse the project's verified read-only six-servo identification.
        try:
            from scripts import motor_bus as hw
        except ImportError:
            try:
                import motor_bus as hw
            except ImportError:
                return {"ports": ports, "best": best,
                        "message": "深度识别需要项目 scripts/motor_bus.py，"
                                   "当前环境找不到该模块；浅层识别结果见上"}
        try:
            found = hw.discover_motor_bus()
            best = str(found["port"].device)
            for p in ports:
                p["verified"] = p["device"] == best
                p["candidate"] = True
            return {"ports": ports, "best": best,
                    "message": f"已识别 SO101 六轴总线：{best}"
                               f"（供电 {found.get('supply_version', '?')}，"
                               "只读探测，未启用运动）"}
        except Exception as exc:                        # noqa: BLE001
            return {"ports": ports, "best": best,
                    "message": f"深度识别未完成：{type(exc).__name__}: {exc}；"
                               "若遥操作服务正占用串口，请先停止它再识别"}

    return {"ports": ports, "best": best,
            "message": f"发现候选串口 {best}（CH343/CH340）；点「深度识别」确认六轴电机总线"}


def replay_port(state, port=None, ports=None):
    """Resolve the serial port for replay: request > args > auto-detect > hint.

    Nothing machine-specific is hard-coded: the port is whatever the user typed
    in the replay tab, else ``--replay-port``, else the adapter we can actually
    see on this OS (CH34x/FTDI on Windows, ttyACM/ttyUSB on Linux, usbmodem on
    macOS). The platform hint is only the last resort when enumeration finds
    nothing at all.
    """
    typed = str(port or "").strip()
    if typed:
        return typed
    configured = str(getattr(state.args, "replay_port", "") or "").strip()
    if configured:
        return configured
    return runtime_env.guess_robot_port(ports) or runtime_env.platform_port_hint()


def needs_replay_compat(root):
    """True when legacy action names need normalizing before official replay.

    lerobot 0.3.3's SO101Follower only reads keys ending in ``.pos``. Early GUI
    versions wrote bare names; ``normalize_action_names`` patches the metadata
    (with a backup) so the untouched official replay can run.
    """
    return dataset_manager.needs_name_fix(root)


def build_replay_command(state, name, episode, port=None):
    """Run the official ``lerobot.replay`` when a matching interpreter exists;
    otherwise fall back to ``scripts.replay_direct`` (official SO101Follower
    driver + the project's lerobot-free parquet reader).

    The fallback exists because a v3 dataset cannot be loaded by lerobot 0.3.3
    (and vice versa): the official replay would connect the arm, move it to the
    calibration home pose, then crash inside LeRobotDataset and exit — so the
    user saw "went to default position and stopped" with no trajectory played.
    The fallback keeps the official MOTOR driver and only replaces dataset
    loading, so it is safe, but official replay is still preferred when the
    versions match.
    """
    root = dataset_root_for(state, name)
    # robot.id must match the calibration file name (so101_replay), NOT the
    # dataset repo_id — otherwise the official driver can't find calibration.
    robot_id = getattr(state.args, "replay_robot_id", None) or "so101_replay"
    robot_type = getattr(state.args, "robot_type", None) or "so101_follower"
    entry = (state.manager.get(name) or {}) if name else {}
    repo_id = entry.get("repo_id") or state.args.repo_id
    fmt = dataset_manager.dataset_format(root)
    legacy = needs_replay_compat(root)
    if legacy:
        # Metadata-only, reversible repair; keeps action keys as *.pos.
        fixed = dataset_manager.normalize_action_names(root)
        note = ("已把旧的 action 名称规范化为官方 *.pos"
                + (f"（备份 {fixed['backup']}）" if fixed.get("backup") else ""))
        replay_state = getattr(state, "replay", None)
        if isinstance(replay_state, dict):
            replay_state["message"] = note
        print(f"[replay] {note}", flush=True)
    override = runtime_env.env_text("SO101_LEROBOT_REPLAY")
    if override:
        import shlex
        prefix = shlex.split(override, posix=(os.name != "nt"))
        state.replay_cwd = None
    else:
        matched = runtime_env.lerobot_python_for_version(
            fmt, probe="import lerobot.replay")
        if matched:
            prefix = [matched, "-m", "lerobot.replay"]
            state.replay_cwd = None
        else:
            # No LeRobot that can LOAD this dataset version — use the direct
            # fallback. It only needs an interpreter with the SO101Follower
            # driver (any lerobot version), not one that can read the dataset.
            py = (runtime_env.lerobot_python(
                      "from lerobot.robots.so101_follower import SO101FollowerConfig")
                  or sys.executable)
            prefix = [py, "-m", "scripts.replay_direct"]
            state.replay_cwd = str(Path(__file__).resolve().parents[1])
            msg = (f"未安装与数据集同版本（{fmt}）的 LeRobot，已用直接回放兜底"
                   "（仍使用官方 SO101Follower 驱动）")
            rs = getattr(state, "replay", None)
            if isinstance(rs, dict):
                rs["message"] = msg
            print(f"[replay] {msg}", flush=True)
            return prefix + [
                "--root", str(root), "--episode", str(episode),
                "--port", replay_port(state, port), "--robot-id", robot_id,
                "--robot-type", robot_type]
    # Official lerobot.replay args.
    return prefix + [
        f"--robot.type={robot_type}", f"--robot.port={replay_port(state, port)}",
        f"--robot.id={robot_id}",
        # NOTE: do NOT pass --robot.max_relative_target. In lerobot 0.3.3 the
        # config declares it `int | None` (draccus rejects 10.0) but the runtime
        # guard only accepts float/dict (rejects 10 with TypeError). Leaving it
        # at the default None skips the relative cap entirely — which is what
        # replay wants: reproduce the recorded absolute positions exactly.
        f"--dataset.repo_id={repo_id}", f"--dataset.root={root}",
        f"--dataset.episode={episode}", "--play_sounds=false"]


def replay_precheck(state, name, episode, port=None):
    """Cheap LOCAL-only checks before launching the dangerous replay command.

    Never touches a motor. Returns (ok, list_of_problems). Catches the common
    causes of "replay does nothing" up front: empty/wrong-version dataset,
    missing episode, missing calibration, or a port that no longer exists.
    """
    problems = []
    root = dataset_root_for(state, name)
    info = dataset_manager.read_info(root)
    if info is None:
        return False, [f"数据集无效（缺 meta/info.json）：{root}"]
    version = info.get("codebase_version")
    runtime_version = env_dataset_version(state)
    # Version mismatch is NOT a blocker: official replay runs when a matching
    # interpreter is installed, otherwise build_replay_command selects the
    # direct fallback (official driver + lerobot-free reader). Just note it.
    if version and runtime_version.startswith("v") and version != runtime_version:
        rs = getattr(state, "replay", None)
        if isinstance(rs, dict):
            rs["message"] = (f"数据集版本 {version} 与本机 LeRobot {runtime_version} 不同，"
                             "将用直接回放兜底（官方驱动）")
    summary = dataset_manager.summarize(root) or {}
    eps = int(info.get("total_episodes") or 0)
    if eps <= 0:
        problems.append("数据集还没有可回放的轨迹（0 条）")
    elif not summary.get("complete", False):
        problems.append("数据文件不完整（parquet/视频数量与索引对不上），"
                        "先用 verify_act_dataset 检查或重新采集")
    elif episode < 0 or episode >= eps:
        problems.append(f"轨迹编号 {episode} 越界（共 {eps} 条）")

    # Calibration: LeRobot opens EXACTLY <calib>/robots/<robot_type>/<id>.json.
    # A recursive search gave false positives: a file saved under the old
    # ``so_follower`` type passed precheck, then the driver found nothing and
    # dropped into its interactive calibration prompt, hanging the child.
    robot_id = getattr(state.args, "replay_robot_id", None) or "so101_replay"
    robot_type = getattr(state.args, "robot_type", None) or "so101_follower"
    calib_path = runtime_env.expected_calibration_file(robot_id, robot_type)
    if not calib_path.is_file():
        misplaced = runtime_env.find_calibration_candidates(robot_id, robot_type)
        if misplaced:
            src = misplaced[0]
            problems.append(
                f"标定文件在错误的目录：{src}；官方驱动只读取 "
                f"{calib_path}（robot type 从 so_follower 改为 so101_follower 后"
                "常见）。把该文件复制到上面的路径即可，内容无需改动。")
        else:
            problems.append(f"找不到标定文件 {calib_path}（先完成跟随臂标定）")

    # Port must be present in the OS device list (read-only enum).
    p = replay_port(state, port)
    devices = [x["device"] for x in runtime_env.serial_ports()]
    if devices and p not in devices:
        problems.append(f"串口 {p} 当前不存在；可用：{', '.join(sorted(devices))}")

    return not problems, problems


def replay_env(base_env=None):
    """Environment for the official replay child process.

    LeRobot 0.3.3's ``lerobot.motors.feetech`` imports ``scservo_sdk`` and calls
    ``PacketHandler``. The correct package is the official ``feetech-servo-sdk``
    (``pip install 'lerobot[feetech]'``). The ``vendor/ftservo`` copy in this repo
    is a *different*, reduced SDK used only by :mod:`motor_bus` for read-only
    register probing — it has ``PortHandler``/``sms_sts`` but NO ``PacketHandler``.

    Historically we always prepended that vendor dir to fix an early
    ``ModuleNotFoundError``; once the official package was installed this made
    lerobot import the wrong SDK and fail with
    ``AttributeError: module 'scservo_sdk' has no attribute 'PacketHandler'``.
    So: probe the *actual* interpreter first and inject the vendor fallback only
    when the real SDK (with PacketHandler) is missing.
    """
    import os as _os
    import subprocess as _sp

    env = dict(base_env or _os.environ)
    vendor = Path(__file__).resolve().parent / ".." / "vendor" / "ftservo"
    vendor = vendor.resolve()
    if not (vendor / "scservo_sdk").is_dir():
        return env                       # no fallback shipped: nothing to do

    # Probe with the SAME broad candidate search used to pick the lerobot
    # interpreter. The GUI may run in a venv whose lerobot is a v3 fork without
    # `replay`; the SDK must be checked in the env that will actually replay.
    sdk_python = runtime_env.lerobot_python(
        "import scservo_sdk as s; assert hasattr(s, 'PacketHandler')")
    if sdk_python is not None:
        return env                       # official SDK present — do NOT shadow it

    old = env.get("PYTHONPATH", "")
    env["PYTHONPATH"] = _os.pathsep.join([str(vendor)] + ([old] if old else []))
    return env


def robot_replay_worker(state, name, episode, port=None):
    """Run official lerobot-replay for a real-robot replay (blocking, in a thread).

    ``port`` comes from the replay tab input. It is passed to the official
    command verbatim — no hard-coded COM3 — so any real serial port works.
    """
    import subprocess
    port = replay_port(state, port)
    state.replay.update(running=True, dataset=name, episode=episode,
                        message=f"starting replay on {port}...", total=0, frame=0,
                        port=port)
    try:
        if hasattr(state, "replay_command"):
            cmd = state.replay_command(state, name, episode)
        else:
            cmd = build_replay_command(state, name, episode, port=port)
        state.replay["command"] = " ".join(cmd)
        state.replay["message"] = f"执行：{' '.join(cmd[:6])} ..."
        # Feed one ENTER to the child's stdin. LeRobot's connect() asks
        # "Press ENTER to use provided calibration file, or 'c' to calibrate".
        # Without a controlling terminal the inherited stdin blocks forever at
        # that prompt (or hits EOF and crashes). ENTER selects the safe option:
        # sync the calibrated values from file into the motors — no human arm
        # movement, no EEPROM writes beyond calibration. If the file is truly
        # missing, LeRobot prints "Running calibration"; detect that below and
        # stop instead of hanging on the "move arm and press ENTER" prompt.
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                stdin=subprocess.PIPE, text=True, bufsize=1,
                                cwd=getattr(state, "replay_cwd", None) or None,
                                env=replay_env())
        state.replay_proc = proc
        try:
            proc.stdin.write("\n")       # choose "use provided calibration"
            proc.stdin.flush()
            proc.stdin.close()
        except (OSError, ValueError):
            pass
        tail = []
        calibration_prompt = False
        for line in proc.stdout:
            line = line.strip()
            if line:
                tail.append(line[-200:])
                state.replay["message"] = tail[-1]
                if "Running calibration" in line:
                    calibration_prompt = True
                    # No one can move the arm from this GUI; terminate before
                    # blocking on input("Move ... and press ENTER").
                    # stdin is already closed -> the child gets EOF and exits.
        if calibration_prompt:
            # Human calibration is impossible from this GUI; stdin is closed so
            # the child normally exits on EOF. Kill it if it still hangs.
            try:
                proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5)
        rc = proc.wait(timeout=600)
        # Surface the last error lines: the official tool prints the real cause
        # (port busy / no calibration / version mismatch) to stdout, and a bare
        # "rc=1" told the user nothing.
        detail = tail[-1] if tail else "(无输出)"
        state.replay["message"] = (
            f"回放完成 (rc=0)" if rc == 0
            else f"回放失败 (rc={rc})：{detail}")
    except FileNotFoundError:
        state.replay["message"] = (
            "找不到 lerobot-replay：请用已安装 LeRobot 的 Python 启动本 GUI"
            "（或用 SO101_LEROBOT_REPLAY 指定完整命令）")
    except Exception as exc:
        state.replay["message"] = f"回放异常：{type(exc).__name__}: {exc}"
    finally:
        state.replay["running"] = False
        state.replay_proc = None


def env_dataset_version(state):
    """LeRobot dataset version of the RUNNING environment.

    A dataset recorded as v3 cannot be opened by a v2.1 environment, so the two
    must be compared before offering anything for browse/replay.
    """
    v = str(getattr(state, "runtime_version", "") or "").strip()
    if not v.startswith("v"):
        v = str(state.status.get("version") or "").strip()
    if not v.startswith("v"):
        v = read_dataset_version(state.current_root)
    return v


def dataset_summary_for(state, name=None):
    """Live status of one dataset; a 'missing/invalid' placeholder otherwise."""
    root = dataset_root_for(state, name)
    summary = dataset_manager.summarize(root)
    if summary:
        summary["exists"], summary["valid"] = True, True
        return summary
    return {"name": Path(root).name, "root": str(root),
            "exists": Path(root).is_dir(), "valid": False,
            "episodes": 0, "frames": 0, "version": "?",
            "complete": False}


_BROWSER_LOCK = threading.Lock()


def get_browser(state, name):
    """Lazily open (and cache) an EpisodeBrowser for a dataset name or path.

    Guarded: the HTTP server is threaded, so two frame requests can arrive at
    once. Building/replacing the browser under this lock prevents one thread
    from releasing the other's decoders mid-read (that segfaulted the GUI).
    """
    root = dataset_root_for(state, name)
    if not (root / "meta/info.json").is_file():
        return None
    sig = dataset_manager._dataset_signature(root)
    with _BROWSER_LOCK:
        if (state.browser is None or state.browser_path != str(root)
                or getattr(state, "browser_sig", None) != sig):
            # Reindex after new episodes: the old browser kept a stale parquet
            # index, so freshly recorded trajectories never appeared in 回看.
            if state.browser is not None:
                state.browser.close()
            state.browser = dataset_browser.EpisodeBrowser(str(root))
            state.browser_path = str(root)
            state.browser_sig = sig
        return state.browser


def reveal_folder(root):
    """Open a dataset folder in the OS file manager (local convenience)."""
    root = Path(root)
    if not root.is_dir():
        return {"ok": False, "detail": f"目录不存在：{root}"}
    try:
        if hasattr(os, "startfile"):
            os.startfile(str(root))            # Windows
        else:
            import subprocess
            opener = "open" if sys.platform == "darwin" else "xdg-open"
            subprocess.Popen([opener, str(root)])
        return {"ok": True, "detail": f"已打开 {root}"}
    except Exception as exc:
        return {"ok": False, "detail": f"打开失败：{type(exc).__name__}: {exc}"}


class QuietThreadingHTTPServer(ThreadingHTTPServer):
    """Threaded server that treats client disconnects as normal events.

    Browsers cancel in-flight requests constantly — replacing an <img> src,
    closing a tab, re-rendering a preview tile. socketserver's default
    handle_error prints a full traceback for every cancellation, so one offline
    camera could bury the console in hundreds of tracebacks per minute and make
    the whole GUI look frozen (printing to a Windows console is slow, and
    selecting text in QuickEdit mode pauses the process outright).
    """

    daemon_threads = True

    def handle_error(self, request, client_address):
        exc = sys.exc_info()[1]
        if isinstance(exc, ConnectionError):
            return                      # aborted/reset pipe: expected
        super().handle_error(request, client_address)


def make_handler(state):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def send_response(self, code, message=None):
            # Lets the UI show "上次耗时 1.2s" and makes slow endpoints obvious.
            super().send_response(code, message)
            if getattr(self, "_t0", None) is not None:
                self.send_header("X-Duration-Ms",
                                 str(int((time.monotonic() - self._t0) * 1000)))

        def _send(self, code, body, ctype):
            # The client may vanish between request and response (tab closed,
            # <img> src replaced). That is not an error worth a traceback.
            try:
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                # Never let a browser keep an old UI after the GUI is restarted
                # with new code — that made newly added buttons look "missing".
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                self.send_header("Pragma", "no-cache")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            except ConnectionError:
                pass
            self._started_response = True

        def do_GET(self):
            self._t0 = time.monotonic()
            self._started_response = False
            path = urlparse(self.path).path
            try:
                return self._do_get(path)
            except Exception as exc:                      # noqa: BLE001
                # Never let a handler crash dump a traceback to the console and
                # leave the browser waiting; return a JSON error the UI can show.
                if not getattr(self, "_started_response", False):
                    self._send(500, json.dumps(
                        {"error": f"内部错误：{type(exc).__name__}: {exc}"},
                        ensure_ascii=False).encode(), "application/json")
                return

        def _do_get(self, path):
            if path in ("/", "/index.html"):
                self._send(200, GUI_HTML.read_bytes(), "text/html; charset=utf-8")
            elif path == "/status":
                with state.lock:
                    snapshot = dict(state.status)
                    snapshot["synthetic"] = bool(state.args.synthetic)
                    body = json.dumps(snapshot, ensure_ascii=False).encode()
                self._send(200, body, "application/json")
            elif path == "/env":
                # Portability diagnostics: no secrets, no hardware access.
                body = json.dumps(runtime_env.describe_environment(),
                                  ensure_ascii=False, indent=2).encode()
                self._send(200, body, "application/json")
            elif path == "/folders":
                # Read-only folder browser for the dataset path inputs.
                from urllib.parse import parse_qs
                q = parse_qs(urlparse(self.path).query)
                body = json.dumps(runtime_env.list_folders(
                    q.get("path", [None])[0]), ensure_ascii=False).encode()
                self._send(200, body, "application/json")
            elif path in ("/preview.jpg", "/preview.mjpg"):
                from urllib.parse import parse_qs
                q = parse_qs(urlparse(self.path).query)
                cam = q.get("cam", [None])[0]
                slot = state.preview_slot(cam)
                cond = slot.preview_cond
                if path == "/preview.jpg":
                    with cond:
                        jpg = slot.preview_jpeg
                    if jpg:
                        self._send(200, jpg, "image/jpeg")
                    else:
                        self._send(503, b"no frame", "text/plain")
                    return
                # Server-pushed MJPEG: one connection, each new frame of THIS
                # camera pushed the instant it is produced. No 120ms polling.
                self._started_response = True
                self.send_response(200)
                self.send_header("Content-Type",
                                 "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                self.send_header("Pragma", "no-cache")
                self.send_header("Connection", "close")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                last_seq = -1
                try:
                    while not state.stop.is_set():
                        with cond:
                            cond.wait_for(
                                lambda: slot.preview_seq != last_seq
                                or state.stop.is_set(), timeout=2.0)
                            if state.stop.is_set():
                                break
                            if (slot.preview_seq == last_seq
                                    or slot.preview_jpeg is None):
                                continue          # no new frame yet (camera idle)
                            jpg = slot.preview_jpeg
                            last_seq = slot.preview_seq
                        self.wfile.write(b"--frame\r\n")
                        self.wfile.write(b"Content-Type: image/jpeg\r\n")
                        self.wfile.write(b"Content-Length: " +
                                         str(len(jpg)).encode() + b"\r\n")
                        self.wfile.write(b"Cache-Control: no-store\r\n\r\n")
                        self.wfile.write(jpg)
                        self.wfile.write(b"\r\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass                          # browser closed / navigated
                finally:
                    self.close_connection = True
                return
            elif path == "/cameras":
                body = json.dumps(state.cameras_payload(), ensure_ascii=False).encode()
                self._send(200, body, "application/json")
            elif path == "/datasets":
                body = json.dumps(state.datasets_payload(), ensure_ascii=False).encode()
                self._send(200, body, "application/json")
            elif path == "/datasets/episodes":
                from urllib.parse import parse_qs
                q = parse_qs(urlparse(self.path).query)
                name = q.get("dataset", [None])[0]
                root = dataset_root_for(state, name)
                try:
                    res = dataset_manager.list_episodes(root)
                    res["busy"] = bool(state.recorder and state.recorder.recording)
                except dataset_manager.DatasetError as exc:
                    res = {"ok": False, "detail": str(exc), "episodes": []}
                self._send(200, json.dumps(res, ensure_ascii=False).encode(),
                           "application/json")
            elif path == "/browse/info":
                from urllib.parse import parse_qs
                q = parse_qs(urlparse(self.path).query)
                name = q.get("dataset", [None])[0]
                item = dataset_summary_for(state, name)
                reason = dataset_manager.playable_reason(item, env_dataset_version(state))
                if reason:
                    # 404 = nothing to open; 409 = it exists but cannot be read
                    # here (version mismatch / incomplete files).
                    code = 409 if (item.get("exists") and item.get("valid")) else 404
                    body = json.dumps({"error": reason}, ensure_ascii=False).encode()
                    self._send(code, body, "application/json"); return
                b = get_browser(state, name)
                if not b:
                    self._send(404, b"dataset not found", "text/plain"); return
                info = b.info()
                info["episodes_detail"] = [
                    {"episode": e, "frames": b.count(e)}
                    for e in range(info["episodes"])
                ]
                self._send(200, json.dumps(info, ensure_ascii=False).encode(), "application/json")
            elif path == "/browse/frame.jpg":
                from urllib.parse import parse_qs
                q = parse_qs(urlparse(self.path).query)
                name = q.get("dataset", [None])[0]
                ep = int(q.get("episode", [0])[0])
                fr = int(q.get("frame", [0])[0])
                b = get_browser(state, name)
                if not b:
                    self._send(404, b"dataset not found", "text/plain"); return
                r = b.frame(ep, fr)
                if not r:
                    self._send(404, b"no frame", "text/plain"); return
                jpg, st, act, fi = r
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("X-Frame-Index", str(fi))
                self.send_header("X-State", json.dumps(st))
                self.send_header("X-Action", json.dumps(act))
                self.send_header("X-Frame-Count", str(b.count(ep)))
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Content-Length", str(len(jpg)))
                self.end_headers()
                self.wfile.write(jpg)
            elif path == "/replay/status":
                self._send(200, json.dumps(state.replay, ensure_ascii=False).encode(),
                           "application/json")
            elif path == "/replay/detect":
                from urllib.parse import parse_qs
                deep = str(parse_qs(urlparse(self.path).query).get(
                    "deep", ["0"])[0]).lower() in ("1", "true", "yes")
                self._send(200, json.dumps(detect_robot_ports(deep=deep),
                                           ensure_ascii=False).encode(),
                           "application/json")
            else:
                self._send(404, b"not found", "text/plain")

        def do_POST(self):
            self._t0 = time.monotonic()
            self._started_response = False
            path = urlparse(self.path).path
            try:
                return self._do_post(path)
            except Exception as exc:                      # noqa: BLE001
                if not self._started_response:
                    self._send(500, json.dumps(
                        {"ok": False, "detail": f"内部错误：{type(exc).__name__}: {exc}"},
                        ensure_ascii=False).encode(), "application/json")
                return

        def _do_post(self, path):
            if path == "/folders/pick":
                # OS-native folder chooser. Blocks until the user picks/closes,
                # so it must be its own request — other endpoints stay live on
                # the threaded server. Headless -> available:False, UI falls back.
                n = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(n) or b"{}")
                if state._folder_picker is None:
                    state._folder_picker = runtime_env.NativeFolderPicker()
                res = state._folder_picker.pick(body.get("path"))
                self._send(200, json.dumps(res, ensure_ascii=False).encode(),
                           "application/json")
            elif path == "/teleop/reconnect":
                # Manual retry from the UI: re-discover (the service may have
                # moved to another port/token) and resubscribe.
                ok = state.connect_once()
                self._send(200, json.dumps({
                    "ok": ok, "hint": state.teleop.get("hint", ""),
                    "port": state.teleop.get("port"),
                    "backend": state.teleop.get("backend"),
                    "source": state.teleop.get("source"),
                }, ensure_ascii=False).encode(), "application/json")
            elif path == "/teleop/url":
                n = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(n) or b"{}")
                raw = str(body.get("url") or "").strip()
                ws = session_discovery.ws_url_from_text(raw)
                if not ws:
                    self._send(200, json.dumps({
                        "ok": False,
                        "detail": "链接格式不对：请粘贴服务窗口打印的 "
                                  "http://localhost:PORT/?token=... ",
                    }, ensure_ascii=False).encode(), "application/json")
                else:
                    state.save_manual_url(ws)
                    ok = state.connect_once()
                    self._send(200, json.dumps({
                        "ok": ok, "hint": state.teleop.get("hint", ""),
                        "port": state.teleop.get("port"),
                    }, ensure_ascii=False).encode(), "application/json")
            elif path == "/command":
                n = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(n) or b"{}")
                res = state.command(body.get("cmd", ""))
                self._send(200, json.dumps({"result": res}, ensure_ascii=False).encode(),
                           "application/json")
            elif path in ("/cameras/discover", "/cameras/add", "/cameras/remove",
                          "/cameras/select", "/cameras/enable", "/cameras/rename",
                          "/cameras/probe"):
                n = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(n) or b"{}")
                if path == "/cameras/discover":
                    found = state.discover_cameras()
                    res = {"ok": True, "detail": f"发现 {len(found)} 个本地相机",
                           "discovered": found, "cameras": state.cameras_payload()}
                elif path == "/cameras/add":
                    res = state.add_camera(body.get("kind", "network"),
                                           body.get("address", ""),
                                           name=body.get("name"),
                                           enable=body.get("enabled", True))
                elif path == "/cameras/remove":
                    res = state.remove_camera(body.get("id", ""))
                elif path == "/cameras/select":
                    res = state.select_capture(body.get("id", ""))
                elif path == "/cameras/enable":
                    res = state.set_camera_enabled(body.get("id", ""),
                                                   bool(body.get("enabled", True)))
                elif path == "/cameras/rename":
                    res = state.rename_camera(body.get("id", ""), body.get("name", ""))
                else:                          # probe: test one source
                    res = state.probe_camera(body.get("id", ""))
                res.setdefault("cameras", state.cameras_payload())
                self._send(200, json.dumps(res, ensure_ascii=False).encode(),
                           "application/json")
            elif path in ("/datasets/episode/delete", "/datasets/episodes/delete"):
                n = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(n) or b"{}")
                if state.recorder and state.recorder.recording:
                    res = {"ok": False,
                           "detail": "正在录制，先保存或丢弃当前轨迹，再删除历史轨迹"}
                else:
                    root = dataset_root_for(
                        state, body.get("dataset") or body.get("name"))
                    # ``episodes`` = multi-select; ``episode`` = legacy single.
                    selected = body.get("episodes")
                    if selected is None:
                        selected = body.get("episode")
                    try:
                        res = dataset_manager.delete_episodes(
                            root, selected,
                            confirm=bool(body.get("confirm")),
                            dry_run=bool(body.get("dry_run")))
                        if res.get("ok") and not res.get("dry_run"):
                            # Episode files were renumbered: drop the cached
                            # index so 回看 rebuilds from the new metadata,
                            # and reload the live sink so the next save uses
                            # the correct episode number.
                            state.browser = None
                            state.browser_path = None
                            state.browser_sig = None
                            state._resync_recorder_after_dataset_change()
                            state._refresh_dataset_status()
                    except dataset_manager.DatasetError as exc:
                        res = {"ok": False, "detail": str(exc)}
                res.setdefault("datasets", state.datasets_payload())
                self._send(200, json.dumps(res, ensure_ascii=False).encode(),
                           "application/json")
            elif path == "/settings/auto-discard":
                n = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(n) or b"{}")
                enabled = bool(body.get("enabled", True))
                state.args.keep_mismatched = not enabled
                state.status["auto_discard_mismatch"] = enabled
                self._send(200, json.dumps({
                    "ok": True, "enabled": enabled,
                    "detail": ("已开启：保存时发现视频帧数与动作不符会自动丢弃"
                               if enabled else
                               "已关闭：视频不符的轨迹会照常保存（不推荐）"),
                }, ensure_ascii=False).encode(), "application/json")
            elif path == "/settings/video-offset":
                n = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(n) or b"{}")
                try:
                    ms = max(0, min(5000, int(body.get("ms", 0))))
                except (TypeError, ValueError):
                    ms = 0
                state.args.video_offset_ms = ms
                state.status["video_offset_ms"] = ms
                r = state.recorder
                if r is not None:
                    with r.episode_lock:
                        r.video_offset_s = ms / 1000.0
                self._send(200, json.dumps({
                    "ok": True, "ms": ms,
                    "detail": (f"已设置相机延迟补偿 {ms} ms：画面会与 "
                               f"{ms} ms 前的电机角度配对" if ms else
                               "已关闭相机延迟补偿（0 ms）"),
                }, ensure_ascii=False).encode(), "application/json")
            elif path == "/datasets/repair":
                n = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(n) or b"{}")
                if state.recorder and state.recorder.recording:
                    res = {"ok": False,
                           "detail": "正在录制，先保存或丢弃当前轨迹再修复"}
                else:
                    root = dataset_root_for(
                        state, body.get("dataset") or body.get("name"))
                    try:
                        dry = bool(body.get("dry_run"))
                        restored = dataset_manager.repair_from_trash(root, dry_run=dry)
                        compact = dataset_manager.compact_episode_numbering(
                            root, dry_run=dry)
                        res = {
                            "ok": bool(restored.get("ok") and compact.get("ok")),
                            "dry_run": dry,
                            "restored": restored.get("restored", []),
                            "missing": restored.get("missing", []),
                            "mapping": compact.get("mapping", []),
                            "detail": (restored.get("detail", "") + "；"
                                       + compact.get("detail", "")),
                        }
                        if dry:
                            res["dry_run"] = True
                        if res["ok"] and not dry and (
                                restored.get("restored") or compact.get("changed")):
                            state.browser = None
                            state.browser_path = None
                            state.browser_sig = None
                            # The on-disk numbering changed. Reload the sink so
                            # the next take continues at the correct index and
                            # "当前 episode" agrees with the dataset.
                            state._resync_recorder_after_dataset_change()
                            state._refresh_dataset_status()
                    except dataset_manager.DatasetError as exc:
                        res = {"ok": False, "detail": str(exc)}
                res.setdefault("datasets", state.datasets_payload())
                self._send(200, json.dumps(res, ensure_ascii=False).encode(),
                           "application/json")
            elif path in ("/datasets/create", "/datasets/select", "/datasets/archive",
                          "/datasets/import", "/datasets/scan", "/datasets/reveal",
                          "/datasets/normalize"):
                n = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(n) or b"{}")
                if path == "/datasets/create":
                    res = state.create_dataset(
                        name=body.get("name", ""), parent=body.get("parent") or None,
                        fps=body.get("fps"), task=body.get("task"),
                        repo_id=body.get("repo_id") or None,
                        reuse=bool(body.get("reuse")),
                        set_current=body.get("set_current", True),
                        dataset_format=body.get("format"))
                elif path == "/datasets/select":
                    res = state.select_dataset(body.get("name") or body.get("root") or "")
                elif path == "/datasets/archive":
                    res = state.archive_dataset(body.get("name") or body.get("root") or "")
                elif path == "/datasets/import":
                    res = state.import_dataset(body.get("path", ""))
                elif path == "/datasets/reveal":
                    res = reveal_folder(dataset_root_for(
                        state, body.get("name") or body.get("root")))
                elif path == "/datasets/normalize":
                    root = dataset_root_for(state, body.get("name") or body.get("root"))
                    try:
                        fixed = dataset_manager.normalize_action_names(root)
                        res = {"ok": True,
                               "detail": ("已是官方命名，无需修改" if not fixed["changed"]
                                          else f"已规范化 action 名称，备份：{fixed['backup']}")}
                    except dataset_manager.DatasetError as exc:
                        res = {"ok": False, "detail": str(exc)}
                else:                      # scan: read-only listing of any folder
                    try:
                        items = dataset_manager.list_local(
                            dataset_manager.normalize_parent(body.get("parent")))
                        res = {"ok": True, "items": items,
                               "detail": f"找到 {len(items)} 个数据集"}
                    except dataset_manager.DatasetError as exc:
                        res = {"ok": False, "detail": str(exc), "items": []}
                res.setdefault("datasets", state.datasets_payload())
                self._send(200, json.dumps(res, ensure_ascii=False).encode(),
                           "application/json")
            elif path == "/replay/robot":
                n = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(n) or b"{}")
                if state.replay["running"]:
                    self._send(200, json.dumps({"result": "replay already running"}).encode(),
                               "application/json"); return
                if not body.get("confirm"):
                    self._send(200, json.dumps({"result": "SAFETY: set confirm=true; "
                        "stop teleop service and clear workspace before replay"},
                        ensure_ascii=False).encode(), "application/json"); return
                name = body.get("dataset")
                ep = int(body.get("episode", 0))
                port = body.get("port")
                worker = getattr(state, "replay_worker", robot_replay_worker)
                # Mock workers in tests take (state, name, ep); the real one
                # also accepts port. Pass it only when the signature allows it.
                import inspect
                takes_port = len(inspect.signature(worker).parameters) >= 4
                # Real replay only: cheap local precheck so the user sees WHY
                # it cannot run instead of a silent failure. Never moves a motor.
                if worker is robot_replay_worker:
                    ok, problems = replay_precheck(state, name, ep, port)
                    if not ok:
                        state.replay["message"] = "回放预检未通过：" + "；".join(problems)
                        self._send(200, json.dumps({
                            "result": state.replay["message"],
                            "ok": False, "problems": problems},
                            ensure_ascii=False).encode(), "application/json")
                        return
                wargs = (state, name, ep, port) if takes_port else (state, name, ep)
                threading.Thread(target=worker, args=wargs, daemon=True).start()
                resolved = (replay_port(state, port) if takes_port else (port or "-"))
                self._send(200, json.dumps(
                    {"result": f"replay episode {ep} of "
                               f"{name or state.current_root.name} started on {resolved}"},
                    ensure_ascii=False).encode(), "application/json")
            else:
                self._send(404, b"not found", "text/plain")
    return H


def _default_browser_opener(url):
    """Open the URL with the OS default browser (Windows: shell start)."""
    try:
        if hasattr(os, "startfile"):
            os.startfile(url)
        else:
            import webbrowser
            webbrowser.open(url)
        return True
    except Exception as exc:                            # noqa: BLE001
        print(f"[gui] could not open browser automatically: {exc}")
        print(f"[gui] open {url} manually")
        return False


def open_browser_when_ready(url, opener=None, timeout=20.0, interval=0.15,
                            urlopen=None, sleep=time.sleep):
    """Open the browser only AFTER the local page answers 200.

    The old launcher opened the browser before Python even started importing,
    so every launch first showed "localhost refused to connect". Dependencies
    are injectable so this is testable without a real browser.
    """
    opener = opener or _default_browser_opener
    urlopen = urlopen or urllib.request.urlopen
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            with urlopen(url, timeout=0.5) as r:
                if getattr(r, "status", 200) == 200:
                    r.read()
                    return bool(opener(url))
        except Exception:                               # noqa: BLE001
            pass
        sleep(interval)
    return False


def read_dataset_version(root, default="v2.1"):
    """Instant, no-lerobot version badge value.

    Importing lerobot just to read CODEBASE_VERSION pulls in torch and costs
    ~8s on a cold start; that used to block the whole startup path. The dataset's
    own meta/info.json already records codebase_version, so read that instead.
    JSONL / brand-new folders fall back to the pinned training env (v2.1).
    """
    info = dataset_manager.read_info(root) or {}
    v = str(info.get("codebase_version") or "").strip()
    return v if v.startswith("v") else default


def warm_lerobot_import(state):
    """Background one-shot: preload lerobot/torch so first 'start' never stalls.

    LeRobotSink.__init__ imports lerobot lazily. On a cold start that import is
    ~8s, which would freeze the first "开始采集" click. Warming it in a daemon
    thread right after launch keeps both the HTTP server and the first record
    action responsive. Also refreshes the badge with the authoritative version.
    """
    try:
        from lerobot.datasets.lerobot_dataset import CODEBASE_VERSION as CV
        state.runtime_version = CV
        state.status["version"] = CV
    except Exception:                                    # noqa: BLE001
        pass


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--camera-url",
                    help="legacy single-camera URL; seeds the registry on first run. "
                         "Omit it and add cameras in the GUI instead.")
    ap.add_argument("--camera-registry",
                    help="camera sources json (default <configs>/cameras.json)")
    ap.add_argument("--synthetic", action="store_true")
    ap.add_argument("--dry-run")
    ap.add_argument("--dataset-root",
                    help="dataset folder (default <data>/dataset)")
    ap.add_argument("--repo-id",
                    help="LeRobot repo_id owner/name (default <namespace>/<folder>)")
    ap.add_argument("--registry", help="dataset registry json (default <configs>/datasets.json)")
    ap.add_argument("--dataset-format", choices=("v2.1", "v3.0"), default="v2.1",
                    help="LeRobot codebase version written for NEW datasets (default v2.1)")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--task", default="Pick up the small box and place it into the big box")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--no-browser", action="store_true",
                    help="do not open a browser automatically (headless / tests)")
    ap.add_argument("--allow-any-state", action="store_true")
    ap.add_argument("--keep-mismatched", action="store_true",
                    help="keep episodes whose video frame count differs from "
                         "the action count (default: auto-discard on save)")
    ap.add_argument("--video-offset-ms", type=int, default=0, metavar="MS",
                    help="camera-to-state lag compensation: pair each image "
                         "with the motor state from MS milliseconds earlier "
                         "(0 = no compensation; measure before using)")
    ap.add_argument("--robot-type", default="so101_follower",
                    help="lerobot robot class for replay (default so101_follower)")
    ap.add_argument("--replay-port", default="",
                    help="serial port for replay; empty = auto-detect")
    ap.add_argument("--replay-robot-id", default="so101_replay",
                    help="calibration id used by replay (must match the calibration file)")
    ap.add_argument("--print-env", action="store_true",
                    help="print the resolved runtime environment and exit")
    args = ap.parse_args()

    if args.print_env:
        print(json.dumps(runtime_env.describe_environment(),
                         ensure_ascii=False, indent=2))
        return 0

    state = AppState(args)
    try:
        if (state.current_root / "meta/info.json").is_file():
            state.manager.import_path(state.current_root)
            state.manager.select(state.current_root)
        else:
            state.registry.set_current(state.current_root)
        state._refresh_dataset_status()
    except dataset_manager.DatasetError as exc:
        print(f"[gui] dataset note: {exc}")

    # Version badge is instant (reads meta/info.json); never import lerobot on
    # the startup path — that costs ~8s (torch) and used to delay the whole page.
    state.status["version"] = read_dataset_version(state.current_root)

    start_preview(state)
    # Teleop attach + silent watchdog run in the background: the HTTP server
    # must be reachable immediately, with no checks in the way.
    threading.Thread(target=state.connect_once, daemon=True,
                     name="teleop-connect").start()
    threading.Thread(target=subscription_watchdog, args=(state,), daemon=True,
                     name="teleop-watchdog").start()
    # Preload lerobot/torch off the critical path so the first "start" is instant.
    threading.Thread(target=warm_lerobot_import, args=(state,), daemon=True,
                     name="lerobot-warm").start()

    try:
        server = QuietThreadingHTTPServer((args.host, args.port), make_handler(state))
    except OSError as exc:
        print(f"[gui] cannot bind {args.host}:{args.port}: {exc}")
        print("[gui] close the other GUI window, or use --port 8766")
        return 1

    # The service binds IPv4 only; "localhost" may resolve to ::1 on Windows.
    browser_host = "127.0.0.1" if args.host in ("0.0.0.0", "", "::") else args.host
    url = f"http://{browser_host}:{args.port}/"
    print(f"[gui] open {url}   (dataset {state.status['version']}: "
          f"{state.current_root})", flush=True)
    env = runtime_env.describe_environment()
    print(f"[gui] python: {env['python']}", flush=True)
    runtime_ver = runtime_env.installed_lerobot_version(sys.executable) or "unknown"
    print(f"[gui] runtime: LeRobot {runtime_ver}", flush=True)
    print(f"[gui] replay: {' '.join(env['lerobot_replay'].split())}"
          f"  [{env['lerobot_replay_source']}]", flush=True)
    print(f"[gui] config: {env['config_dir']}   port: {env['suggested_port'] or '-'}",
          flush=True)
    if args.no_browser:
        print("[gui] --no-browser: open the URL above manually", flush=True)
    else:
        threading.Thread(target=open_browser_when_ready, args=(url,), daemon=True,
                         name="browser-opener").start()
    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        state.stop.set()
        # Never strand a replay child: it may still hold the serial port and
        # keep motors energised after the window closes.
        proc = getattr(state, "replay_proc", None)
        if proc is not None and proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=3)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass
        if state._folder_picker is not None:
            state._folder_picker.shutdown()
        if state._teleop_stop is not None:
            state._teleop_stop.set()
        if state.recorder:
            with state.recorder.episode_lock:
                if state.recorder.recording:
                    state.sink.save_episode()
                    state.recorder.episode_count += 1
                state.recorder.recording = False
                if state.sink:
                    state.sink.close()
        server.server_close()
        print(f"[gui] closed. episodes="
              f"{state.recorder.episode_count if state.recorder else 0}")
    return 0



if __name__ == "__main__":
    raise SystemExit(main())
