"""Recording core: camera capture, frame pairing and the LeRobot sink.

This is the write path behind the GUI. It deliberately contains no CLI, no
keyboard loop and no WebSocket client — the GUI owns scheduling and calls into
these classes.

The recorder is read-only on the robot: it consumes teleop status messages and
pairs the newest camera frame to each one by wall-clock time. It never sends a
command, so every safety gate of the teleop service stays in force.

Schema: one image key (observation.images.cam_front, 480x480); state/action are
6-dim (5 joints in radians + gripper). Frames MUST go through
act_crop.prepare_frame with the preset used at deployment time.
"""
import json
import os
import shutil
import threading
import time
from collections import deque
from pathlib import Path

# The RECORDING camera used to open a plain VideoCapture with FFmpeg's default
# 30 s read timeout. A dead phone stream then blocked the capture thread for
# half a minute at a time — exactly the "[tcp] Stream timeout after 30000 ms"
# spam — and add_frame had no fresh image, so long takes lost most frames.
os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "rw_timeout;3000000")  # 3 s
os.environ.setdefault("OPENCV_FFMPEG_LOGLEVEL", "-8")

import cv2
import numpy as np

try:
    from scripts import dataset_manager
    from scripts.act_crop import prepare_frame
    from scripts.act_features import OBS_SIZE, act_features
except ImportError:                     # direct execution from scripts/
    import dataset_manager
    from act_crop import prepare_frame
    from act_features import OBS_SIZE, act_features

CROP_PRESET = "workspace"          # must match deployment — see act_crop.py
FPS = 30
MAX_FRAME_AGE = 0.08               # reject status frames without a fresh image


def _minimize_camera_buffer(cap):
    """Ask OpenCV/FFmpeg to keep only the newest network frame.

    Pure latency hint: does NOT change what is written or how frames are paired
    with teleop status (that still uses MAX_FRAME_AGE + timestamps). It only
    reduces the chance that nearest_frame() picks an older image. No-op on
    backends that ignore the property, and on local webcams (index-based).
    """
    try:
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    except Exception:                                    # noqa: BLE001
        pass


class Camera:
    """Recording source with a short timeout and automatic re-open.

    A phone MJPEG stream can die mid-take (WiFi switch, app sleeps). FFmpeg's
    default 30 s timeout used to freeze the capture thread for half a minute;
    here a failed read is retried after 3 s and the capture is re-created, so
    the take loses at most a few frames instead of tens of seconds.
    """

    READ_TIMEOUT_S = 3.0
    REOPEN_INTERVAL = 1.0

    def __init__(self, args):
        self.synthetic = args.synthetic
        self.cap = None
        self.tick = 0
        self.last_ok = time.time() if self.synthetic else 0.0
        self.last_error = None
        self._last_open = 0.0
        self._address = args.camera_url or args.camera_index
        if not self.synthetic:
            if not args.camera_url and args.camera_index is None:
                raise ValueError("one of --camera-url / --camera-index / --synthetic is required")
            self._open()

    def _open(self):
        url = self._address
        if url is None:
            return
        self._last_open = time.time()
        if isinstance(url, int) or str(url).isdigit():
            index = int(url)
            if os.name == "nt" and hasattr(cv2, "CAP_DSHOW"):
                self.cap = cv2.VideoCapture(index, cv2.CAP_DSHOW)
            else:
                self.cap = cv2.VideoCapture(index)
        else:
            self.cap = cv2.VideoCapture(str(url))
        try:
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        except Exception:                                # noqa: BLE001
            pass
        prop = getattr(cv2, "CAP_PROP_FFMPEG_RW_TIMEOUT", None)
        if prop is not None:
            try:
                self.cap.set(prop, 3_000_000)            # microseconds
            except Exception:                            # noqa: BLE001
                pass
        if not self.cap.isOpened():
            self.last_error = f"无法打开采集源 {url}"
            self.cap = None
        else:
            # Give a just-opened stream a short grace period before declaring
            # it dead (cap.isOpened() can succeed before the first frame).
            self.last_ok = time.time()

    def healthy(self):
        """Whether a usable frame arrived recently (synthetic is always OK)."""
        if self.synthetic:
            return True
        return bool(self.last_ok and time.time() - self.last_ok < 10.0)

    def status(self):
        if self.healthy():
            return "ok"
        return self.last_error or f"采集源 {self._address} 超过 10 秒没有画面"

    def read(self):
        if self.synthetic:
            self.tick += 1
            frame = np.full((OBS_SIZE, OBS_SIZE, 3), 128, np.uint8)
            cv2.circle(frame, (100 + (self.tick * 3) % 280, 240), 30, (200, 100, 50), -1)
            self.last_ok = time.time()
            return frame
        if self.cap is None:
            if time.time() - self._last_open >= self.REOPEN_INTERVAL:
                self._open()
            return None
        ok, bgr = self.cap.read()
        if not ok:
            self.last_error = f"采集源 {self._address} 读取失败（网络断开或摄像头被占用）"
            self.cap.release()
            self.cap = None
            return None
        self.last_ok = time.time()
        self.last_error = None
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

    def close(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None


class Recorder:
    def __init__(self, args, sink):
        self.args = args
        self.sink = sink
        self.camera = Camera(args)
        self.frames = deque(maxlen=16)
        # Recent teleop states with arrival times. A network camera frame
        # depicts the scene BEFORE it arrives, so with a known camera lag we
        # pair it with the state from that earlier moment, not with the state
        # at packet-arrival time. Offset is opt-in (0 = legacy behaviour).
        self.status_history = deque(maxlen=256)
        try:
            self.video_offset_s = max(
                0.0, float(getattr(args, "video_offset_ms", 0) or 0)) / 1000.0
        except (TypeError, ValueError):
            self.video_offset_s = 0.0
        self.lock = threading.Lock()          # guards frame buffer
        self.episode_lock = threading.Lock()  # guards add_frame vs save/discard
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._camera_loop, daemon=True)
        self.recording = False
        # When resuming a dataset, counters start from what is already on disk
        # so the UI/terminal show the true totals.
        self.episode_count = int(getattr(sink, "total_episodes", 0) or 0)
        self.frame_count = int(getattr(sink, "total_frames", 0) or 0)
        self.episode_frames = 0     # frames in the current episode
        self.dropped = 0
        self.matched = 0
        # Diagnostics: WHY a take is shorter than what the operator did.
        #   skipped_state — teleop wasn't in FOLLOWING (nothing to record)
        #   dropped       — no camera frame within MAX_FRAME_AGE of the status
        #   last_status_t — last time ANY status arrived (stall detection)
        self.skipped_state = 0
        self.last_status_t = 0.0
        self.episode_started_t = 0.0
        self.episode_skipped = 0
        self.episode_dropped = 0
        # Which teleop states may be written. FOLLOWING = actively following;
        # ARMED / READY = the operator released the clutch or paused a moment —
        # the arm holds its pose, so those frames are valid data and keep the
        # episode as long as the take really was. Only STOPPED / WAITING (no
        # headset, stale clock) are skipped. Previously ONLY "FOLLOWING" was
        # recorded, so any pause silently shortened the episode — a 1-minute
        # take could be saved as 5 seconds with no warning anywhere.
        self.record_states = (None if getattr(args, "allow_any_state", False)
                              else {"FOLLOWING", "ARMED", "READY"})
        self.last_action = None      # last valid command (for paused frames)
        self.last_gripper = None
        self.thread.start()

    def _camera_loop(self):
        warmup = 5   # LensCast emits a preview-sized first frame; skip it
        skipped = 0
        try:
            while not self.stop.is_set():
                rgb = self.camera.read()
                if rgb is not None:
                    rgb = prepare_frame(rgb, CROP_PRESET)   # shared with deployment
                    if skipped < warmup:
                        skipped += 1
                        continue
                    with self.lock:
                        self.frames.append((time.time(), rgb))
                else:
                    time.sleep(0.02)
        finally:
            self.camera.close()

    def nearest_frame(self, t_status):
        with self.lock:
            if not self.frames:
                return None
            best = min(self.frames, key=lambda x: abs(x[0] - t_status))
        if abs(best[0] - t_status) > MAX_FRAME_AGE:
            return None
        return best[1]

    def on_status(self, msg, t_arrive):
        # Lock the whole check-then-add so the keyboard thread cannot
        # save/discard midway (otherwise add_frame races with save_episode's
        # reshape -> "cannot reshape array of size N into shape N-1").
        with self.episode_lock:
            self.last_status_t = time.time()
            self.status_history.append((t_arrive, msg))
            if not self.recording:
                return
            source = msg
            if self.video_offset_s:
                # The newest image on screen was captured ~video_offset_s ago.
                # Use the motor state reported at that moment so image and
                # q/action describe the same physical instant.
                target = t_arrive - self.video_offset_s
                try:
                    source = min(self.status_history,
                                 key=lambda x: abs(x[0] - target))[1]
                except ValueError:            # empty history (defensive)
                    source = msg
            state = source.get("state")
            if self.record_states is not None and state not in self.record_states:
                # STOPPED / WAITING (headset gone, stale clock): nothing to
                # store. Counted so save_episode() can explain a short take.
                self.skipped_state += 1
                self.episode_skipped += 1
                return
            rgb = self.nearest_frame(t_arrive)
            if rgb is None:
                self.dropped += 1
                self.episode_dropped += 1
                return
            q_deg = source.get("q_deg")
            if q_deg is None or len(q_deg) < 5:
                self.dropped += 1
                self.episode_dropped += 1
                return
            cmd = source.get("command")
            gripper = source.get("gripper")
            if gripper is None:
                gripper = self.last_gripper if self.last_gripper is not None else 0.0
            # ARMED/READY messages may omit the command (the arm just holds).
            # Reuse the previous command instead of dropping the timestep, so a
            # pause becomes a stationary segment rather than a hole.
            if cmd is None or len(cmd) < 6:
                if self.last_action is None:
                    self.dropped += 1
                    self.episode_dropped += 1
                    return
                action = self.last_action.copy()
            else:
                action = np.asarray(cmd[:6], np.float32)
            # Both q and command are in radians in this codebase; q_deg is only a
            # display view. Store radians consistently for state and action.
            state_rad = np.radians(np.asarray(q_deg[:5], np.float64))
            state = np.r_[state_rad, np.asarray([gripper], np.float64)].astype(np.float32)
            self.last_action = action
            self.last_gripper = float(gripper)
            self.sink.add_frame({
                "observation.state": state,
                "action": action,
                "observation.images.cam_front": rgb,
                "task": self.args.task,
            })
            self.matched += 1
            self.frame_count += 1
            self.episode_frames += 1
            # Periodic progress so the operator can tell the episode is healthy
            # without interrupting the PICO workflow. Every 5 s of recording.
            if self.matched and self.matched % (FPS * 5) == 0:
                print(f"[rec] recording... ep_frames={self.episode_frames} "
                      f"skipped={self.episode_skipped} "
                      f"dropped={self.episode_dropped}", flush=True)

    def start_episode(self):
        """Begin a new episode. Returns 'started' or 'already recording'.

        The single source of truth for episode transitions — capture_gui.command
        calls this instead of poking attributes directly, so the lock discipline
        and counter bookkeeping live in exactly one place.
        """
        with self.episode_lock:
            if self.recording:
                return "already recording"
            self.recording = True
            self.episode_frames = 0
            self.episode_skipped = 0
            self.episode_dropped = 0
            self.episode_started_t = time.time()
            self.last_status_t = time.time()
            self.last_action = None
            self.last_gripper = None
            if hasattr(self.sink, "prepare_new_episode"):
                self.sink.prepare_new_episode()
            return "started"

    def stream_age(self):
        """Seconds since the last teleop status, or None before the first one."""
        if not self.last_status_t:
            return None
        return max(0.0, time.time() - self.last_status_t)

    def save_episode(self):
        """Finish the current episode and flush it to the sink.

        Returns a message that states what was actually written AND why it may
        be shorter than the take (skipped non-FOLLOWING / missing camera).
        """
        with self.episode_lock:
            if not self.recording:
                return "not recording"
            self.recording = False
            frames = self.episode_frames
            skipped = self.episode_skipped
            dropped = self.episode_dropped
            elapsed = max(0.0, time.time() - self.episode_started_t) \
                if self.episode_started_t else 0.0
            self.sink.save_episode()
            if hasattr(self.sink, "current_episode_count"):
                # Trust the dataset's own counter: an external repair or a
                # resumed session can otherwise leave this UI number stale.
                self.episode_count = self.sink.current_episode_count()
                saved_index = max(0, self.episode_count - 1)
            else:
                saved_index = self.episode_count
                self.episode_count += 1
            self.episode_frames = 0
            msg = (f"episode {self.episode_count} saved · {frames} 帧 "
                   f"≈ {frames / float(FPS):.1f}s")
            if elapsed > 2.0 and frames < elapsed * FPS * 0.5:
                msg += (f"  ⚠ 实际录制 {elapsed:.0f}s：跳过 {skipped} 条"
                        f"非 FOLLOWING 状态、缺图 {dropped} 条，轨迹比操作过程短")
            elif skipped or dropped:
                msg += f"（跳过 {skipped} / 缺图 {dropped}）"

            # A stale mp4 reused at the same episode index produces a file
            # whose video frames != action frames: replay shows only a short
            # opening clip and the actions drift out of sync. Drop it right
            # away by default, while the operator still remembers the take,
            # instead of leaving a silently corrupted episode behind.
            if getattr(self.args, "keep_mismatched", False):
                return msg
            check = None
            try:
                root = getattr(self.sink, "root", None)
                if root is not None:
                    check = dataset_manager.episode_alignment(root, saved_index)
            except Exception as exc:                      # noqa: BLE001
                check = {"ok": False, "detail": str(exc)}
            if not check or check.get("aligned") is not False:
                return msg
            if not (check.get("video_frames") or 0) > 0:
                # 0 frames usually means the decoder could not read the mp4,
                # not that the video is genuinely empty — never auto-drop on
                # an unverifiable check.
                return msg + f"（无法校验视频：{check.get('detail')}）"
            try:
                res = dataset_manager.delete_episode(
                    self.sink.root, saved_index, confirm=True)
                self.episode_count -= 1
                self.frame_count = max(0, self.frame_count - frames)
                synced = False
                if hasattr(self.sink, "resync_after_delete"):
                    try:
                        self.sink.resync_after_delete()
                        self.episode_count = self.sink.current_episode_count()
                        synced = True
                    except Exception:                      # noqa: BLE001
                        pass
                return (f"⚠ 已自动丢弃刚保存的第 {saved_index} 条轨迹："
                        f"{check['detail']}。{res['detail']}"
                        + ("；下一条会接着正确编号录制" if synced else
                           "；⚠ 索引未同步，请重启 GUI 后再采集"))
            except Exception as exc:                      # noqa: BLE001
                return (msg + f"  ⚠ 检测到视频不符（{check['detail']}），"
                        f"自动丢弃失败：{exc}；"
                        "请到「数据集 → 轨迹管理」手动删除这条")

    def discard_episode(self):
        """Drop the current episode without saving. Returns 'discarded'."""
        with self.episode_lock:
            if not self.recording:
                return "not recording"
            self.recording = False
            self.sink.discard()
            self.episode_frames = 0
            self.episode_skipped = 0
            self.episode_dropped = 0
            self.episode_started_t = 0.0
            return "discarded"

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2)
        with self.episode_lock:
            self.sink.close()


class JsonlSink:
    """Dry-run sink: writes frames as base64-free metadata to JSONL."""
    def __init__(self, path):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.fh = self.path.open("w", encoding="utf-8")
        self.current = []

    def add_frame(self, frame):
        self.current.append({
            "state": frame["observation.state"].tolist(),
            "action": frame["action"].tolist(),
            "image_shape": list(frame["observation.images.cam_front"].shape),
            "task": frame["task"],
            "t": time.time(),
        })

    def save_episode(self):
        self.fh.write(json.dumps({"type": "episode", "frames": self.current}) + "\n")
        self.fh.flush()
        self.current = []

    def discard(self):
        self.current = []

    def close(self):
        self.fh.close()


class LeRobotSink:
    """Adapter for both LeRobot v2.1 (0.3.3) and v3.x (0.7.0).

    v2.1: add_frame(frame, task, timestamp), save_episode writes immediately,
          no finalize(). Data is one parquet + one mp4 PER EPISODE.
    v3.x: add_frame(frame) with task inside frame, save_episode buffers,
          finalize() required. Data is merged into shared chunk files.
    Auto-detected from the loaded LeRobotDataset API at runtime.

    ``mode`` controls what happens when the target folder already exists:
      auto   (default) resume if it is a compatible dataset, create if empty
      create          always start a brand-new dataset (refuse an existing one)
      resume          only continue an existing dataset
    """

    def __init__(self, args, mode=None):
        import inspect
        import shutil

        from lerobot.datasets.lerobot_dataset import LeRobotDataset
        # v3 keeps CODEBASE_VERSION in dataset_metadata; v2.1 defines it in
        # lerobot_dataset itself. Fall back gracefully.
        try:
            from lerobot.datasets.dataset_metadata import CODEBASE_VERSION
        except ImportError:
            from lerobot.datasets.lerobot_dataset import CODEBASE_VERSION

        self.root = Path(args.dataset_root)
        self.args = args
        self.expected_version = CODEBASE_VERSION
        self.mode_requested = mode or getattr(args, "sink_mode", None) or "auto"
        self.resumed = False
        # Must happen BEFORE LeRobot opens/creates the dataset: an internal
        # _trash makes its end-of-save file-count assert fail on every take.
        dataset_manager.migrate_legacy_trash(self.root)
        existing = dataset_manager.read_info(self.root)

        if existing is not None and self.mode_requested != "create":
            try:
                self.dataset = dataset_manager.open_for_append(
                    self.root, expected_version=CODEBASE_VERSION,
                    obs_size=OBS_SIZE, repo_id=args.repo_id)
                self.resumed = True
            except dataset_manager.EmptyDataset:
                # lerobot cannot resume a 0-episode folder (it would try the
                # Hub), and recreating an empty skeleton is lossless.
                shutil.rmtree(self.root, ignore_errors=True)
                self.dataset = self._create(LeRobotDataset, args)
            except dataset_manager.DatasetError as exc:
                raise ValueError(str(exc)) from exc
        else:
            if existing is not None:
                raise ValueError(
                    f"dataset directory already holds a dataset: {self.root}\n"
                    "  Use --sink-mode=resume to append, or pick another folder.")
            if self.mode_requested == "resume":
                raise ValueError(f"no dataset to resume at {self.root}")
            if self.root.exists():
                if any(self.root.iterdir()):
                    raise ValueError(
                        f"dataset directory already exists and is not empty: {self.root}\n"
                        "  Use a NEW directory name (e.g. data/so101_box_v2), or delete this one.")
                # LeRobotDataset.create uses exist_ok=False, so drop the empty dir.
                self.root.rmdir()
            self.dataset = self._create(LeRobotDataset, args)

        # v2.1 add_frame needs task as a separate positional arg
        sig = inspect.signature(self.dataset.add_frame)
        self.v21 = "task" in sig.parameters
        self.has_finalize = hasattr(self.dataset, "finalize")
        self.total_episodes = int(getattr(self.dataset.meta, "total_episodes", 0) or 0)
        self.total_frames = int(getattr(self.dataset.meta, "total_frames", 0) or 0)
        print(f"[rec] LeRobot codebase {CODEBASE_VERSION} "
              f"({'v2.1 per-episode files' if self.v21 else 'v3 chunked files'})")
        print(f"[rec] dataset {self.root.resolve()} — "
              f"{'resumed' if self.resumed else 'new'}, "
              f"{self.total_episodes} episodes / {self.total_frames} frames already on disk")

    @staticmethod
    def _create(LeRobotDataset, args):
        return LeRobotDataset.create(
            repo_id=args.repo_id,
            root=Path(args.dataset_root),
            fps=args.fps,
            features=act_features(OBS_SIZE),
            robot_type="so101_follower",
            use_videos=True,
        )

    def prepare_new_episode(self):
        """Drop stale temp images/videos for the index we are about to write.

        LeRobot 0.3.3 skips video encoding when the mp4 for an episode index
        already exists, and encodes ALL pngs in the temp image folder. After a
        discarded take or an interrupted save at the same index that leaves an
        old mp4 and old images, the next save writes fresh actions but reuses
        the old video — the result is a "回看只有开头" / mismatched episode.
        Cleaning here makes each new take start from a clean slate.
        """
        try:
            meta = self.dataset.meta
            idx = int(getattr(meta, "total_episodes", 0) or 0)
            for key in getattr(meta, "video_keys", []):
                img_dir = Path(self.dataset.root) / "images" / key / f"episode_{idx:06d}"
                if img_dir.is_dir():
                    shutil.rmtree(img_dir, ignore_errors=True)
                try:
                    video = Path(self.dataset.root) / meta.get_video_file_path(idx, key)
                except Exception:                        # noqa: BLE001
                    continue
                if video.is_file():
                    backup = video.with_name(
                        video.name + f".stale-{time.strftime('%Y%m%d-%H%M%S')}")
                    try:
                        shutil.move(str(video), str(backup))
                    except OSError:
                        pass
        except Exception:                                # noqa: BLE001
            pass

    def add_frame(self, frame):
        if self.v21:
            # v2.1 validates frame keys against features; task is a separate arg
            payload = {k: v for k, v in frame.items() if k != "task"}
            self.dataset.add_frame(payload, task=frame["task"])
        else:
            self.dataset.add_frame(frame)

    def save_episode(self):
        # A trash folder that appeared after opening would break LeRobot's
        # final file-count assert; move it out first (no-op when absent).
        dataset_manager.migrate_legacy_trash(self.root)
        self.dataset.save_episode()
        # LeRobot updates its own meta on save; mirror it so the GUI counter
        # follows the dataset instead of drifting after an external repair.
        self.total_episodes = int(
            getattr(self.dataset.meta, "total_episodes", 0) or 0)
        self.total_frames = int(
            getattr(self.dataset.meta, "total_frames", 0) or 0)

    def current_episode_count(self):
        """Episodes actually stored on disk as seen by this sink."""
        return int(getattr(self.dataset.meta, "total_episodes", 0) or 0)

    def resync_after_delete(self):
        """Reload the in-memory dataset after an on-disk episode deletion.

        LeRobot keeps ``meta.total_episodes`` in memory. Without this, the next
        take would be written at an index higher than the files on disk — a
        hole that makes the whole V2.1 dataset unreadable. Rare path (only
        after an auto-discard), so a full reopen here is fine.
        """
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
        try:
            self.dataset = dataset_manager.open_for_append(
                self.root, expected_version=self.expected_version,
                obs_size=OBS_SIZE, repo_id=self.args.repo_id)
        except dataset_manager.EmptyDataset:
            # Deleting the only episode leaves a valid but empty skeleton that
            # lerobot cannot resume. Keep its _trash (the discarded take is
            # recoverable there) by moving the whole folder aside, then create
            # a fresh skeleton at the original path.
            backup = self.root.with_name(
                self.root.name + f".before-rediscard-{time.strftime('%Y%m%d-%H%M%S')}")
            shutil.move(str(self.root), str(backup))
            self.dataset = self._create(LeRobotDataset, self.args)
        self.total_episodes = int(
            getattr(self.dataset.meta, "total_episodes", 0) or 0)
        self.total_frames = int(
            getattr(self.dataset.meta, "total_frames", 0) or 0)
        return self.total_episodes

    def discard(self):
        if hasattr(self.dataset, "clear_episode_buffer"):
            self.dataset.clear_episode_buffer()

    def close(self):
        if self.has_finalize:
            self.dataset.finalize()
