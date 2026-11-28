"""Record ACT training data from the PICO teleop service + one RGB camera.

Read-only on the robot: subscribes to TeleopService status over a monitor
WebSocket (never sends control commands). Camera is read in a background
thread; frames are paired to the newest status by wall-clock time. Writes a
LeRobotDataset v3 dataset via the official API.

All motion continues to be driven by TeleopService, so every safety gate
(arming, e-stop, grasp-hold, thermal/voltage latch, rate limit, workspace)
stays in force. This recorder only observes.

Keyboard (in the terminal running this script):
    s  start a new episode
    e  end + save the current episode (only save successful attempts)
    r  discard the current episode buffer
    q  quit (finalizes the dataset)

Modes:
  --camera-url http://IP:8080/video   phone MJPEG stream
  --camera-index 0                    local OpenCV camera index
  --synthetic                         generated frames; no camera needed (self-test)
  --dry-run                           write JSONL instead of LeRobotDataset (no lerobot needed)

Examples (PowerShell / bash both work; lerobot auto-loaded via venv .pth):
  # self-test without camera or lerobot
  python -m scripts.pico_record_act --synthetic --dry-run --seconds 3
  # real recording — run find_phone first if the phone IP changed (DHCP)
  python -m scripts.find_phone
  python -m scripts.pico_record_act --camera-url http://<phone-ip>:8080/stream \
      --dataset-root data/so101_box_full --repo-id user/so101_box_full
  # easiest on Windows: double-click START_CAPTURE.cmd
"""
import argparse
import asyncio
import json
import sys
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import websockets

from mujoco_pick_place.so101.kinematics import ROOT
try:
    from scripts.act_crop import prepare_frame
    from scripts.act_features import OBS_SIZE, act_features
    from scripts import dataset_manager
except ImportError:
    from act_crop import prepare_frame
    from act_features import OBS_SIZE, act_features
    import dataset_manager

CROP_PRESET = "workspace"          # must match deployment — see scripts/act_crop.py
FPS = 30
MAX_FRAME_AGE = 0.08          # reject status frames without a fresh image
TASK = "Pick up the small box and place it into the big box"


def session_ws_url():
    # Shared discovery: searches this project and other known checkouts,
    # preferring real sessions. See scripts/session_discovery.py.
    try:
        from scripts.session_discovery import discover
    except ImportError:
        from session_discovery import discover
    return discover()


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
    def __init__(self, args):
        self.synthetic = args.synthetic
        self.cap = None
        self.tick = 0
        if not self.synthetic:
            if args.camera_url:
                self.cap = cv2.VideoCapture(args.camera_url)
                # Only network (URL) streams buffer; local webcams don't need it.
                _minimize_camera_buffer(self.cap)
            elif args.camera_index is not None:
                self.cap = cv2.VideoCapture(args.camera_index)
            else:
                raise ValueError("one of --camera-url / --camera-index / --synthetic is required")
            if not self.cap.isOpened():
                raise RuntimeError(f"camera not opened: {args.camera_url or args.camera_index}")

    def read(self):
        if self.synthetic:
            self.tick += 1
            frame = np.full((OBS_SIZE, OBS_SIZE, 3), 128, np.uint8)
            cv2.circle(frame, (100 + (self.tick * 3) % 280, 240), 30, (200, 100, 50), -1)
            return frame
        ok, bgr = self.cap.read()
        if not ok:
            return None
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

    def close(self):
        if self.cap is not None:
            self.cap.release()


class Recorder:
    def __init__(self, args, sink):
        self.args = args
        self.sink = sink
        self.camera = Camera(args)
        self.frames = deque(maxlen=16)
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
            if not self.recording:
                return
            if msg.get("state") != "FOLLOWING" and not self.args.allow_any_state:
                return
            rgb = self.nearest_frame(t_arrive)
            if rgb is None:
                self.dropped += 1
                return
            q_deg = msg.get("q_deg")
            cmd = msg.get("command")
            gripper = msg.get("gripper")
            if q_deg is None or cmd is None or gripper is None or len(q_deg) < 5 or len(cmd) < 6:
                self.dropped += 1
                return
            # Both q and command are in radians in this codebase; q_deg is only a
            # display view. Store radians consistently for state and action.
            state_rad = np.radians(np.asarray(q_deg[:5], np.float64))
            state = np.r_[state_rad, np.asarray([gripper], np.float64)].astype(np.float32)
            action = np.asarray(cmd[:6], np.float32)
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
            if self.frame_count % (FPS * 5) == 0:
                print(f"[rec] recording... ep_frames={self.frame_count} "
                      f"dropped={self.dropped}", flush=True)

    def start_episode(self):
        """Begin a new episode. Returns 'started' or 'already recording'."""
        with self.episode_lock:
            if self.recording:
                return "already recording"
            self.recording = True
            self.episode_frames = 0
            return "started"

    def save_episode(self):
        """Finish the current episode and flush it to the sink.

        Returns 'episode N saved' (N is the new total) or 'not recording'.
        """
        with self.episode_lock:
            if not self.recording:
                return "not recording"
            self.recording = False
            self.sink.save_episode()
            self.episode_count += 1
            self.episode_frames = 0
            return f"episode {self.episode_count} saved"

    def discard_episode(self):
        """Drop the current episode without saving. Returns 'discarded'."""
        with self.episode_lock:
            if not self.recording:
                return "not recording"
            self.recording = False
            self.sink.discard()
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
        self.mode_requested = mode or getattr(args, "sink_mode", None) or "auto"
        self.resumed = False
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

    def add_frame(self, frame):
        if self.v21:
            # v2.1 validates frame keys against features; task is a separate arg
            payload = {k: v for k, v in frame.items() if k != "task"}
            self.dataset.add_frame(payload, task=frame["task"])
        else:
            self.dataset.add_frame(frame)

    def save_episode(self):
        self.dataset.save_episode()

    def discard(self):
        if hasattr(self.dataset, "clear_episode_buffer"):
            self.dataset.clear_episode_buffer()

    def close(self):
        if self.has_finalize:
            self.dataset.finalize()


def _getch():
    """Read a single keypress without Enter; normalize arrow keys to letters.

    LeRobot convention: right arrow / n = end episode, left arrow / r = re-record,
    Escape / q = quit. We mirror those aliases so switching scripts is painless.
    """
    try:
        import msvcrt
        ch = msvcrt.getwch()
        if ch in ("\x00", "\xe0"):          # extended key prefix on Windows
            code = msvcrt.getwch()
            return { "H": "n", "M": "r", "P": "q" }.get(code, "")  # up/left/right/down-ish
        return ch.lower()
    except ImportError:
        import termios, tty
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            ch = sys.stdin.read(1)
            if ch == "\x1b":                # ESC sequence: [A/[B/[C/[D
                ch = sys.stdin.read(2)
                return { "[C": "n", "[D": "r" }.get(ch, "q")
            return ch.lower()
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)


def keyboard_loop(recorder):
    if not sys.stdin.isatty():
        return
    print("[keys] s=start | e or n or -> =save | r or <- =discard | q or Esc =quit  (single key)")
    while True:
        try:
            key = _getch()
        except (OSError, ValueError):
            return
        if key == "s":
            recorder.start_episode()
        elif key in ("e", "n"):             # n / right-arrow = end episode (LeRobot style)
            recorder.save_episode()
        elif key == "r":                    # left-arrow = discard (LeRobot style)
            recorder.discard_episode()
        elif key in ("q", "\x1b"):          # Esc / q = quit
            with recorder.episode_lock:
                if recorder.recording:
                    # Prevent silent data loss: a recording episode must be
                    # explicitly saved (e) or discarded (r) before quitting.
                    print("[rec] still recording! press e=save / r=discard first, then q")
                    continue
            break
    return "quit"


async def subscribe(ws_url, recorder, seconds):
    started = time.monotonic()
    async with websockets.connect(ws_url, max_size=1 << 20, open_timeout=5) as ws:
        hello = json.loads(await asyncio.wait_for(ws.recv(), 5))
        print(f"[rec] connected: hz={hello.get('hz')} backend={hello.get('backend')}")
        while True:
            if seconds and time.monotonic() - started >= seconds:
                break
            try:
                raw = await asyncio.wait_for(ws.recv(), 1)
            except asyncio.TimeoutError:
                continue
            msg = json.loads(raw)
            if msg.get("type") == "status":
                recorder.on_status(msg, time.time())


async def run(args):
    url, name = session_ws_url() if not args.url else (args.url, "explicit")
    if not url:
        print("[rec] no session; start the service first:")
        print("  python -m scripts.pico_teleop --virtual-hardware --no-log")
        return 2
    print(f"[rec] using {name}: {url}")

    sink = JsonlSink(args.dry_run) if args.dry_run else LeRobotSink(args)
    recorder = Recorder(args, sink)

    kb_future = asyncio.create_task(asyncio.to_thread(keyboard_loop, recorder))
    if args.auto_start:
        recorder.start_episode()
    try:
        await subscribe(url, recorder, args.seconds)
    finally:
        if args.seconds and recorder.recording:
            recorder.save_episode()
        recorder.recording = False
        recorder.close()
    if not kb_future.done():
        kb_future.cancel()
    print(f"[rec] summary: episodes={recorder.episode_count} frames={recorder.frame_count} "
          f"matched={recorder.matched} dropped={recorder.dropped}")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", help="monitor websocket url (overrides session autodetect)")
    ap.add_argument("--camera-url", help="phone MJPEG url, e.g. http://<phone-ip>:8080/stream")
    ap.add_argument("--camera-index", type=int, help="local OpenCV camera index")
    ap.add_argument("--synthetic", action="store_true", help="generate test frames (no camera)")
    ap.add_argument("--dry-run", help="write JSONL to this path instead of LeRobotDataset")
    ap.add_argument("--dataset-root", default="data/so101_box_vr")
    ap.add_argument("--repo-id", default="user/so101_box_vr")
    ap.add_argument("--sink-mode", choices=("auto", "create", "resume"), default="auto",
                    help="auto: resume an existing dataset, else create (default). "
                         "create: always a new folder. resume: only append.")
    ap.add_argument("--task", default=TASK)
    ap.add_argument("--fps", type=int, default=FPS)
    ap.add_argument("--seconds", type=float, default=0.0,
                    help="auto-stop after N seconds (0 = until q); useful for self-test")
    ap.add_argument("--auto-start", action="store_true", help="begin recording immediately (self-test)")
    ap.add_argument("--allow-any-state", action="store_true",
                    help="record even when not FOLLOWING (self-test only; never use for real data)")
    args = ap.parse_args()
    try:
        return asyncio.run(run(args))
    except (RuntimeError, ValueError, OSError) as exc:
        print(f"[rec] error: {exc}")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
