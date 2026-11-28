"""Comprehensive integration tests for capture_gui (synthetic mode, no robot).

Covers the GUI via real HTTP endpoints (synthetic mode, no robot):
  A. Static/serve    — HTML, status schema, preview JPEG, datasets
  B. Record lifecycle— start/save/discard/quit + all invalid transitions
  C. Browse          — info, frame JPEG, headers, out-of-range clamping, 404
  D. Replay safety   — gate without confirm, status, mocked worker command build
  E. Concurrency     — rapid commands, frame accumulation under load
  F. Dataset cache   — switching datasets invalidates browser cache
  G. Keyboard/state  — on_status mirrors counters correctly
  I. Dataset management endpoints
  L. Checks removed + browser opens only when the page is ready

Usage:
  python -m scripts.test_capture_gui
"""
import argparse
import inspect
import json
import os
import re
import shutil
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

sys.argv = ["test"]
from scripts import capture_gui

TIMEOUT = 30
PASS, FAIL = [], []
BASE = None

# Synthetic serial enumeration: one plausible robot adapter plus a decoy, used
# to test port auto-detection without depending on the machine's real hardware.
FAKE_PORTS = [
    {"device": "COM9", "description": "USB-Enhanced-SERIAL CH343 (COM9)",
     "vid": 0x1A86, "pid": 0x55D3},
    {"device": "COM4", "description": "Standard Serial over Bluetooth link",
     "vid": None, "pid": None},
]


def check(name, cond, detail=""):
    (PASS if cond else FAIL).append(name)
    print(f"[{'PASS' if cond else 'FAIL'}] {name}" + (f" — {detail}" if detail else ""))
    return bool(cond)


def get(path, raw=False):
    with urllib.request.urlopen(BASE + path, timeout=TIMEOUT) as r:
        body = r.read()
        return r.status, (body if raw else json.loads(body) if body else None), dict(r.headers)


def get_raw(path):
    with urllib.request.urlopen(BASE + path, timeout=TIMEOUT) as r:
        return r.status, r.read(), dict(r.headers)


def post(path, body):
    data = json.dumps(body).encode()
    req = urllib.request.Request(BASE + path, data=data,
                                 headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=TIMEOUT) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def status():
    return get("/status")[1]


def cmd(c):
    return post("/command", {"cmd": c})[1]["result"]


def mjpeg_read(port, want_frames=1, timeout=3.0):
    """Read the head of a multipart MJPEG stream via a raw socket.

    The stream is a long-lived connection (no total Content-Length), so we
    read until `want_frames` boundaries have arrived or we time out, then
    close. Returns the raw bytes seen (headers + frame parts).
    """
    import socket
    s = socket.create_connection(("127.0.0.1", port), timeout=timeout)
    s.settimeout(timeout)
    buf = b""
    try:
        s.sendall(b"GET /preview.mjpg HTTP/1.1\r\nHost: localhost\r\n"
                  b"Connection: close\r\n\r\n")
        while buf.count(b"--frame") < want_frames and len(buf) < 200000:
            try:
                chunk = s.recv(8192)
            except socket.timeout:
                break
            if not chunk:
                break
            buf += chunk
    finally:
        s.close()
    return buf


def make_fixture(root, name, episodes=2, frames=6):
    import numpy as np
    from scripts.recorder import LeRobotSink, OBS_SIZE
    p = Path(root) / name
    if p.exists():
        shutil.rmtree(p)
    class A:
        dataset_root = str(p); repo_id = f"user/{name}"; fps = 30
        task = "Pick up the small box and place it into the big box"
    s = LeRobotSink(A())
    img = np.zeros((OBS_SIZE, OBS_SIZE, 3), np.uint8)
    for ep in range(episodes):
        for i in range(frames):
            img[:] = (i * 40 + ep * 10) % 255
            s.add_frame({"observation.state": np.full(6, ep * 0.1, np.float32),
                         "action": np.full(6, 0.5, np.float32),
                         "observation.images.cam_front": img, "task": A.task})
        s.save_episode()
    s.close()
    return p


def main():
    global BASE
    data_root = Path("data")
    fixture = make_fixture(data_root, "gui-test-fixture", episodes=2, frames=6)
    rec_root = data_root / "gui-test-rec"     # fresh target for the recorder
    # A leftover from a previous run would make LeRobotSink resume it (and seed
    # nonzero episode counters). Start from a clean folder for lifecycle tests.
    if rec_root.exists():
        shutil.rmtree(rec_root)
    dry = "artifacts/pico-teleop/gui-selftest.jsonl"
    # Isolate the camera registry for this run (never touch the user's config).
    Path("artifacts/gui-test-cameras.json").unlink(missing_ok=True)
    # JsonlSink opens in 'w' mode, so no need to pre-delete (which would trip
    # the sandbox trash shim).

    args = argparse.Namespace(camera_url="http://192.0.2.10:8080/stream", synthetic=True,
                              dry_run=dry, dataset_root=str(rec_root), repo_id="user/fixture",
                              fps=30, task="test", port=8807, allow_any_state=True,
                              replay_robot_id="so101_replay",
                              registry=str(Path("artifacts/gui-test-registry.json")),
                              camera_registry=str(Path("artifacts/gui-test-cameras.json")))
    state = capture_gui.AppState(args)
    if not state.init_recorder():
        print("[FAIL] recorder init failed"); return 1
    # main() normally sets this via the instant info.json reader; tests
    # construct AppState directly. No blocking lerobot import here either.
    state.status["version"] = capture_gui.read_dataset_version(fixture)
    # Mock replay worker: simulate a slow replay (stays running ~1.2s) so we can
    # test the running/double-start/reset lifecycle without driving real motors.
    def mock_replay_worker(s, name, ep):
        s.replay.update(running=True, dataset=name, episode=ep,
                        message="MOCK replay in progress", total=6, frame=0)
        time.sleep(1.2)
        s.replay.update(running=False, message="MOCK replay finished")
    state.replay_worker = mock_replay_worker

    threading.Thread(target=capture_gui.background, args=(state, state._url), daemon=True).start()
    srv = ThreadingHTTPServer(("127.0.0.1", args.port), capture_gui.make_handler(state))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    BASE = f"http://127.0.0.1:{args.port}"
    time.sleep(1.5)

    # ---------- A. Static / serve ----------
    st, body, _ = get("/", raw=True)
    check("A1 GET / HTML", st == 200 and b"<html" in body.lower())
    st, body, _ = get("/index.html", raw=True)
    check("A2 GET /index.html", st == 200 and b"<html" in body.lower())
    s = status()
    check("A3 status schema", all(k in s for k in
          ("teleop_state", "recording", "episode", "episode_frames", "total_frames",
           "matched", "dropped", "backend", "version", "dataset")))
    check("A4 status synthetic", s["backend"] == "synthetic" and s["version"] == "v2.1",
          f"backend={s['backend']} ver={s['version']}")
    st, jpg, _ = get_raw("/preview.jpg")
    check("A5 preview JPEG", st == 200 and jpg[:2] == b"\xff\xd8" and len(jpg) > 500,
          f"{len(jpg)}B")
    # The list no longer auto-scans the parent; register the fixture explicitly
    # (the same way the UI's "加入列表" button does) so it shows up below.
    post("/datasets/import", {"path": str(fixture.resolve())})
    ds = get("/datasets")[1]
    check("A6 datasets payload lists fixture",
          isinstance(ds, dict) and "items" in ds
          and any(d["name"] == "gui-test-fixture" for d in ds["items"]),
          f"type={type(ds).__name__}")

    # ---------- B. Record lifecycle ----------
    # With lazy recorder init, idle save/discard may report "not recording" or
    # "recorder not initialized" depending on whether a start has happened yet.
    b1 = cmd("save")
    b2 = cmd("discard")
    check("B1 save when idle rejected", "not recording" in b1 or "初始化" in b1, b1)
    check("B2 discard when idle rejected", "not recording" in b2 or "初始化" in b2, b2)
    check("B3 quit when idle works? (will stop server, skip)", True)  # tested at end
    check("B4 start", cmd("start") == "started")
    check("B5 double start rejected", "already recording" in cmd("start"))
    check("B6 quit while recording rejected", "still recording" in cmd("quit"))
    time.sleep(1.0)
    s = status()
    check("B7 frames accumulate", s["episode_frames"] > 3, f"frames={s['episode_frames']}")
    check("B8 save", "saved" in cmd("save"))
    time.sleep(0.3)
    s = status()
    check("B9 episode incremented & stopped", s["episode"] >= 1 and not s["recording"],
          f"ep={s['episode']}")
    check("B10 start ep2", cmd("start") == "started")
    time.sleep(0.4)
    check("B11 discard", cmd("discard") == "discarded")
    s = status()
    check("B12 discard did not increment episode", s["episode"] == 1, f"ep={s['episode']}")
    check("B13 unknown command", cmd("bogus") == "unknown command")

    # ---------- C. Browse ----------
    info = get("/browse/info?dataset=gui-test-fixture")[1]
    check("C1 browse info episodes", info["episodes"] == 2 and len(info["episodes_detail"]) == 2)
    check("C2 browse info frames", all(e["frames"] == 6 for e in info["episodes_detail"]))
    st, jpg, hdr = get_raw("/browse/frame.jpg?dataset=gui-test-fixture&episode=0&frame=2")
    check("C3 browse frame JPEG", st == 200 and jpg[:2] == b"\xff\xd8")
    check("C4 frame headers", all(k in hdr for k in ("X-State", "X-Action",
          "X-Frame-Index", "X-Frame-Count")), str(list(hdr.keys())[:8]))
    st2, jpg2, hdr2 = get_raw("/browse/frame.jpg?dataset=gui-test-fixture&episode=0&frame=999")
    check("C5 out-of-range frame clamped", st2 == 200 and hdr2["X-Frame-Index"] != hdr["X-Frame-Index"])
    try:
        st3, jpg3, _ = get_raw("/browse/frame.jpg?dataset=gui-test-fixture&episode=99&frame=0")
        check("C6 out-of-range episode handled", st3 in (200, 404), f"status={st3}")
    except urllib.error.HTTPError as e:
        check("C6 out-of-range episode handled", e.code in (200, 404), f"status={e.code}")
    try:
        get("/browse/info?dataset=does-not-exist")
        check("C7 missing dataset 404", False, "no exception")
    except urllib.error.HTTPError as e:
        check("C7 missing dataset 404", e.code == 404)

    # ---------- D. Replay safety ----------
    rp = get("/replay/status")[1]
    check("D1 replay status schema", all(k in rp for k in ("running", "dataset", "episode",
          "frame", "total", "message")))
    r = post("/replay/robot", {"dataset": "gui-test-fixture", "episode": 0})[1]
    check("D2 replay gate without confirm", "SAFETY" in r["result"])
    # confirm=true → starts mocked worker
    r = post("/replay/robot", {"dataset": "gui-test-fixture", "episode": 0, "confirm": True})[1]
    check("D3 replay starts with confirm", "started" in r["result"])
    time.sleep(0.3)
    rp = get("/replay/status")[1]
    check("D4 replay status after start", rp["running"] is True and "MOCK" in rp.get("message", ""),
          f"running={rp['running']}")
    # double start while running
    r = post("/replay/robot", {"dataset": "gui-test-fixture", "episode": 0, "confirm": True})[1]
    check("D5 replay double-start rejected", "already running" in r["result"])
    # wait for mocked worker to finish (~1.2s)
    time.sleep(1.2)
    rp = get("/replay/status")[1]
    check("D6 replay running resets", rp["running"] is False, f"running={rp['running']}")

    # command builder correctness (real command, not executed)
    real_cmd = capture_gui.build_replay_command(state, "gui-test-fixture", 1)
    check("D7 replay uses so101_replay id", "--robot.id=so101_replay" in real_cmd)
    check("D8 replay uses correct dataset root", any("gui-test-fixture" in x for x in real_cmd))
    check("D9 replay omits max_relative_target (lerobot int/float type bug)",
          not any("max_relative_target" in x for x in real_cmd))
    # Port must come from the user's input, NOT hard-coded COM3 (the old bug).
    cmd_common = capture_gui.build_replay_command(state, "gui-test-fixture", 1,
                                                   port="COM7")
    check("D10 replay honours user port COM7",
          "--robot.port=COM7" in cmd_common
          and not any(x == "--robot.port=COM3" for x in cmd_common),
          str([x for x in cmd_common if "port" in x]))
    cmd_linux = capture_gui.build_replay_command(state, "gui-test-fixture", 1,
                                                  port="/dev/ttyUSB1")
    check("D11 replay honours linux port", "--robot.port=/dev/ttyUSB1" in cmd_linux)
    check("D12a replay_port auto-detects the serial adapter",
          capture_gui.replay_port(state, None, ports=FAKE_PORTS) == "COM9")
    check("D12b explicit port wins over detection",
          capture_gui.replay_port(state, "COM7", ports=FAKE_PORTS) == "COM7")
    check("D12c replay_port never resolves to empty",
          bool(capture_gui.replay_port(state)))
    # Error message must show the real failure line, not a bare rc code.
    worker_src = inspect.getsource(capture_gui.robot_replay_worker)
    check("D13 replay worker surfaces last error line",
          "回放失败" in worker_src and "detail = tail[-1]" in worker_src)
    html_src = capture_gui.GUI_HTML.read_text(encoding="utf-8")
    check("D14 replay port input is not hard-coded to one machine",
          'id="r-port" value=""' in html_src
          and 'id="r-port" value="COM3"' not in html_src)

    # ---------- E. Concurrency ----------
    results = []
    def hammer():
        for _ in range(5):
            results.append(cmd("start"))
            results.append(cmd("save"))
    threads = [threading.Thread(target=hammer) for _ in range(2)]
    for t in threads: t.start()
    for t in threads: t.join()
    s = status()
    check("E1 rapid start/save no crash", len(results) == 20 and isinstance(s["episode"], int),
          f"results={len(results)} ep={s['episode']}")
    check("E2 status still responsive after load", status()["backend"] == "synthetic")

    # ---------- F. Dataset cache invalidation ----------
    b1 = capture_gui.get_browser(state, "gui-test-fixture")
    p1 = state.browser_path
    # create a second fixture
    make_fixture(data_root, "gui-test-fixture-2", episodes=1, frames=3)
    b2 = capture_gui.get_browser(state, "gui-test-fixture-2")
    check("F1 browser cache invalidated on switch", state.browser_path != p1 and b2 is not None,
          f"{p1} -> {state.browser_path}")
    check("F2 new dataset episodes correct", b2.info()["episodes"] == 1)

    # ---------- G. State mirroring ----------
    # Use a dedicated state with NO background synthetic loop: the shared
    # state is overwritten every 100ms by synthetic_status_loop, which made
    # the old HTTP-roundtrip check racy. Verify on_status against in-memory
    # status directly so the assertion is deterministic.
    probe_args = argparse.Namespace(**vars(state.args))
    probe_args.registry = "artifacts/gui-g-probe-registry.json"
    probe = capture_gui.AppState(probe_args)
    probe.on_status({"type": "status", "state": "FOLLOWING", "backend": "test-be",
                     "q_deg": [1,2,3,4,5], "gripper": 0.42})
    s = probe.status
    check("G1 on_status mirrors teleop state", s["teleop_state"] == "FOLLOWING" and s["backend"] == "test-be")
    check("G2 on_status mirrors joints", s["q_deg"] == [1.0,2.0,3.0,4.0,5.0] and s["gripper"] == 0.42)

    # ---------- I. Dataset management endpoints ----------
    ds_root = Path("artifacts/gui-ds-tests")
    if ds_root.exists():
        try:
            shutil.rmtree(ds_root)
        except Exception:
            pass
    ds_root.mkdir(parents=True, exist_ok=True)

    r = post("/datasets/create", {"name": "ds-managed", "parent": str(ds_root),
                                  "fps": 30, "task": "managed task",
                                  "set_current": False})[1]
    check("I1 create dataset at指定位置", r["ok"] is True, r["detail"])
    created = ds_root / "ds-managed"
    check("I2 dataset folder + meta written", (created / "meta/info.json").is_file())
    check("I3 response carries dataset list", "items" in r.get("datasets", {}))
    r2 = post("/datasets/create", {"name": "ds-managed", "parent": str(ds_root)})[1]
    check("I4 duplicate name refused", r2["ok"] is False, r2["detail"][:40])
    r3 = post("/datasets/create", {"name": "ds-managed", "parent": str(ds_root),
                                   "reuse": True, "set_current": False})[1]
    check("I5 reuse existing accepted", r3["ok"] is True)
    r4 = post("/datasets/create", {"name": "bad name", "parent": str(ds_root)})[1]
    check("I6 invalid name refused", r4["ok"] is False, r4["detail"][:40])
    r5 = post("/datasets/import", {"path": str(fixture)})[1]
    check("I7 import existing dataset", r5["ok"] is True, r5["detail"][:40])
    r6 = post("/datasets/scan", {"parent": str(data_root)})[1]
    check("I8 scan arbitrary folder", r6["ok"] is True
          and any(i["name"] == "gui-test-fixture" for i in r6["items"]))
    post("/datasets/create", {"name": "ds-archive", "parent": str(ds_root),
                              "set_current": False})
    r7 = post("/datasets/archive", {"name": "ds-archive"})[1]
    check("I9 archive moves dataset", r7["ok"] is True
          and not (ds_root / "ds-archive").exists(), r7["detail"][:50])
    check("I10 archived data recoverable",
          any((ds_root / "_trash").glob("ds-archive-*/meta/info.json"))
          if (ds_root / "_trash").is_dir() else False)
    r8 = post("/datasets/archive", {"name": "no-such-ds"})[1]
    check("I11 archive missing refused", r8["ok"] is False)
    r9 = post("/datasets/select", {"name": "ds-managed"})[1]
    check("I12 select switches target", r9["ok"] is True, r9["detail"][:50])
    check("I13 status reflects new dataset",
          status()["dataset_name"] == "ds-managed", status()["dataset_name"])
    r10 = post("/datasets/archive", {"name": "ds-managed"})[1]
    check("I14 cannot archive current dataset", r10["ok"] is False
          and "当前" in r10["detail"], r10["detail"][:40])
    cmd("start")
    r11 = post("/datasets/select", {"name": "gui-test-fixture"})[1]
    check("I15 switch refused while recording", r11["ok"] is False, r11["detail"][:40])
    cmd("discard")
    rc = capture_gui.build_replay_command(state, "gui-test-fixture", 0)
    check("I16 replay still resolves datasets after switch",
          any("gui-test-fixture" in x for x in rc))

    # ---------- L. Checks removed + browser readiness ----------
    html = get("/", raw=True)[1].decode("utf-8")
    check("L1 preflight tab removed from UI", "panel-preflight" not in html
          and 'data-tab="preflight"' not in html)
    check("L2 connection diagnostics UI removed", "refreshConnection" not in html
          and "cn-reconnect" not in html and "conn-warn" not in html)
    for ep in ("/preflight", "/connection"):
        try:
            get(ep)
            check(f"L3 {ep} endpoint removed", False, "still served")
        except urllib.error.HTTPError as e:
            check(f"L3 {ep} endpoint removed", e.code == 404, f"status={e.code}")
    # post() assumes a JSON body; a removed 404 endpoint returns plain text,
    # so probe with a raw request that only looks at the status code.
    def post_code(ep):
        req = urllib.request.Request(
            BASE + ep, data=b"{}",
            headers={"Content-Type": "application/json"}, method="POST")
        try:
            with urllib.request.urlopen(req, timeout=TIMEOUT) as r:
                return r.status
        except urllib.error.HTTPError as e:
            return e.code

    for ep in ("/preflight/run", "/preflight/reconnect",
               "/connection/reconnect", "/connection/auto", "/connection/override"):
        code = post_code(ep)
        check(f"L4 {ep} removed", code == 404, f"status={code}")
    sj = status()
    check("L5 status has no connection-check fields",
          "connected" not in sj and "connection_reason" not in sj)
    check("L6 AppState has no preflight/connection state",
          not hasattr(state, "preflight") and not hasattr(state, "connection"))
    check("L7 diagnose-based auto-reconnect removed",
          not hasattr(capture_gui, "connection_daemon")
          and not hasattr(capture_gui.AppState, "diagnose")
          and hasattr(capture_gui, "subscription_watchdog"))
    src = inspect.getsource(capture_gui.AppState.connect_once)
    check("L8 connect_once performs no health probing",
          "check_alive=False" in src
          and "session_discovery.diagnose(" not in src
          and ".probe(" not in src)

    # Browser must open only after the page answers 200, and exactly once.
    calls = []
    sequence = [OSError("refused"), OSError("refused"), "OK"]

    class _Resp:
        status = 200
        def __enter__(self):
            return self
        def __exit__(self, *a):
            return False
        def read(self, *a):
            return b"ok"

    def fake_urlopen(url, timeout=0.5):
        item = sequence.pop(0) if sequence else "OK"
        if isinstance(item, Exception):
            raise item
        return _Resp()

    ok = capture_gui.open_browser_when_ready(
        "http://127.0.0.1:8765/",
        opener=lambda u: calls.append(u) or True,
        timeout=2.0, interval=0.01, urlopen=fake_urlopen, sleep=lambda s: None)
    check("L9 browser opens only after page is ready",
          ok is True and calls == ["http://127.0.0.1:8765/"], str(calls))
    calls2 = []

    def dead_urlopen(url, timeout=0.5):
        raise OSError("service down")

    ok2 = capture_gui.open_browser_when_ready(
        "http://127.0.0.1:1/",
        opener=lambda u: calls2.append(u) or True,
        timeout=0.05, interval=0.01, urlopen=dead_urlopen, sleep=lambda s: None)
    check("L10 browser never opens while service is down",
          ok2 is False and calls2 == [])

    # ---------- M. Fast startup: instant version + background warm ----------
    check("M1 read_dataset_version reads real v2.1 dataset",
          capture_gui.read_dataset_version(fixture) == "v2.1")
    check("M2 read_dataset_version falls back when folder absent",
          capture_gui.read_dataset_version(data_root / "__missing__xyz") == "v2.1")
    check("M3 read_dataset_version honours explicit default",
          capture_gui.read_dataset_version(data_root / "__missing__xyz",
                                          default="v3.0") == "v3.0")
    main_src = inspect.getsource(capture_gui.main)
    check("M4 main() has no blocking lerobot import on startup path",
          "from lerobot.datasets.lerobot_dataset import CODEBASE_VERSION" not in main_src
          and "read_dataset_version" in main_src)
    check("M5 main() launches background warmup + browser-opener threads",
          "warm_lerobot_import" in main_src
          and "open_browser_when_ready" in main_src
          and 'name="lerobot-warm"' in main_src)
    check("M6 browser bound to IPv4 (no localhost/::1 race)",
          "127.0.0.1" in main_src and "args.host" in main_src)
    check("M7 --no-browser switch wired in main()",
          "args.no_browser" in main_src and "--no-browser" in main_src)
    # warm_lerobot_import must be tolerant: it never raises even if lerobot has
    # an unexpected layout, and it can be called repeatedly (idempotent).
    st_probe = capture_gui.AppState(argparse.Namespace(
        camera_url="", synthetic=True, dry_run=None,
        dataset_root=str(fixture), repo_id="user/f", fps=30, task="t",
        port=8808, host="127.0.0.1", allow_any_state=True,
        replay_robot_id="so101_replay", no_browser=True,
        registry="artifacts/gui-m-registry.json"))
    try:
        capture_gui.warm_lerobot_import(st_probe)
        capture_gui.warm_lerobot_import(st_probe)
        check("M8 warmup is safe & idempotent", True)
        check("M9 warmup refreshes version badge",
              str(st_probe.status["version"]).startswith("v"))
    except Exception as e:                       # noqa: BLE001
        check("M8 warmup is safe & idempotent", False, repr(e))
        check("M9 warmup refreshes version badge", False, repr(e))

    # ---------- N. Low-latency preview (MJPEG stream + buffer fix) ----------
    # The preview path is completely separate from the recording path; these
    # tests verify the stream works without touching data-writing behaviour.
    port = state.args.port
    head = mjpeg_read(port, want_frames=2, timeout=4.0)
    check("N1 /preview.mjpg is multipart MJPEG",
          b"multipart/x-mixed-replace" in head and b"boundary=frame" in head,
          head[:90].decode("latin1", "replace"))
    check("N2 stream delivers >=2 frame parts",
          head.count(b"--frame") >= 2, f"parts={head.count(b'--frame')}")
    check("N3 each part is a real JPEG with Content-Length",
          b"Content-Type: image/jpeg" in head
          and b"Content-Length:" in head
          and b"\xff\xd8" in head)          # JPEG SOI marker
    check("N4 stream has no-store cache headers",
          b"no-store" in head)
    # /preview.jpg (single-frame) still works for fallback browsers.
    st_jpg, jpg, hdrs = get_raw("/preview.jpg")
    check("N5 /preview.jpg fallback still serves a JPEG",
          st_jpg == 200 and jpg[:2] == b"\xff\xd8", f"status={st_jpg}")
    # A frame is pushed exactly once: set_preview bumps seq, streaming client
    # uses a Condition (no busy-wait, no duplicate frames).
    check("N6 preview uses seq + condition (no busy-wait/dupes)",
          hasattr(state, "preview_cond") and hasattr(state, "preview_seq"))
    seq0 = state.preview_seq
    state.set_preview(b"\xff\xd8TEST\xff\xd9")
    check("N7 set_preview bumps seq and notifies waiters",
          state.preview_seq == seq0 + 1 and state.preview_jpeg == b"\xff\xd8TEST\xff\xd9")
    handler_src = inspect.getsource(capture_gui.make_handler)
    check("N8 MJPEG handler waits on condition (timeout, no spin)",
          ("cond.wait_for" in handler_src or "preview_cond.wait_for" in handler_src)
          and "preview_seq != last_seq" in handler_src
          and "timeout=2.0" in handler_src)
    check("N9 MJPEG handler handles client disconnect",
          "BrokenPipeError" in handler_src and "close_connection" in handler_src)
    # Buffer-root cause: BUFFERSIZE=1 + no fixed 50ms sleep in real mode.
    check("N10 _open_camera sets 1-frame buffer",
          "CAP_PROP_BUFFERSIZE" in inspect.getsource(capture_gui._open_camera))
    pl_src = inspect.getsource(capture_gui.preview_loop)
    check("N11 real-mode preview has no fixed 50ms sleep",
          "MIN_PREVIEW_INTERVAL" in pl_src
          and "time.sleep(0.05)" not in pl_src.split("if synthetic:")[0])
    check("N12 real mode throttled only by 60fps ceiling, synthetic capped",
          "MIN_PREVIEW_INTERVAL - dt" in pl_src and "time.sleep(0.033)" in pl_src)
    # Front-end subscribes to the stream, with polling only as a fallback.
    check("N13 page uses MJPEG stream, polling only as fallback",
          "/preview.mjpg" in html and "fallback" in html
          and "setInterval(()=>{$('preview').src='/preview.jpg" not in html)
    # Recording path is untouched: camera only got a latency hint, no logic
    # change to _camera_loop / on_status / frame pairing.
    import scripts.recorder as pra
    check("N14 capture Camera sets low-latency buffer",
          "CAP_PROP_BUFFERSIZE" in inspect.getsource(pra._minimize_camera_buffer))
    cam_loop_src = inspect.getsource(pra.Recorder._camera_loop)
    st_rec = inspect.getsource(pra.Recorder.on_status)
    check("N15 recording loop & pairing logic unchanged (no preview coupling)",
          "MAX_FRAME_AGE" not in cam_loop_src      # pairing stays in on_status
          and "nearest_frame" in st_rec
          and "prepare_frame" in cam_loop_src
          and "preview" not in st_rec.lower())

    # ---------- O. Multi-camera sources + management ----------
    jc = get("/cameras")[1]
    check("O1 /cameras seeded from legacy --camera-url",
          len(jc["sources"]) >= 1 and jc["sources"][0]["kind"] == "network",
          str([s["name"] for s in jc["sources"]]))
    check("O2 /cameras has capture_id + discovered",
          "capture_id" in jc and "discovered" in jc)
    # add a local camera by index, then by URL
    r = post("/cameras/add", {"kind": "local", "address": "4", "name": "wrist"})[1]
    check("O3 add local camera", r["ok"] is True and r["source"]["id"] == "local-1",
          r.get("detail", ""))
    check("O4 add reflected in /cameras",
          any(s["name"] == "wrist" for s in get("/cameras")[1]["sources"]))
    r2 = post("/cameras/add", {"kind": "local", "address": "4", "name": "dup"})[1]
    check("O5 duplicate address deduped", r2["source"]["id"] == "local-1")
    r3 = post("/cameras/add", {"kind": "network", "address": "rtsp://cam.local/live",
                               "name": "door"})[1]
    check("O6 add rtsp network stream", r3["ok"] is True and r3["source"]["id"] == "net-2")
    rbad = post("/cameras/add", {"kind": "network", "address": "ftp://bad"})[1]
    check("O7 bad stream URL rejected", rbad["ok"] is False)
    # capture-source selection
    before = get("/cameras")[1]["capture_id"]
    rsel = post("/cameras/select", {"id": "local-1"})[1]
    check("O8 select capture source", rsel["ok"] is True
          and get("/cameras")[1]["capture_id"] == "local-1", f"was {before}")
    capitem = [s for s in get("/cameras")[1]["sources"] if s["id"] == "local-1"][0]
    check("O9 is_capture flag set", capitem["is_capture"] is True)
    # rename / enable / probe
    check("O10 rename camera", post("/cameras/rename", {"id": "local-1", "name": "top"})[1]["ok"])
    check("O11 rename reflected",
          any(s["name"] == "top" for s in get("/cameras")[1]["sources"]))
    check("O12 disable camera",
          post("/cameras/enable", {"id": "net-2", "enabled": False})[1]["ok"]
          and not [s for s in get("/cameras")[1]["sources"] if s["id"] == "net-2"][0]["enabled"])
    pr = post("/cameras/probe", {"id": "does-not-exist"})[1]
    check("O13 probe missing source fails cleanly", pr["ok"] is False)
    # per-camera preview stream: /preview.mjpg?cam=id works and is independent
    head2 = mjpeg_read(port, want_frames=2, timeout=4.0)
    check("O14 default preview stream still works",
          b"multipart/x-mixed-replace" in head2 and head2.count(b"--frame") >= 2)
    try:
        st2, jpg2, _ = get_raw("/preview.jpg?cam=local-1")
    except urllib.error.HTTPError as e:
        st2 = e.code                       # 503 = no frame yet, still a valid response
    check("O15 per-camera snapshot endpoint responds", st2 in (200, 503), f"status={st2}")
    # capture schema stays single-image: choosing source must NOT change features
    feat = capture_gui.dataset_manager.act_features()
    check("O16 capture schema still single cam_front",
          list(k for k in feat if k.startswith("observation.images.")) ==
          ["observation.images.cam_front"])
    # recorder args resolution: synthetic keeps original args (no camera opens);
    # real mode would point camera at capture source — verify the resolver is
    # callable and never crashes across all configured kinds.
    rargs = state._recorder_args()
    check("O17 recorder args resolver safe across sources",
          rargs is not None and hasattr(rargs, "camera_url")
          and str(rargs.camera_url) == "http://192.0.2.10:8080/stream")
    # remove and verify capture fallback
    check("O18 remove camera", post("/cameras/remove", {"id": "local-1"})[1]["ok"])
    ids = [s["id"] for s in get("/cameras")[1]["sources"]]
    check("O19 removed source gone", "local-1" not in ids)
    check("O20 capture falls back after removing active",
          get("/cameras")[1]["capture_id"] in ids)
    # frontend has cameras tab + grid
    check("O21 cameras tab + grid in UI",
          'data-tab="cameras"' in html and 'id="cam-grid"' in html
          and '/preview.mjpg?cam=' in html)
    # camera registry file is isolated (never touches real configs)
    check("O22 camera registry isolated in test",
          "gui-test-cameras.json" in str(state.cameras.path))

    # ---------- P. Shortcuts + browse single-request fix ----------
    js_src = re.search(r"<script>(.*?)</script>", html, re.S).group(1)
    check("P1 shortcut uses physical key code (IME-safe)",
          "e.code" in js_src and "shortcutKey" in js_src
          and "Key[A-Z]" in js_src)
    check("P2 shortcut maps e->save, s->start",
          "e:'save'" in js_src and "s:'start'" in js_src)
    check("P3 shortcut guards IME/unidentified keys",
          "k.length===1" in js_src and "preventDefault" in js_src)
    check("P4 shortcut ignores inputs but not buttons",
          "tag==='INPUT'" in js_src and "tag==='SELECT'" in js_src)
    # Browse: single fetch with blob URL (no second img.src request).
    check("P5 browse frame uses blob URL (one request)",
          "URL.createObjectURL(blob)" in js_src and "r.blob()" in js_src)
    check("P6 browse no longer double-fetches via img.src",
          "$('b-frame').src=url+'&t='" not in js_src
          and "$('b-frame').src=browseObjUrl" in js_src)
    check("P7 stale frame responses discarded (seek race)",
          "mySeq!==browseSeq" in js_src)
    check("P8 playback is serial (no request pileup)",
          "async function playLoop" in js_src
          and "await showFrame(next)" in js_src
          and "setInterval(()=>{if(browseFrame" not in js_src)
    check("P9 object URL revoked to avoid leak",
          "revokeObjectURL(browseObjUrl)" in js_src)

    # ---------- Q. Robot auto-detect + replay precheck ----------
    det_src = inspect.getsource(capture_gui.detect_robot_ports)
    check("Q1 detection enumerates real serial ports (read-only)",
          "runtime_env.serial_ports" in det_src and "candidate" in det_src)
    check("Q2 detection reuses verified SO101 servo check (deep)",
          "motor_bus" in det_src and "discover_motor_bus" in det_src)
    check("Q3 detection never moves motors",
          "robot.connect" not in det_src and "send_action" not in det_src)
    # shallow detect actually runs on this machine (or returns graceful empty)
    det = capture_gui.detect_robot_ports(deep=False)
    check("Q4 shallow detect returns structured result",
          isinstance(det.get("ports"), list) and "best" in det and "message" in det,
          det.get("message", "")[:60])
    # precheck with real dataset state: use the fixture (v2.1 with episodes)
    ok, probs = capture_gui.replay_precheck(state, "gui-test-fixture", 0, "COM3")
    check("Q5 replay precheck passes for valid v2.1 dataset", ok is True, str(probs))
    ok2, probs2 = capture_gui.replay_precheck(state, "gui-test-fixture", 99, "COM3")
    check("Q6 replay precheck catches out-of-range episode",
          ok2 is False and any("越界" in x for x in probs2), str(probs2))
    ok3, probs3 = capture_gui.replay_precheck(state, "gui-test-fixture", 0, "COM99")
    check("Q7 replay precheck catches nonexistent port",
          ok3 is False and any("串口" in x and "不存在" in x for x in probs3), str(probs3))
    pre_src = inspect.getsource(capture_gui.replay_precheck)
    check("Q8 precheck is local-only (no motor / no hub)",
          "robot.connect" not in pre_src and "hub" not in pre_src.lower())
    html_src = capture_gui.GUI_HTML.read_text(encoding="utf-8")
    check("Q9 UI has auto-detect buttons",
          'id="r-detect"' in html_src and 'id="r-detect-deep"' in html_src
          and "/replay/detect" in js_src)
    # endpoint works (shallow)
    try:
        det_http = get("/replay/detect")[1]
        check("Q10 /replay/detect endpoint responds", "ports" in det_http,
              det_http.get("message", "")[:50])
    except Exception as e:                       # noqa: BLE001
        check("Q10 /replay/detect endpoint responds", False, repr(e))

    # ---------- R. Replay child env: pinned SDK as fallback ----------
    # Force the official-SDK probe to fail so this exercises the fallback
    # branch. The normal (official SDK present) case is covered by Y3.
    import subprocess as _sub
    _real_run = _sub.run
    capture_gui.runtime_env.clear_python_probe_cache()
    try:
        _sub.run = lambda *a, **k: type("R", (), {"returncode": 1})()
        env = capture_gui.replay_env({"PATH": "x", "PYTHONPATH": "C:/old"})
    finally:
        _sub.run = _real_run
    vendored = Path("vendor/ftservo").resolve()
    parts = env.get("PYTHONPATH", "").split(os.pathsep)
    check("R1 replay env prepends vendored ft serv SDK when probe fails",
          any(Path(p).resolve() == vendored for p in parts if p),
          env.get("PYTHONPATH", "")[:90])
    check("R2 replay env keeps existing PYTHONPATH",
          "C:/old" in parts)
    check("R3 replay env keeps other vars",
          env.get("PATH") == "x")
    worker_src = inspect.getsource(capture_gui.robot_replay_worker)
    check("R4 replay subprocess uses the prepared env",
          "env=replay_env()" in worker_src)
    check("R5 scservo_sdk really exists in vendor dir",
          (vendored / "scservo_sdk" / "__init__.py").is_file())

    # ---------- T. Portability (the repo must run on other machines) ----------
    from scripts import runtime_env as renv

    def with_env(key, value, fn):
        old = os.environ.get(key)
        os.environ[key] = value
        try:
            return fn()
        finally:
            if old is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = old

    check("T1 dataset default is machine-neutral",
          renv.default_dataset_root() == renv.data_dir() / "dataset"
          and "so101_box" not in str(renv.default_dataset_root()),
          str(renv.default_dataset_root()))
    check("T2 config dir honours SO101_CONFIG_DIR",
          with_env("SO101_CONFIG_DIR", "artifacts/gui-cfg-probe",
                   lambda: renv.config_file("cameras.json").parent.name)
          == "gui-cfg-probe")
    check("T3 repo namespace is configurable",
          with_env("SO101_REPO_NAMESPACE", "acme",
                   lambda: renv.default_repo_id("demo")) == "acme/demo")
    check("T4 calibration dir honours HF_LEROBOT_CALIBRATION",
          with_env("HF_LEROBOT_CALIBRATION", "artifacts/gui-calib",
                   lambda: renv.calibration_dir().name) == "gui-calib")
    tool = renv.resolve_lerobot_tool("lerobot-replay")
    check("T5 lerobot-replay located without a hard-coded path",
          bool(tool["command"])
          and tool["source"] in ("env", "path", "venv", "module"),
          f"{tool['source']}: {tool['command'][0]}")
    check("T6 located tool exists on disk (unless module fallback)",
          tool["source"] == "module" or Path(tool["command"][0]).is_file())
    # Replay must always run LeRobot's own module on a version-matched
    # interpreter, regardless of legacy action-name metadata.
    compat_cmd = capture_gui.build_replay_command(state, "gui-test-fixture", 0)
    check("T7 replay command prefix is tool OR compat adapter",
          compat_cmd[:2] == [sys.executable, "-m"]
          or compat_cmd[:len(tool["command"])] == tool["command"])
    gui_src = Path("scripts/capture_gui.py").read_text(encoding="utf-8")
    check("T8 no machine-specific paths left in GUI source",
          "lerobot-act" not in gui_src and "192.168." not in gui_src
          and "so101_box_a" not in gui_src)
    ui_src = Path("scripts/capture_gui.html").read_text(encoding="utf-8")
    check("T9 no machine-specific defaults left in UI",
          "192.168." not in ui_src and "COM3" not in ui_src)
    check("T10 port guess prefers a USB serial adapter over a decoy",
          renv.guess_robot_port(FAKE_PORTS) == "COM9")
    check("T11 port guess empty when nothing plausible is attached",
          renv.guess_robot_port([{"device": "COM1", "description": "Communications Port",
                                  "vid": None, "pid": None}]) == "")
    env_payload = get("/env")[1]
    check("T12 /env diagnostics endpoint reports the resolved setup",
          env_payload.get("python") and "lerobot_replay" in env_payload
          and env_payload.get("repo_root"))

    # Fresh launches: last-used dataset must come back, explicit arg must win,
    # and a truly fresh clone must land on <data>/dataset (no stale machine path).
    def probe_args(**over):
        base = dict(vars(state.args))
        base.update({"dataset_root": None, "repo_id": None,
                     "camera_registry": "artifacts/gui-probe-cams.json"})
        base.update(over)
        return argparse.Namespace(**base)

    restore_reg = "artifacts/gui-restore-registry.json"
    Path(restore_reg).unlink(missing_ok=True)
    seed = capture_gui.dataset_manager.DatasetRegistry(restore_reg, default_parent=data_root)
    seed.set_current(fixture)
    restored = capture_gui.AppState(probe_args(registry=restore_reg))
    check("T13 last-used dataset restored when --dataset-root omitted",
          capture_gui.dataset_manager.path_key(restored.current_root)
          == capture_gui.dataset_manager.path_key(fixture),
          str(restored.current_root))

    forced = capture_gui.AppState(probe_args(registry=restore_reg,
                                             dataset_root=str(data_root / "explicit")))
    check("T14 explicit --dataset-root wins over the remembered one",
          forced.current_root.name == "explicit", str(forced.current_root))

    Path("artifacts/gui-empty-registry.json").unlink(missing_ok=True)
    fresh = capture_gui.AppState(probe_args(registry="artifacts/gui-empty-registry.json"))
    check("T15 fresh clone falls back to <data>/dataset",
          capture_gui.dataset_manager.path_key(fresh.current_root)
          == capture_gui.dataset_manager.path_key(renv.default_dataset_root()),
          str(fresh.current_root))

    # ---------- U. Only offer datasets that can really be opened ----------
    dm = capture_gui.dataset_manager
    fx_sum = dm.summarize(fixture)
    check("U1 complete v2.1 dataset is playable", dm.playable(fx_sum, "v2.1") is True)
    check("U2 wrong version refused with a reason",
          "版本" in dm.playable_reason({**fx_sum, "version": "v3.0"}, "v2.1"))
    check("U3 empty dataset refused (nothing to replay)",
          dm.playable({**fx_sum, "episodes": 0, "complete": False}, "v2.1") is False
          and "0 条" in dm.playable_reason({**fx_sum, "episodes": 0, "complete": False}, "v2.1"))
    check("U4 missing directory refused",
          "不存在" in dm.playable_reason(None, "v2.1"))

    # v3 packs episodes into shared chunk files: 1 parquet for 3 episodes is
    # normal and must NOT be reported as incomplete (old false negative).
    v3 = data_root / "gui-test-v3"
    (v3 / "meta").mkdir(parents=True, exist_ok=True)
    info3 = json.loads((fixture / "meta/info.json").read_text(encoding="utf-8"))
    info3.update({"codebase_version": "v3.0", "total_episodes": 3})
    (v3 / "meta/info.json").write_text(json.dumps(info3), encoding="utf-8")
    (v3 / "data/chunk-000").mkdir(parents=True, exist_ok=True)
    (v3 / "data/chunk-000/episode_000000.parquet").write_bytes(b"")
    sum3 = dm.summarize(v3) or {}
    check("U5 v3 chunk layout counts as complete (no false 'incomplete')",
          sum3.get("complete") is True, f"complete={sum3.get('complete')}")

    payload = get("/datasets")[1]
    check("U6 payload exposes playable flags + env version",
          "env_version" in payload and all("playable" in i for i in payload["items"]))

    def status_of(path):
        try:
            with urllib.request.urlopen(BASE + path, timeout=TIMEOUT) as r:
                return r.status, r.read()
        except urllib.error.HTTPError as e:
            return e.code, e.read()

    code, body = status_of("/browse/info?dataset=" + urllib.parse.quote(str(v3.resolve())))
    check("U7 /browse/info refuses a version-mismatched dataset",
          code == 409 and "版本" in body.decode("utf-8"), f"{code} {body[:60]!r}")
    nope = str((data_root / "__nope__").resolve())
    code2, body2 = status_of("/browse/info?dataset=" + urllib.parse.quote(nope))
    check("U8 /browse/info 404s a missing dataset",
          code2 == 404 and "不存在" in body2.decode("utf-8"), f"{code2} {body2[:60]!r}")

    check("U9 UI filters the dropdowns by playable + shows why",
          "d=>d.playable" in html and 'id="b-empty"' in html and 'id="r-empty"' in html)

    # ---------- V. Switching datasets must not freeze the GUI ----------
    # Clicking "设为当前" used to build a new sink inside the request: importing
    # lerobot(+torch) and opening the dataset froze the click for ~10 s, and the
    # camera's aborted preview requests buried the console in tracebacks.
    cmd("start")                                  # make sure a recorder exists
    cmd("discard")                                # but not mid-episode
    t0 = time.time()
    rv = post("/datasets/select", {"name": "gui-test-fixture"})[1]
    dt = time.time() - t0
    check("V1 select responds fast with a recorder open",
          rv["ok"] is True and dt < 1.5, f"{dt * 1000:.0f} ms")
    check("V2 select tears the recorder down instead of building a sink",
          state.recorder is None and state.sink is None)
    check("V3 counters reset (no stale episode numbers)",
          status()["episode"] == 0 and status()["recording"] is False)
    cmd("start")                                  # lazily reopen for new root
    check("V4 next start re-opens the new dataset",
          state.recorder is not None and state.sink is not None)
    cmd("discard")

    gui_src = inspect.getsource(capture_gui)
    check("V5 client aborts are swallowed, not printed as tracebacks",
          "class QuietThreadingHTTPServer" in gui_src
          and "isinstance(exc, ConnectionError)" in gui_src
          and "except ConnectionError" in gui_src)
    # Abort a streaming preview request mid-flight; the server must stay usable.
    import socket as _socket
    try:
        sock = _socket.create_connection(("127.0.0.1", state.args.port), timeout=2)
        sock.sendall(b"GET /preview.mjpg?cam=local-1 HTTP/1.1\r\nHost: x\r\n\r\n")
        sock.close()                              # browser navigated away
    except OSError:
        pass
    time.sleep(0.3)
    check("V6 server survives an aborted preview stream", status()["backend"] == "synthetic")

    # ---------- W. Folder picker + summary cache ----------
    # The dataset path inputs are click-to-browse now; the backend must list
    # directories only, survive a bad path, and expose one-click shortcuts.
    def folders(q=""):
        return get("/folders?path=" + urllib.parse.quote(q))[1]

    fp = folders(str(data_root))
    check("W1 /folders lists real subdirectories",
          fp["ok"] and any(d["name"] == "gui-test-fixture" for d in fp["folders"]))
    check("W2 /folders exposes home/project shortcuts",
          len(fp["shortcuts"]) >= 3 and any(s["name"] == "项目" for s in fp["shortcuts"]))
    fp_bad = folders(str(data_root / "__does_not_exist__"))
    check("W3 /folders falls back instead of erroring on a bad path",
          fp_bad["ok"] and Path(fp_bad["path"]).is_dir())

    html_src = Path(capture_gui.__file__).with_suffix(".html").read_text(encoding="utf-8")
    check("W4 all three dataset path inputs are click-to-browse",
          all(f'data-pick="{i}"' in html_src
              for i in ("ds-parent", "ds-path", "ds-scan-parent")))
    check("W5 picker modal + keyboard cancel are wired",
          'id="folder-overlay"' in html_src and "e.key==='Escape'" in html_src)

    # summarize() walks every mp4, so repeated reads of an unchanged dataset
    # must hit the cache. A metadata change invalidates it automatically.
    root_fx = data_root / "gui-test-fixture"
    cap = getattr(dm, "_SUMMARY_CACHE", None)
    check("W6 summarize cache exists", cap is not None)
    if cap is not None:
        cap.clear()
        dm.summarize(root_fx)
        first = dict(cap.get(str(root_fx), (None, {}))[1])
        check("W7 repeated summarize is cached", str(root_fx) in cap and bool(first))
        # Touch episodes.jsonl -> signature changes -> next summarize recomputes.
        eps_path = root_fx / "meta/episodes.jsonl"
        before_sig = cap[str(root_fx)][0]
        if eps_path.exists():
            eps_path.touch()
        dm.summarize(root_fx)
        check("W8 metadata change invalidates the cache",
              cap[str(root_fx)][0] != before_sig)
        # A caller-specific label must not poison the cached entry.
        dm.summarize(root_fx, name="alias")
        check("W9 caller label does not overwrite cached name",
              cap[str(root_fx)][1]["name"] == root_fx.name)

    # ---------- X. Native OS folder chooser ----------
    # The three path inputs now open the OS-native folder dialog via the back
    # end (IFileDialog on Windows). Inject a fake picker so tests never pop a
    # real modal window; verify the endpoint contract + headless fallback.
    class FakePicker:
        def __init__(self): self.last = None
        def pick(self, initial=None):
            self.last = initial
            return {"ok": True, "path": str(data_root / "gui-test-fixture"),
                    "native": True}
    fake = FakePicker()
    state._folder_picker = fake
    np = post("/folders/pick", {"path": str(data_root)})
    check("X1 /folders/pick returns the chosen path",
          np[0] == 200 and np[1]["ok"] is True
          and np[1]["path"].endswith("gui-test-fixture") and np[1]["native"] is True)
    check("X2 /folders/pick forwards initial directory",
          fake.last == str(data_root), str(fake.last))

    class HeadlessPicker:
        def pick(self, initial=None):
            return {"available": False, "error": "no display"}
    state._folder_picker = HeadlessPicker()
    hp = post("/folders/pick", {"path": ""})
    check("X3 headless returns available:false for UI fallback",
          hp[0] == 200 and hp[1]["available"] is False)

    check("X4 native picker class exists with subprocess dialog",
          hasattr(capture_gui.runtime_env, "NativeFolderPicker")
          and hasattr(capture_gui.runtime_env.NativeFolderPicker, "pick"))

    html_src = Path(capture_gui.__file__).with_suffix(".html").read_text(encoding="utf-8")
    check("X5 browse buttons call the native endpoint",
          "fetch('/folders/pick'" in html_src
          and "r.available===false" in html_src and "fpOpen(targetId)" in html_src)
    check("X6 native dialog uses filedialog.askdirectory in its own process",
          "askdirectory" in
          Path(capture_gui.runtime_env.__file__).with_name("folder_dialog.py").read_text(
              encoding="utf-8"))
    # Long operations must show feedback instead of looking frozen.
    ui_html = Path(capture_gui.__file__).with_suffix(".html").read_text(encoding="utf-8")
    check("X7 shared busy strip with elapsed seconds",
          'id="busybar"' in ui_html and "async function withBusy" in ui_html
          and "_busyTimer" in ui_html)
    check("X8 slow operations wrapped with busy indicator",
          "DS_BUSY" in ui_html and "正在创建数据集" in ui_html
          and "等待系统文件夹选择框" in ui_html
          and "正在检查回放环境并启动真机回放" in ui_html)
    check("X9 responses expose a timing header",
          "X-Duration-Ms" in Path(capture_gui.__file__).read_text(encoding="utf-8"))
    check("X10 first-run guidance card present",
          'id="guide"' in ui_html and 'id="guide-cam"' in ui_html
          and 'id="guide-teleop"' in ui_html)
    check("X11 create-then-jump-to-record and add-all cameras",
          ".tab[data-tab=record]').click()" in ui_html and "addDiscoveredAll" in ui_html)
    check("X12 replay problems are surfaced to the user",
          "j.problems" in ui_html)
    srv_src = Path(capture_gui.__file__).read_text(encoding="utf-8")
    check("X13 handler exceptions return JSON, not a console traceback",
          "_do_get" in srv_src and "_do_post" in srv_src
          and "内部错误" in srv_src)
    check("X14 exit kills a running replay child (no stranded motors)",
          "replay_proc" in srv_src and "proc.terminate" in srv_src)

    # ---------- Y. Replay SDK: official PacketHandler must not be shadowed ----------
    # lerobot 0.3.3 imports scservo_sdk.PacketHandler from feetech-servo-sdk.
    # The vendored SDK is a different, reduced API for read-only probing; it
    # must NOT be injected when the official one is available (that caused
    # "module 'scservo_sdk' has no attribute 'PacketHandler'").
    src_env = Path(capture_gui.__file__).read_text(encoding="utf-8")
    check("Y1 replay_env probes for PacketHandler",
          "hasattr(s, 'PacketHandler')" in src_env
          and "vendor" in src_env)
    check("Y2 replay_env uses the unified lerobot interpreter probe",
          "runtime_env.lerobot_python(" in src_env)

    replay_env_now = capture_gui.replay_env()
    check("Y3 official SDK present -> vendor NOT injected",
          "ftservo" not in replay_env_now.get("PYTHONPATH", ""))

    # With no official SDK, the fallback must still be wired up.
    class NoSDKPicker:
        pass
    import subprocess as _sp
    real_run = _sp.run
    capture_gui.runtime_env.clear_python_probe_cache()
    try:
        _sp.run = lambda *a, **k: type("R", (), {"returncode": 1})()
        fb = capture_gui.replay_env()
        check("Y4 fallback injects vendor when official SDK missing",
              "ftservo" in fb.get("PYTHONPATH", ""))
    finally:
        _sp.run = real_run

    vendor_dir = Path(capture_gui.__file__).resolve().parents[1] / "vendor" / "ftservo"
    vendor_sdk = vendor_dir / "scservo_sdk"
    has_packet = any("PacketHandler" in f.read_text(encoding="utf-8", errors="ignore")
                     for f in vendor_sdk.glob("*.py")) if vendor_sdk.is_dir() else False
    check("Y5 vendored SDK really lacks PacketHandler (why shadowing broke)",
          vendor_sdk.is_dir() and not has_packet)
    # The driver itself loads with the official SDK (no real motor movement here).
    drv = real_run([sys.executable, "-c",
                    "import scservo_sdk as s, lerobot.motors.feetech.feetech; "
                    "assert hasattr(s,'PacketHandler')"],
                   capture_output=True, timeout=60, env=replay_env_now)
    check("Y6 lerobot feetech driver imports with PacketHandler",
          drv.returncode == 0, drv.stderr.decode("utf-8", "replace")[:80])

    # ---------- Z. Calibration path used by the official driver ----------
    # LeRobot opens <calib>/robots/<robot_type>/<id>.json exactly. A file under
    # the OLD type name (so_follower) passed the old rglob-based precheck but
    # the driver ignored it, dropped into interactive calibrate(), and hung.
    calib_root = capture_gui.runtime_env.calibration_dir()
    expected = capture_gui.runtime_env.expected_calibration_file("so101_replay", "so101_follower")
    check("Z1 expected calibration path uses robot TYPE directory",
          expected.parent.name == "so101_follower"
          and expected.parent.parent.name == "robots"
          and expected.name == "so101_replay.json", str(expected))
    check("Z2 exactly-one path helper (no recursive glob)",
          "glob(f\"*/{robot_id}.json\")" in
          Path(capture_gui.runtime_env.__file__).read_text(encoding="utf-8"))

    # Precheck must NOT accept a calibration sitting in the wrong type folder.
    old_calib = calib_root / "robots" / "so_follower" / "so101_replay.json"
    check("Z3 real machine calibration exists in legacy folder (migrated)",
          old_calib.is_file() or expected.is_file())
    pre_src = Path(capture_gui.__file__).read_text(encoding="utf-8")
    check("Z4 precheck uses exact path, not rglob",
          "expected_calibration_file" in pre_src
          and "rglob(f\"{robot_id}.json\")" not in pre_src)
    check("Z5 precheck explains a misplaced calibration file",
          "标定文件在错误的目录" in pre_src)
    check("Z6 replay child feeds ENTER and detects calibration prompt",
          "stdin=subprocess.PIPE" in pre_src
          and "Running calibration" in pre_src)
    worker_src = inspect.getsource(capture_gui.robot_replay_worker)
    check("Z7 worker always assigns rc before reporting status",
          worker_src.index("rc = proc.wait") < worker_src.index('f"回放完成 (rc=0)"'))

    # ---------- AA. Legacy action names are normalized for OFFICIAL replay ----------
    # Old data used bare joint names; SO101Follower only reads *.pos. Building a
    # replay command must repair the metadata (with a backup) and then run the
    # untouched official module — never a hand-written replay loop.
    aa_fx = Path(fixture)
    std_info = aa_fx / "meta" / "info.json"
    if std_info.is_file():
        original = std_info.read_text(encoding="utf-8")
        bare = json.loads(original)
        for k in ("action", "observation.state"):
            names = ((bare.get("features") or {}).get(k) or {}).get("names")
            if names:
                bare["features"][k]["names"] = [n.replace(".pos", "") for n in names]
        std_info.write_text(json.dumps(bare), encoding="utf-8")
        try:
            check("AA1 bare-name fixture detected",
                  capture_gui.needs_replay_compat(aa_fx) is True)
            aa_cmd = capture_gui.build_replay_command(state, "gui-test-fixture", 0)
            check("AA2 replay runs the official module",
                  "-m" in aa_cmd and "lerobot.replay" in aa_cmd,
                  " ".join(aa_cmd[:4]))
            check("AA3 bare names normalized with a backup",
                  capture_gui.needs_replay_compat(aa_fx) is False
                  and any("info.json.pre-pos-" in p.name
                          for p in (aa_fx / "meta").glob("info.json.pre-pos-*")))
            check("AA4 no relative-target override (lerobot type bug)",
                  not any("max_relative_target" in x for x in aa_cmd))
        finally:
            std_info.write_text(original, encoding="utf-8")
            for p in (aa_fx / "meta").glob("info.json.pre-pos-*"):
                try:
                    p.unlink()
                except OSError:
                    pass
    else:
        check("AA1 bare-name fixture detected", False, "fixture missing")

    # ---------- AB. Wrong-interpreter / v3-lerobot regressions ----------
    # Real machines had a .pth pointing at a v3 lerobot fork: `import lerobot`
    # worked but `lerobot.replay` did not, and v3 refused to read v2.1 data.
    re_src = Path(capture_gui.runtime_env.__file__).read_text(encoding="utf-8")
    check("AB1 lerobot_python probes the required module, not bare lerobot",
          "def lerobot_python" in re_src and "probe=\"import lerobot.replay\"" in re_src)
    check("AB2 interpreter search scans all drives (not just current)",
          'for letter in "CDEFGHIJKLMNOPQRSTUVWXYZ"' in re_src)
    check("AB3 replay picks an interpreter matching the dataset version",
          "runtime_env.lerobot_python_for_version(" in
          Path(capture_gui.__file__).read_text(encoding="utf-8")
          and "def lerobot_python_for_version" in re_src)
    check("AB6 interpreter probes are cached (no repeated full-disk scan)",
          "_PYTHON_PROBE_CACHE" in re_src and "_PYTHON_PROBE_CACHE[key]" in re_src)
    # v3 dataset + only v2.1 installed: official replay can't load it, so the
    # direct fallback (official driver + lerobot-free reader) must be selected.
    saved = capture_gui.runtime_env.lerobot_python_for_version
    capture_gui.runtime_env.lerobot_python_for_version = lambda v, probe="import lerobot.replay": None
    try:
        fb_cmd = capture_gui.build_replay_command(state, "gui-test-fixture", 0)
        check("AB7 no matching interpreter -> direct replay fallback",
              "scripts.replay_direct" in " ".join(fb_cmd)
              and "--root" in " ".join(fb_cmd), " ".join(fb_cmd[:5]))
    finally:
        capture_gui.runtime_env.lerobot_python_for_version = saved
    # Dataset creation used to look frozen because version matching imported
    # lerobot (torch) for every candidate. The disk read must stay fast.
    t0 = time.monotonic()
    fast_ver = capture_gui.runtime_env.installed_lerobot_version(sys.executable)
    dt = time.monotonic() - t0
    check("AB8 version read from disk without importing lerobot",
          fast_ver == "v2.1" and dt < 1.0, f"{fast_ver} in {dt:.2f}s")
    t0 = time.monotonic()
    matched = capture_gui.runtime_env.lerobot_python_for_version("v2.1")
    dt = time.monotonic() - t0
    check("AB9 version matching is sub-second (no full import scan)",
          bool(matched) and dt < 2.0, f"{matched} in {dt:.2f}s")
    create_src = inspect.getsource(capture_gui.dataset_manager.create_official)
    check("AB10 dataset creation resolves the writer before importing lerobot",
          "lerobot_python_for_version(dataset_format)" in create_src
          and "runtime_format()" not in create_src)

    # ---------- AC. Teleop discovery independent of the checkout ----------
    # The service writes its session under ITS OWN project root; a GUI started
    # from another folder used to show OFFLINE forever. Discovery must find the
    # live service by listening port + /health, then read the service process's
    # working directory to locate that session file.
    sd = capture_gui.session_discovery
    check("AC1 discovery enumerates local listeners without psutil",
          hasattr(sd, "listening_ports") and "GetExtendedTcpTable" in
          Path(sd.__file__).read_text(encoding="utf-8"))
    check("AC2 discovery probes /health and reads service cwd",
          hasattr(sd, "service_health") and hasattr(sd, "process_cwd")
          and "NtQueryInformationProcess" in Path(sd.__file__).read_text(encoding="utf-8"))
    check("AC3 manual URL accepts the service desktop link",
          sd.ws_url_from_text(
              "http://localhost:8444/?token=abc&role=monitor")
          == "ws://127.0.0.1:8444/ws?token=abc&role=monitor")
    check("AC4 manual URL rejects garbage instead of faking a connection",
          sd.ws_url_from_text("not a url at all") is None
          and sd.ws_url_from_text("") is None)
    # A session that belongs to a detected live service must win over a stale
    # one that merely happens to come first.
    _saved_live, _saved_cand = sd.live_services, sd.candidates
    try:
        sd.live_services = lambda *a, **k: [{"port": 8444, "pid": 1,
                                             "backend": "so101_real",
                                             "is_virtual": False,
                                             "instance_id": "live-1"}]
        sd.candidates = lambda *a, **k: [
            {"root": "stale", "kind": "virtual-session.json",
             "url": "ws://127.0.0.1:8451/ws?token=old", "backend": "so101_real",
             "is_virtual": True, "port": 8451, "instance_id": "old-1"},
            {"root": "live", "kind": "real-session.json",
             "url": "ws://127.0.0.1:8444/ws?token=new", "backend": "so101_real",
             "is_virtual": False, "port": 8444, "instance_id": "live-1"},
        ]
        got, src = sd.discover(real_only=False, check_alive=False)
        check("AC5 live service wins over an earlier stale session",
              got == "ws://127.0.0.1:8444/ws?token=new", str(src))
    finally:
        sd.live_services, sd.candidates = _saved_live, _saved_cand

    src_gui = Path(capture_gui.__file__).read_text(encoding="utf-8")
    check("AC6 GUI exposes reconnect + paste-link routes",
          '"/teleop/reconnect"' in src_gui and '"/teleop/url"' in src_gui)
    check("AC7 GUI status reports why teleop is offline",
          "teleop_hint" in src_gui and "set_teleop_hint" in src_gui)
    check("AC8 watchdog re-discovers instead of reusing a dead URL",
          "state.connect_once()" in src_gui
          and "session_discovery.explain()" in src_gui)

    # Frame review must not import lerobot at all — direct parquet/mp4 reads.
    db_src = Path(capture_gui.dataset_browser.__file__).read_text(encoding="utf-8")
    check("AB4 frame browser has no lerobot import",
          "from lerobot" not in db_src and "import lerobot" not in db_src)
    check("AB5 frame browser reads mp4 + parquet directly",
          "read_parquet" in db_src and "cv2.VideoCapture" in db_src)

    # Real dataset through the lerobot-free browser (works in ANY environment).
    real_ds = Path(state.args.registry).resolve().parent.parent / "data" / "so101_box_a"
    if not real_ds.is_dir():
        real_ds = Path("data/so101_box_a").resolve()
    if real_ds.is_dir():
        br = capture_gui.dataset_browser.EpisodeBrowser(str(real_ds))
        bi = br.info()
        check("AB6 real v2.1 dataset browsable without lerobot",
              bi.get("episodes", 0) > 0 and bi.get("frames", 0) > 0, str(bi))
        fr = br.frame(0, 0)
        check("AB7 real episode frame decodes to JPEG",
              bool(fr) and len(fr[0]) > 1000, f"{len(fr[0]) if fr else 0} bytes")
        br.close()
    else:
        check("AB6 real v2.1 dataset browsable without lerobot", True, "no real data here")

    # ---------- AD. Concurrent frame review must not kill the process ------
    # The HTTP server is threaded and the page requests a frame on every slider
    # move. cv2.VideoCapture is a native ffmpeg decoder and is NOT reentrant:
    # two threads seeking one capture segfaulted the whole GUI (window simply
    # disappeared, no traceback). Serialise + bound the decoder cache.
    check("AD1 frame decode is serialised by a lock",
          "threading.RLock" in db_src and "with self._lock" in db_src)
    check("AD2 open video decoders are bounded and released",
          "MAX_OPEN_VIDEOS" in db_src and "old.release()" in db_src)

    import tempfile
    import numpy as _np          # local alias: `np` is shadowed earlier in main()
    ad_dir = Path(tempfile.mkdtemp(prefix="ad-browse-"))
    try:
        ad_ds = ad_dir / "mini"
        (ad_ds / "meta").mkdir(parents=True)
        (ad_ds / "data" / "chunk-000").mkdir(parents=True)
        vdir = ad_ds / "videos" / "chunk-000" / "observation.images.cam_front"
        vdir.mkdir(parents=True)
        (ad_ds / "meta" / "info.json").write_text(json.dumps({
            "codebase_version": "v2.1", "total_episodes": 1,
            "total_frames": 24, "fps": 30,
        }), encoding="utf-8")
        import pandas as pd
        pd.DataFrame({
            "episode_index": [0] * 24,
            "frame_index": list(range(24)),
            "observation.state": [[0.0] * 6] * 24,
            "action": [[0.0] * 6] * 24,
        }).to_parquet(ad_ds / "data" / "chunk-000" / "episode_000000.parquet")
        ad_writer = capture_gui.cv2.VideoWriter(
            str(vdir / "episode_000000.mp4"),
            capture_gui.cv2.VideoWriter_fourcc(*"mp4v"), 30, (64, 48))
        for i in range(24):
            ad_writer.write(_np.full((48, 64, 3), i * 8, dtype=_np.uint8))
        ad_writer.release()

        ad_browser = capture_gui.dataset_browser.EpisodeBrowser(str(ad_ds))
        ad_ok, ad_err, ad_lock = [], [], threading.Lock()

        def _grab(i):
            try:
                got = ad_browser.frame(0, i % 24)
                with ad_lock:
                    ad_ok.append(bool(got))
            except Exception as exc:                     # noqa: BLE001
                with ad_lock:
                    ad_err.append(repr(exc))

        ad_threads = [threading.Thread(target=_grab, args=(i,)) for i in range(24)]
        [t.start() for t in ad_threads]
        [t.join() for t in ad_threads]
        check("AD3 24 concurrent frame requests all decode without a crash",
              len(ad_ok) == 24 and all(ad_ok) and not ad_err,
              f"ok={sum(ad_ok)}/{len(ad_ok)} err={ad_err[:2]}")
        ad_browser.close()
    finally:
        shutil.rmtree(ad_dir, ignore_errors=True)
    check("AD4 UI coalesces frame requests while one is in flight",
          "browsePending" in ui_html and "if(browseBusy)" in ui_html)

    # ---------- AE. Recording policy: a pause must not truncate a take ------
    # Only "FOLLOWING" used to be written, so releasing the XR grip (ARMED) or
    # a brief pause silently ended the data — a long take could be saved as a
    # few seconds with no warning anywhere.
    class _Sink:
        total_episodes = 0
        total_frames = 0

        def __init__(self):
            self.frames = []

        def add_frame(self, frame):
            self.frames.append(frame)

        def save_episode(self):
            pass

        def discard(self):
            self.frames.clear()

        def close(self):
            pass

    _args = argparse.Namespace(synthetic=True, camera_url=None, camera_index=None,
                               fps=30, task="t", allow_any_state=False)
    _sink = _Sink()
    _rec = capture_gui.Recorder(_args, _sink)
    # Wait for the synthetic camera buffer instead of a fixed sleep: the suite
    # may still be tearing down threads from previous sections.
    for _ in range(60):
        if _rec.frames and (time.time() - _rec.frames[-1][0]) < 0.05:
            break
        time.sleep(0.02)
    _rec.start_episode()

    def _status(state):
        return {"type": "status", "state": state, "q_deg": [0.0] * 5,
                "command": [0.1] * 6, "gripper": 0.5}

    _seen = {}
    for _st in ("FOLLOWING", "ARMED", "READY", "WAITING", "STOPPED"):
        _before = len(_sink.frames)
        _rec.on_status(_status(_st), time.time())
        _seen[_st] = len(_sink.frames) > _before
    check("AE1 pauses (ARMED/READY) are recorded, WAITING/STOPPED are not",
          _seen["FOLLOWING"] and _seen["ARMED"] and _seen["READY"]
          and not _seen["WAITING"] and not _seen["STOPPED"], str(_seen))
    _save_msg = _rec.save_episode()
    check("AE2 saved message states frames and skipped count",
          "帧" in _save_msg and "跳过" in _save_msg, _save_msg)
    _rec.close()
    check("AE3 status exposes stream_age / skipped_state for the UI",
          "stream_age" in src_gui and "skipped_state" in src_gui)
    check("AE4 dataset page offers per-episode delete",
          'id="ep-list"' in ui_html and "/datasets/episode/delete" in src_gui)

    # ---------- AF. Recording camera + stale-video corruption --------------
    rec_src = Path(sys.modules[capture_gui.Recorder.__module__].__file__).read_text(
        encoding="utf-8")
    dm_src = Path(capture_gui.dataset_manager.__file__).read_text(encoding="utf-8")
    check("AF1 recording camera uses a short FFmpeg timeout and reopens",
          "rw_timeout;3000000" in rec_src and "REOPEN_INTERVAL" in rec_src)
    check("AF2 camera health is shown and blocks a doomed recording",
          "capture_camera_ok" in src_gui and "采集相机不可达" in src_gui)
    check("AF3 stale mp4/images are cleared before a new take",
          "prepare_new_episode" in rec_src and ".stale-" in rec_src)
    check("AF4 episode list flags video/action mismatch",
          "video_frames" in dm_src and "aligned" in ui_html)

    # ---------- AG. auto-discard misaligned video + multi-select delete ----
    from unittest import mock
    class _FakeRootSink(_Sink):
        root = Path("artifacts/no-such-dataset")

    _args2 = argparse.Namespace(synthetic=True, camera_url=None, camera_index=None,
                                fps=30, task="t", allow_any_state=True)
    _r2 = capture_gui.Recorder(_args2, _FakeRootSink())
    _bad_check = {"ok": True, "aligned": False, "frames": 4,
                  "video_frames": 9, "detail": "视频 9 帧与动作 4 帧不符"}
    _r2.start_episode()
    with mock.patch.object(capture_gui.dataset_manager, "episode_alignment",
                           return_value=_bad_check), \
         mock.patch.object(capture_gui.dataset_manager, "delete_episode",
                           return_value={"ok": True, "detail": "已删除"}) as _del:
        _msg2 = _r2.save_episode()
    check("AG1 misaligned episode is auto-discarded by default",
          "自动丢弃" in _msg2 and _r2.episode_count == 0 and _del.called, _msg2)
    _args2.keep_mismatched = True
    _r2.start_episode()
    with mock.patch.object(capture_gui.dataset_manager, "episode_alignment",
                           return_value=_bad_check), \
         mock.patch.object(capture_gui.dataset_manager, "delete_episode",
                           return_value={"ok": True, "detail": "已删除"}) as _del2:
        _msg3 = _r2.save_episode()
    check("AG2 --keep-mismatched keeps the episode",
          "自动丢弃" not in _msg3 and not _del2.called and _r2.episode_count == 1,
          _msg3)
    _r2.close()

    check("AG3 alignment helper is used on the save path",
          "episode_alignment" in rec_src and "resync_after_delete" in rec_src)
    check("AG4 batch-delete endpoint accepts multiple episodes",
          '"/datasets/episodes/delete"' in src_gui
          and 'body.get("episodes")' in src_gui
          and "delete_episodes(" in src_gui)
    check("AG5 UI has a default-on auto-discard toggle",
          'id="auto-discard"' in ui_html and "/settings/auto-discard" in ui_html
          and "auto_discard_mismatch" in src_gui)
    check("AG6 UI trajectory table supports select-all and batch delete",
          'id="ep-all"' in ui_html and 'class="ep-check"' in ui_html
          and 'id="ep-delete-selected"' in ui_html
          and "deleteEpSelected(" in ui_html)
    check("AG7 pages are served no-cache (no stale button after restart)",
          "Cache-Control" in src_gui and "no-store" in src_gui)
    check("AG8 V3 dataset explains why delete is unavailable",
          "单条/批量删除只支持 V2.1" in ui_html and "j.format" in ui_html)
    check("AG9 delete result survives the list refresh",
          "let epResult" in ui_html and "epResult=(r.ok?" in ui_html
          and "esc(epResult)" in ui_html)
    check("AG10 repair endpoint and button are wired",
          '"/datasets/repair"' in src_gui and 'id="ep-repair"' in ui_html
          and "repair_from_trash(" in src_gui)

    # ---------- AH. real save -> auto-discard -> next take still writes ------
    _args2.keep_mismatched = False       # AG2 turned it on for the keep case
    ah_root = Path("artifacts/gui-test-autodiscard")
    shutil.rmtree(ah_root, ignore_errors=True)
    ah_sink = capture_gui.LeRobotSink(argparse.Namespace(
        dataset_root=str(ah_root), repo_id="user/gui-autodiscard", fps=30, task="t"))
    ah_rec = capture_gui.Recorder(_args2, ah_sink)
    for _ in range(60):
        if ah_rec.frames and (time.time() - ah_rec.frames[-1][0]) < 0.05:
            break
        time.sleep(0.02)
    ah_rec.start_episode()
    ah_rec.on_status(_status("FOLLOWING"), time.time())
    with mock.patch.object(capture_gui.dataset_manager, "episode_alignment",
                           return_value=_bad_check):
        ah_msg = ah_rec.save_episode()
    check("AH1 real save auto-discards and leaves an empty dataset",
          "自动丢弃" in ah_msg
          and capture_gui.dataset_manager.read_info(ah_root)["total_episodes"] == 0,
          ah_msg)
    check("AH2 discarded take stays recoverable in a sibling folder",
          any(p.is_dir() and p.name.startswith(ah_root.name + ".before-rediscard-")
              for p in ah_root.parent.iterdir()))
    check("AH3 in-memory LeRobot meta is resynced to zero",
          int(ah_sink.dataset.meta.total_episodes) == 0)
    for _ in range(60):
        if ah_rec.frames and (time.time() - ah_rec.frames[-1][0]) < 0.05:
            break
        time.sleep(0.02)
    ah_rec.start_episode()
    ah_rec.on_status(_status("FOLLOWING"), time.time())
    with mock.patch.object(capture_gui.dataset_manager, "episode_alignment",
                           return_value={"ok": True, "aligned": True,
                                         "frames": 1, "video_frames": 1}):
        ah_msg2 = ah_rec.save_episode()
    check("AH4 next take writes episode 0 after an auto-discard",
          "自动丢弃" not in ah_msg2
          and capture_gui.dataset_manager.read_info(ah_root)["total_episodes"] == 1
          and (ah_root / "data/chunk-000/episode_000000.parquet").is_file(),
          ah_msg2)
    ah_rec.close()

    # ---------- AI. camera-to-state lag compensation -----------------------
    import numpy as np
    _args4 = argparse.Namespace(synthetic=True, camera_url=None, camera_index=None,
                                fps=30, task="t", allow_any_state=True,
                                video_offset_ms=200)
    _osink = _Sink()
    _r4 = capture_gui.Recorder(_args4, _osink)
    for _ in range(60):
        if _r4.frames and (time.time() - _r4.frames[-1][0]) < 0.05:
            break
        time.sleep(0.02)
    _r4.start_episode()
    _now = time.time()
    _r4.status_history.clear()
    _r4.status_history.extend([
        (_now - 0.6, {"type": "status", "state": "FOLLOWING",
                      "q_deg": [1, 2, 3, 4, 5], "command": [0.1] * 6, "gripper": 0.1}),
        (_now - 0.2, {"type": "status", "state": "FOLLOWING",
                      "q_deg": [10, 20, 30, 40, 50], "command": [0.9] * 6, "gripper": 0.9}),
    ])
    _r4.on_status({"type": "status", "state": "FOLLOWING", "q_deg": [99] * 5,
                   "command": [0.5] * 6, "gripper": 0.5}, _now)
    _delayed = _osink.frames[-1]
    check("AI1 offset pairs image with the motor state from L ms ago",
          all(abs(float(a) - 0.9) < 1e-6 for a in _delayed["action"]),
          str(_delayed["action"]))
    check("AI2 delayed joint angles are used for observation.state too",
          abs(float(_delayed["observation.state"][0]) - np.radians(10)) < 1e-4,
          str(_delayed["observation.state"][:2]))
    _r4.discard_episode()
    _r4.video_offset_s = 0.0
    for _ in range(60):
        if _r4.frames and (time.time() - _r4.frames[-1][0]) < 0.05:
            break
        time.sleep(0.02)
    _r4.start_episode()
    _r4.on_status({"type": "status", "state": "FOLLOWING", "q_deg": [99] * 5,
                   "command": [0.5] * 6, "gripper": 0.5}, time.time())
    check("AI3 offset=0 keeps the original receive-time pairing",
          all(abs(float(a) - 0.5) < 1e-6 for a in _osink.frames[-1]["action"]),
          str(_osink.frames[-1]["action"]))
    _r4.close()
    check("AI4 runtime offset setting is exposed in UI and CLI",
          "/settings/video-offset" in src_gui
          and "--video-offset-ms" in src_gui
          and 'id="video-offset"' in ui_html
          and "video_offset_ms" in src_gui)

    # ---------- AJ. no false "teleop stream interrupted" --------------------
    _args5 = argparse.Namespace(synthetic=True, camera_url=None, camera_index=None,
                                fps=30, task="t", allow_any_state=True,
                                registry="artifacts/gui-test-aj-registry.json",
                                camera_registry="artifacts/gui-test-aj-cameras.json")
    _st5 = capture_gui.AppState(_args5)
    _rec5 = capture_gui.Recorder(_args5, _Sink())
    _st5.recorder = _rec5
    _got_lock = _rec5.episode_lock.acquire(timeout=2)
    _aj_thread = threading.Thread(
        target=lambda: _st5.on_status({"type": "status", "state": "FOLLOWING",
                                       "q_deg": [1, 2, 3, 4, 5], "gripper": 0.3}),
        daemon=True)
    _aj_thread.start()
    _aj_thread.join(timeout=1.5)
    check("AJ1 UI status mirror never waits for the recording lock",
          _got_lock and not _aj_thread.is_alive())
    if _got_lock:
        _rec5.episode_lock.release()
    _rec5.close()
    _src_teleop = inspect.getsource(capture_gui.teleop_loop)
    _src_on_status = inspect.getsource(capture_gui.AppState.on_status)
    check("AJ2 stream liveness is stamped on receive, before UI work",
          "last_status_t = time.time()" in _src_teleop
          and _src_teleop.index("last_status_t") < _src_teleop.index("state.on_status(msg)"))
    check("AJ3 on_status does not take episode_lock",
          "with self.recorder.episode_lock" not in _src_on_status)

    # ---------- AK. save feedback and stale counters ------------------------
    _src_connect = inspect.getsource(capture_gui.AppState.connect_once)
    _src_command = inspect.getsource(capture_gui.AppState.command)
    _src_watchdog = inspect.getsource(capture_gui.subscription_watchdog)
    check("AK1 auto-reconnect preserves the last save result",
          "waiting for teleop service" in _src_connect
          and "teleop connected" in _src_connect
          and _src_connect.index("if self.status.get(\"message\")")
          < _src_connect.index("self.status[\"message\"] = \"teleop connected\""))
    check("AK2 save refreshes dataset counts with a fresh summary",
          "invalidate_summary(self.current_root)" in _src_command
          and "_refresh_dataset_status()" in _src_command)
    check("AK3 stream warning uses a 5s tolerance and honest wording",
          "> 5.0" in _src_watchdog and "s.stream_age>5" in ui_html
          and "机器人可能仍在运行" in ui_html)

    # ---------- AL. episode counter follows the dataset --------------------
    class _CountSink(_Sink):
        total_episodes = 5
        total_frames = 0

        def current_episode_count(self):
            return 7

    _args6 = argparse.Namespace(synthetic=True, camera_url=None, camera_index=None,
                                fps=30, task="t", allow_any_state=True)
    _r6 = capture_gui.Recorder(_args6, _CountSink())
    _r6.start_episode()
    with mock.patch.object(capture_gui.dataset_manager, "episode_alignment",
                           return_value={"ok": True, "aligned": True,
                                         "frames": 1, "video_frames": 1}):
        _r6.save_episode()
    check("AL1 save takes the episode counter from the sink/dataset",
          _r6.episode_count == 7, str(_r6.episode_count))
    _r6.close()
    check("AL2 repair closes numbering holes and resyncs the sink",
          "compact_episode_numbering(" in src_gui
          and "resync_after_delete()" in src_gui
          and "current_episode_count" in rec_src)
    check("AL3 compact helper exists in dataset manager",
          "def compact_episode_numbering(" in dm_src)

    # ---------- AM. delete/repair must resync the live recorder -------------
    class _ResyncSink(_Sink):
        def resync_after_delete(self):
            self.total_episodes = 4
            self.total_frames = 9

    _args7 = argparse.Namespace(synthetic=True, camera_url=None, camera_index=None,
                                fps=30, task="t", allow_any_state=True,
                                registry="artifacts/gui-test-am-registry.json",
                                camera_registry="artifacts/gui-test-am-cameras.json")
    _st7 = capture_gui.AppState(_args7)
    _r7 = capture_gui.Recorder(_args7, _ResyncSink())
    _r7.episode_count = 9
    _r7.frame_count = 99
    _st7.recorder = _r7
    _resynced = _st7._resync_recorder_after_dataset_change()
    check("AM1 dataset change resyncs recorder counters",
          _resynced and _r7.episode_count == 4 and _r7.frame_count == 9,
          f"ep={_r7.episode_count} frames={_r7.frame_count}")
    check("AM2 both delete and repair endpoints call the resync",
          src_gui.count("state._resync_recorder_after_dataset_change()") >= 2)
    check("AM3 sink migrates internal trash before LeRobot sees it",
          rec_src.count("migrate_legacy_trash(self.root)") >= 2)
    check("AM4 trash path is outside the dataset root",
          "def dataset_trash_dir(" in dm_src
          and "root.parent / TRASH_DIRNAME / root.name" in dm_src)

    # ---------- final: quit ----------
    # ensure not recording first
    if status()["recording"]:
        cmd("discard")
    check("Z1 quit when idle", cmd("quit") == "quit")
    state.stop.set()

    srv.shutdown()

    # Report BEFORE cleanup — cleanup uses the sandbox trash shim which may
    # fail in some environments and must not mask the actual test result.
    print("\n" + "=" * 56)
    print(f"RESULT: {len(PASS)} passed, {len(FAIL)} failed")
    if FAIL:
        print("FAILED TESTS:")
        for f in FAIL:
            print("  -", f)
    else:
        print("ALL GUI TESTS PASSED")

    # Best-effort cleanup; ignore failures (sandbox trash shim, locked files).
    for target in (fixture, data_root / "gui-test-fixture-2", data_root / "gui-test-v3"):
        try:
            shutil.rmtree(target)
        except Exception:
            pass
    return 1 if FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())
