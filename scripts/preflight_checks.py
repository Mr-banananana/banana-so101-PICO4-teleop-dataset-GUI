"""Structured, reusable preflight checks for the capture GUI.

Each check returns a dict: {id, name, ok, detail, fixable, fix}.
No print, no sys.exit — pure functions so both GUI and CLI can consume them.

Checks (all read-only unless a fix is explicitly invoked):
  phone_reachable  — phone HTTP API responds
  phone_stream     — MJPEG stream active
  phone_fps        — stream decodable at >= 20 fps
  lerobot          — correct lerobot importable (v2.1/v3)
  teleop_service   — real teleop service live on COM arm
  teleop_following — PICO authorized (state FOLLOWING)
  motors           — six servo IDs respond on the arm's serial port
  dataset_dir      — output dir writable / not already finalized
  calibration      — official replay calibration file present

Fix actions (explicit, user-triggered only):
  fix_phone_stream — POST /api/stream/start on phone
"""
import json
import os
import time
import urllib.request
from pathlib import Path

os.environ.setdefault("HF_HUB_OFFLINE", "1")

PHONE_STATUS_SUFFIX = "/api/status"
PHONE_STREAM_START_SUFFIX = "/api/stream/start"
TELEOP_HEALTH_CANDIDATES = [f"http://127.0.0.1:{p}/health" for p in (8443, 8444, 8445)]
CALIBRATION_DIR = Path.home() / ".cache/huggingface/lerobot/calibration/robots/so_follower"


def _result(cid, name, ok, detail, fixable=False, fix=""):
    return {"id": cid, "name": name, "ok": bool(ok), "detail": str(detail),
            "fixable": fixable, "fix": fix}


def _phone_status(camera_url, timeout=2):
    api = camera_url.replace("/stream", PHONE_STATUS_SUFFIX)
    with urllib.request.urlopen(api, timeout=timeout) as r:
        return json.loads(r.read())


def check_phone_reachable(camera_url):
    try:
        st = _phone_status(camera_url)
        battery = st.get("battery", {})
        detail = f"reachable, battery={battery.get('level')}% charging={battery.get('isCharging')}"
        return _result("phone_reachable", "手机可达", True, detail)
    except Exception as exc:
        return _result("phone_reachable", "手机可达", False,
                       f"{type(exc).__name__}: {exc}; run find_phone to check IP",
                       fixable=False)


def check_phone_stream(camera_url):
    try:
        st = _phone_status(camera_url)
        active = st.get("streaming", {}).get("isActive", False)
        return _result("phone_stream", "手机推流", active,
                       f"isActive={active}, camera={st.get('camera')}",
                       fixable=not active, fix="fix_phone_stream")
    except Exception as exc:
        return _result("phone_stream", "手机推流", False, f"{type(exc).__name__}",
                       fixable=False)


def check_phone_fps(camera_url, min_fps=20):
    import cv2
    cap = None
    try:
        cap = cv2.VideoCapture(camera_url)
        cap.set(cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 3000)
        cap.set(cv2.CAP_PROP_READ_TIMEOUT_MSEC, 2000)
        stamps = []
        t0 = time.monotonic()
        for _ in range(40):
            if time.monotonic() - t0 > 6:  # hard cap: never hang the GUI
                break
            ok, _ = cap.read()
            if ok:
                stamps.append(time.monotonic())
        if len(stamps) < 2:
            return _result("phone_fps", "画面帧率", False, f"only {len(stamps)} frames decoded")
        fps = (len(stamps) - 1) / (stamps[-1] - stamps[0])
        return _result("phone_fps", "画面帧率", fps >= min_fps,
                       f"{fps:.1f} fps (min {min_fps})")
    except Exception as exc:
        return _result("phone_fps", "画面帧率", False, f"{type(exc).__name__}: {exc}")
    finally:
        if cap is not None:
            cap.release()


def check_lerobot():
    try:
        import lerobot
        from lerobot.datasets.lerobot_dataset import CODEBASE_VERSION
        return _result("lerobot", "LeRobot 环境", True,
                       f"v{lerobot.__version__}, dataset {CODEBASE_VERSION}")
    except Exception as exc:
        return _result("lerobot", "LeRobot 环境", False, f"{type(exc).__name__}: {exc}")


def _health_urls():
    """Fixed default ports + every port found in a session file."""
    urls = list(TELEOP_HEALTH_CANDIDATES)
    try:
        try:
            from scripts import session_discovery as sd
        except ImportError:
            import session_discovery as sd
        for c in sd.candidates():
            port = c.get("port")
            if port:
                u = f"http://127.0.0.1:{port}/health"
                if u not in urls:
                    urls.append(u)
    except Exception:
        pass
    return urls


def check_teleop_service():
    for url in _health_urls():
        try:
            with urllib.request.urlopen(url, timeout=1.5) as r:
                h = json.loads(r.read())
            backend = h.get("backend", "?")
            virtual = h.get("is_virtual", None)
            state = h.get("state", "?")
            ok = backend == "so101_real" and virtual is False
            detail = f"{url} backend={backend} virtual={virtual} state={state}"
            return _result("teleop_service", "真机服务", ok, detail,
                           fixable=False, fix="启动「PICO真机遥操作.cmd」，或在前置检查页点「立即重连」")
        except Exception:
            continue
    return _result("teleop_service", "真机服务", False,
                   f"所有候选端口均无响应（{', '.join(u.split('/')[2] for u in _health_urls())}）；"
                   "服务窗口可能已关闭，或串口被其它程序占用",
                   fixable=False,
                   fix="启动「PICO真机遥操作.cmd」；服务后来启动的话 GUI 会自动重连")


def check_teleop_following():
    for url in _health_urls():
        try:
            with urllib.request.urlopen(url, timeout=1.5) as r:
                h = json.loads(r.read())
            if h.get("backend") != "so101_real" or h.get("is_virtual"):
                continue
            state = h.get("state", "?")
            ok = state == "FOLLOWING"
            return _result("teleop_following", "PICO 授权", ok, f"state={state}",
                           fixable=False, fix="put on PICO, press A to authorize")
        except Exception:
            continue
    return _result("teleop_following", "PICO 授权", False, "no real service",
                   fixable=False, fix="start service first, then PICO press A")


def check_motors(timeout=3):
    """Read-only six-servo probe. Uses the project's own hardware check."""
    try:
        import sys
        root = Path(__file__).resolve().parents[1]
        if str(root) not in sys.path:
            sys.path.insert(0, str(root))
        from scripts.pico_hardware_check import discover_motor_bus
        found = discover_motor_bus()
        ids = found["report"]["responding_ids"]
        port = getattr(found.get("port"), "device", found.get("port")) or "?"
        return _result("motors", "六轴电机", ids == [1, 2, 3, 4, 5, 6],
                       f"{port} IDs={ids}")
    except Exception as exc:
        return _result("motors", "六轴电机", False, f"{type(exc).__name__}: {exc}")


def check_dataset_dir(root, require_empty=True):
    """Check the recording target folder.

    The recorder now supports RESUME (append episodes to an existing dataset),
    so an existing valid LeRobot dataset is a GOOD state, not a failure. Only
    a non-empty folder that is *not* a dataset, or an incompatible schema /
    version, is a real problem.
    """
    try:
        p = Path(root)
        if not p.exists():
            return _result("dataset_dir", "数据集目录", True,
                           f"将新建数据集 {root}")
        info_file = p / "meta/info.json"
        if info_file.is_file():
            try:
                info = json.loads(info_file.read_text(encoding="utf-8"))
                try:
                    from scripts.act_features import OBS_SIZE, feature_mismatch
                except ImportError:
                    from act_features import OBS_SIZE, feature_mismatch
                try:
                    from lerobot.datasets.lerobot_dataset import CODEBASE_VERSION as expected_version
                except Exception:
                    expected_version = "v2.1"
                problems = feature_mismatch(info.get("features") or {}, OBS_SIZE)
                episodes = int(info.get("total_episodes") or 0)
                version = info.get("codebase_version", "?")
                if problems:
                    return _result("dataset_dir", "数据集目录", False,
                                   f"schema 不兼容：{'; '.join(problems)}",
                                   fixable=False, fix="在「数据集」页新建一个数据集")
                if version != expected_version:
                    return _result("dataset_dir", "数据集目录", False,
                                   f"数据集版本 {version} 与训练环境 {expected_version} 不一致",
                                   fixable=False, fix="在「数据集」页新建一个数据集")
                return _result("dataset_dir", "数据集目录", True,
                               f"已有 {episodes} 条，本次将追加录制（不会覆盖）")
            except Exception as exc:
                return _result("dataset_dir", "数据集目录", False,
                               f"info.json 读取失败：{type(exc).__name__}: {exc}",
                               fixable=False, fix="在「数据集」页新建一个数据集")
        entries = list(p.iterdir())
        if not entries:
            return _result("dataset_dir", "数据集目录", True,
                           f"空目录，将清理后新建数据集 {root}")
        return _result("dataset_dir", "数据集目录", False,
                       f"{root} 已存在且非空（{len(entries)} 项），但不是 LeRobot 数据集",
                       fixable=False,
                       fix=f"在「数据集」页换一个名称，或移走该目录里的文件")
    except Exception as exc:
        return _result("dataset_dir", "数据集目录", False, f"{type(exc).__name__}: {exc}")


def check_calibration(robot_id="so101_replay"):
    f = CALIBRATION_DIR / f"{robot_id}.json"
    return _result("calibration", "回放标定", f.is_file(),
                   str(f) if f.is_file() else f"missing {f}",
                   fixable=False, fix="see 真机回放操作指南.md step 3")


def _with_timeout(fn, args, seconds, fallback):
    """Run a check in a daemon thread with a hard timeout. Uses a raw thread +
    Event (NOT ThreadPoolExecutor): its context manager joins threads on exit,
    which would re-introduce the hang we are trying to bound."""
    import threading
    box = {}
    def _run():
        try:
            box["r"] = fn(*args)
        except Exception as exc:
            box["r"] = _result(fallback[0], fallback[1], False,
                               f"{type(exc).__name__}: {exc}")
    t = threading.Thread(target=_run, daemon=True)
    t.start()
    t.join(timeout=seconds)
    if "r" in box:
        return box["r"]
    return _result(fallback[0], fallback[1], False, f"timeout after {seconds}s")


def run_all(camera_url, dataset_root, include_motors=True):
    # Probe phone reachability first — if dead, skip the two slow stream checks.
    phone_ok = check_phone_reachable(camera_url)
    skip = not phone_ok["ok"]
    checks = [
        (lambda: phone_ok, (), 1, ("phone_reachable", "手机可达")),
        (check_phone_stream, (camera_url,), 3, ("phone_stream", "手机推流")),
        (check_phone_fps, (camera_url,), 5, ("phone_fps", "画面帧率")),
        (check_lerobot, (), 10, ("lerobot", "LeRobot 环境")),
        (check_teleop_service, (), 3, ("teleop_service", "真机服务")),
        (check_teleop_following, (), 3, ("teleop_following", "PICO 授权")),
        (check_dataset_dir, (dataset_root,), 3, ("dataset_dir", "数据集目录")),
        (check_calibration, (), 3, ("calibration", "回放标定")),
    ]
    if skip:
        # Replace the two phone-stream checks with instant failures.
        stream_fb = _result("phone_stream", "手机推流", False, "skipped: phone unreachable")
        fps_fb = _result("phone_fps", "画面帧率", False, "skipped: phone unreachable")
        checks[1] = (lambda: stream_fb, (), 1, ("phone_stream", "手机推流"))
        checks[2] = (lambda: fps_fb, (), 1, ("phone_fps", "画面帧率"))
    if include_motors:
        checks.insert(5, (check_motors, (), 8, ("motors", "六轴电机")))

    # Each check is bounded by its own timeout via a daemon thread; sequence
    # them so a phone probe and motor probe never contend for the same port.
    results = [_with_timeout(fn, args, secs, fb) for fn, args, secs, fb in checks]

    critical = {"phone_reachable", "phone_stream", "phone_fps", "lerobot", "dataset_dir"}
    ready = all(r["ok"] for r in results if r["id"] in critical)
    return {"results": results, "ready": ready,
            "ts": time.strftime("%H:%M:%S")}


def fix_phone_stream(camera_url):
    api = camera_url.replace("/stream", PHONE_STREAM_START_SUFFIX)
    try:
        req = urllib.request.Request(api, method="POST",
                                     headers={"X-Requested-With": "XMLHttpRequest"})
        with urllib.request.urlopen(req, timeout=8) as r:
            data = json.loads(r.read())
        return {"ok": bool(data.get("success")), "detail": str(data)}
    except Exception as exc:
        return {"ok": False, "detail": f"{type(exc).__name__}: {exc}"}


def main():
    import argparse
    import os
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--camera-url", default=os.environ.get("SO101_CAMERA_URL", ""),
                    help="MJPEG/RTSP camera URL (or set SO101_CAMERA_URL)")
    ap.add_argument("--dataset-root",
                    default=os.environ.get("SO101_DATASET_ROOT", "data/dataset"))
    ap.add_argument("--no-motors", action="store_true")
    args = ap.parse_args()
    r = run_all(args.camera_url, args.dataset_root, include_motors=not args.no_motors)
    for x in r["results"]:
        mark = "PASS" if x["ok"] else "FAIL"
        print(f"[{mark}] {x['name']}: {x['detail']}")
    print(f"\nREADY={r['ready']}")
    return 0 if r["ready"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
