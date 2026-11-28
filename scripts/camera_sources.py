"""Camera source registry + local camera discovery for the ACT capture GUI.

Design follows open-source conventions instead of inventing a new model:

* LeRobot's ``lerobot-find-cameras`` / ``--robot.cameras`` dict: cameras are
  named by POSITION (top/wrist/front), a source has a type (local/network) and
  an address (index or path / URL). OpenCV indices are known to be unstable
  across reboots, so we keep a stable short id in our own registry and let the
  user rebind a source if an index moved.
* SO-101 Robotic Arm Lab's browser UI: auto-detect every attached USB camera,
  show all feeds as live MJPEG, allow swapping labels.
* MJPEG ``multipart/x-mixed-replace`` (one URL per camera, served by our own
  HTTP handler) — the browser renders each feed in an ``<img>`` with zero JS
  decoding, so multi-camera costs no extra client-side CPU.

Scope: this module only manages SOURCES (discovery, persistence, address
resolution). It never touches a robot, a dataset, or the recording schema.

Note on capture: the ACT training schema intentionally has ONE image key
(``observation.images.cam_front``). Multiple sources are for live preview and
for choosing WHICH source feeds that single capture key — writing N cameras
would change every downstream training/deployment tensor and is out of scope.
"""
import json
import os
import re
import time
from pathlib import Path

try:
    from scripts import runtime_env
except ImportError:  # direct execution from scripts/
    import runtime_env

ROOT = Path(__file__).resolve().parents[1]
REGISTRY_VERSION = 1
# Overridable with SO101_CONFIG_DIR so a shared read-only checkout still works.
DEFAULT_REGISTRY = runtime_env.config_file("cameras.json")

# A short, filesystem/URL-safe id. User-facing name is separate (position).
_ID_RE = re.compile(r"^[A-Za-z0-9._-]{1,40}$")
_URL_SCHEMES = ("http://", "https://", "rtsp://", "rtmp://")


class CameraError(RuntimeError):
    """User-facing camera configuration problem."""


def validate_name(name):
    name = (name or "").strip()
    if not name:
        raise CameraError("相机名称不能为空")
    if not _ID_RE.match(name):
        raise CameraError("相机名称只能含字母/数字/点/下划线/短横线（≤40 字符）")
    return name


def validate_address(kind, address):
    """Validate/normalise a source address. Returns the normalised string."""
    address = str(address or "").strip()
    if kind == "local":
        if not address:
            raise CameraError("本地相机需要索引（如 0）或设备路径（如 /dev/video0）")
        # Pure integer index, or an OS device path. Never a URL.
        if not address.isdigit() and not address.startswith("/dev/"):
            raise CameraError(f"本地相机地址无效：{address}（应为数字索引或 /dev/ 路径）")
        return address
    if kind == "network":
        if not address.lower().startswith(_URL_SCHEMES):
            raise CameraError(
                "网络相机地址需是 http(s)://、rtsp:// 或 rtmp:// 开头的推流地址")
        return address
    raise CameraError(f"未知的相机类型：{kind}（应为 local 或 network）")


def source_address(source):
    """Resolve a source to what cv2.VideoCapture accepts (int index or str)."""
    addr = str(source.get("address", "")).strip()
    if source.get("kind") == "local" and addr.isdigit():
        return int(addr)
    return addr


def discover_local_cameras(max_index=8, read_timeout=1.0, cv2_module=None):
    """Probe local camera indices and return the ones that really yield frames.

    Mirrors LeRobot's ``find-cameras``: opening an index is not enough (some
    drivers report isOpened() but never deliver a frame), so we require one
    successful read. On Windows we force the DirectShow backend — OpenCV's
    default MSMF backend is a common source of hangs/blank frames. Each probe
    is time-boxed via a daemon thread so a wedged driver can't freeze the GUI.
    """
    import threading as _threading

    cv2 = cv2_module
    if cv2 is None:
        import cv2 as _cv2
        cv2 = _cv2

    backend = (cv2.CAP_DSHOW if os.name == "nt" and hasattr(cv2, "CAP_DSHOW")
               else cv2.CAP_ANY)

    def probe_one(idx, out):
        cap = None
        try:
            cap = cv2.VideoCapture(idx, backend)
            if not cap.isOpened():
                return
            try:
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            except Exception:
                pass
            ok, frame = cap.read()
            if not ok or frame is None:
                return
            h, w = frame.shape[:2]
            fps = 0.0
            try:
                fps = float(cap.get(cv2.CAP_PROP_FPS) or 0.0)
            except Exception:
                pass
            try:
                bname = cap.getBackendName()
            except Exception:
                bname = "opencv"
            out.append({"index": idx, "address": str(idx), "kind": "local",
                        "width": int(w), "height": int(h), "fps": round(fps, 1),
                        "backend": str(bname)})
        except Exception:
            return
        finally:
            if cap is not None:
                try:
                    cap.release()
                except Exception:
                    pass

    found = []
    threads = []
    for i in range(max(0, int(max_index))):
        box = []
        t = _threading.Thread(target=probe_one, args=(i, box), daemon=True)
        t.start()
        threads.append((t, box))
    deadline = time.monotonic() + max(0.2, float(read_timeout)) * max_index
    for t, box in threads:
        remaining = max(0.0, deadline - time.monotonic())
        t.join(timeout=remaining)
        found.extend(box)
    found.sort(key=lambda d: d["index"])
    return found


def probe_source(source, cv2_module=None, seconds=1.0):
    """Check one configured source can deliver frames. Returns (ok, detail)."""
    cv2 = cv2_module
    if cv2 is None:
        import cv2 as _cv2
        cv2 = _cv2
    import threading as _threading

    result = {}

    def run():
        cap = None
        try:
            backend = (cv2.CAP_DSHOW if os.name == "nt" and hasattr(cv2, "CAP_DSHOW")
                       and source.get("kind") == "local" else cv2.CAP_ANY)
            cap = cv2.VideoCapture(source_address(source), backend)
            if not cap.isOpened():
                result["ok"] = False
                result["detail"] = "打不开视频源"
                return
            try:
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            except Exception:
                pass
            ok, frame = cap.read()
            if ok and frame is not None:
                h, w = frame.shape[:2]
                result["ok"] = True
                result["detail"] = f"{w}x{h} 正常"
            else:
                result["ok"] = False
                result["detail"] = "打开但读不到画面"
        except Exception as exc:
            result["ok"] = False
            result["detail"] = f"{type(exc).__name__}: {exc}"
        finally:
            if cap is not None:
                try:
                    cap.release()
                except Exception:
                    pass

    t = _threading.Thread(target=run, daemon=True)
    t.start()
    t.join(timeout=max(0.2, float(seconds)))
    if t.is_alive() or not result:
        return False, "探测超时（视频源无响应）"
    return bool(result.get("ok")), str(result.get("detail", ""))


class CameraRegistry:
    """Tiny JSON registry: {"version", "capture_id", "sources": [...]}.

    Kept deliberately parallel to DatasetRegistry so users get the same
    "last used config survives a restart" behaviour for cameras.
    """

    def __init__(self, path=None):
        self.path = Path(path) if path else DEFAULT_REGISTRY
        if not self.path.is_absolute():
            self.path = ROOT / self.path
        self._data = self._load()

    def _load(self):
        if self.path.is_file():
            try:
                data = json.loads(self.path.read_text(encoding="utf-8"))
                if isinstance(data, dict) and isinstance(data.get("sources"), list):
                    data.setdefault("capture_id", None)
                    return data
            except (OSError, json.JSONDecodeError):
                pass
        return {"version": REGISTRY_VERSION, "capture_id": None, "sources": []}

    def save(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(self._data, ensure_ascii=False, indent=2),
                       encoding="utf-8")
        os.replace(tmp, self.path)

    @property
    def sources(self):
        return [dict(s) for s in self._data.get("sources") or []]

    @property
    def capture_id(self):
        return self._data.get("capture_id")

    def set_capture(self, source_id):
        if source_id is not None and self.get(source_id) is None:
            raise CameraError(f"没有这个相机源：{source_id}")
        self._data["capture_id"] = source_id
        self.save()
        return self.capture_source()

    def get(self, source_id):
        sid = str(source_id or "")
        for s in self._data.get("sources") or []:
            if str(s.get("id")) == sid:
                return dict(s)
        return None

    def capture_source(self):
        """Source that feeds observation.images.cam_front; falls back to first."""
        cap = self.get(self.capture_id)
        if cap:
            return cap
        sources = self._data.get("sources") or []
        return dict(sources[0]) if sources else None

    def _new_id(self, kind):
        prefix = "local" if kind == "local" else "net"
        used = {str(s.get("id")) for s in self._data.get("sources") or []}
        n = 1
        while f"{prefix}-{n}" in used:
            n += 1
        return f"{prefix}-{n}"

    def add(self, kind, address, name=None, enabled=True):
        kind = (kind or "").strip().lower()
        address = validate_address(kind, address)
        # De-duplicate: same kind+address is the same physical source.
        for s in self._data.get("sources") or []:
            if s.get("kind") == kind and str(s.get("address")) == address:
                return dict(s)
        sid = self._new_id(kind)
        entry = {"id": sid, "name": validate_name(name or sid),
                 "kind": kind, "address": address, "enabled": bool(enabled)}
        self._data.setdefault("sources", []).append(entry)
        if self.capture_id is None:
            self._data["capture_id"] = sid
        self.save()
        return dict(entry)

    def remove(self, source_id):
        sid = str(source_id or "")
        before = len(self._data.get("sources") or [])
        self._data["sources"] = [s for s in (self._data.get("sources") or [])
                                 if str(s.get("id")) != sid]
        if len(self._data["sources"]) == before:
            raise CameraError(f"没有这个相机源：{sid}")
        if self.capture_id == sid:
            rest = self._data["sources"]
            self._data["capture_id"] = str(rest[0]["id"]) if rest else None
        self.save()

    def set_enabled(self, source_id, enabled):
        s = self.get(source_id)
        if s is None:
            raise CameraError(f"没有这个相机源：{source_id}")
        for entry in self._data.get("sources") or []:
            if str(entry.get("id")) == str(source_id):
                entry["enabled"] = bool(enabled)
        self.save()
        return self.get(source_id)

    def rename(self, source_id, name):
        name = validate_name(name)
        for entry in self._data.get("sources") or []:
            if str(entry.get("id")) == str(source_id):
                entry["name"] = name
                break
        else:
            raise CameraError(f"没有这个相机源：{source_id}")
        self.save()
        return self.get(source_id)

    def ensure_default(self, camera_url=None):
        """Seed a network source from the legacy --camera-url on first run.

        Keeps old launches (which only had --camera-url) working unchanged,
        while giving new users an empty registry they can populate via the UI.
        """
        if self.sources or not camera_url:
            return None
        return self.add("network", camera_url, name="cam_front")

    def summary(self):
        cap_id = self.capture_id
        return {"capture_id": cap_id,
                "sources": [dict(s, is_capture=(str(s.get("id")) == cap_id))
                            for s in self.sources]}
