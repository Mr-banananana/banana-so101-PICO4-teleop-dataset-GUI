"""Tests for camera_sources: discovery, registry, address resolution.

No real cameras required — discovery/probe accept an injectable fake cv2 so
the logic is verified deterministically. Run:
  python -m scripts.test_camera_sources
"""
import json
import sys
import time
from pathlib import Path

sys.argv = ["test"]
from scripts import camera_sources as cs

PASS, FAIL = [], []


def check(name, cond, detail=""):
    (PASS if cond else FAIL).append(name)
    print(f"[{'PASS' if cond else 'FAIL'}] {name}" + (f" — {detail}" if detail else ""))


def expect_error(name, fn, exc=cs.CameraError):
    try:
        fn()
        check(name, False, "no error raised")
    except exc:
        check(name, True)


class FakeCap:
    """Minimal cv2.VideoCapture stand-in."""
    instances = []

    def __init__(self, source, backend=None):
        self.source = source
        self.backend = backend
        self.released = False
        self.props = []
        FakeCap.instances.append(self)

    def isOpened(self):
        return str(self.source) in ("0", "1", "http://ok/stream")

    def set(self, prop, val):
        self.props.append((prop, val))

    def read(self):
        if str(self.source) == "http://empty/stream":
            return False, None
        # fake BGR frame
        import numpy as np
        return True, np.zeros((480, 640, 3), dtype="uint8")

    def get(self, prop):
        return 30.0

    def getBackendName(self):
        return "FAKE"

    def release(self):
        self.released = True


class FakeCv2:
    CAP_PROP_BUFFERSIZE = 38
    CAP_PROP_FPS = 5
    CAP_ANY = 0
    CAP_DSHOW = 700
    VideoCapture = FakeCap


def main():
    tmp = Path("artifacts/_cam_src_tests.json")
    tmp.parent.mkdir(parents=True, exist_ok=True)
    tmp.unlink(missing_ok=True)

    # ---- A. validation ----
    check("A1 local index ok", cs.validate_address("local", "0") == "0")
    check("A2 local dev path ok",
          cs.validate_address("local", "/dev/video0") == "/dev/video0")
    expect_error("A3 local rejects URL", lambda: cs.validate_address("local", "http://x"))
    expect_error("A4 local rejects junk", lambda: cs.validate_address("local", "abc"))
    for u in ("http://x", "https://x", "rtsp://x", "rtmp://x"):
        check(f"A5 network accepts {u.split(':')[0]}", cs.validate_address("network", u) == u)
    expect_error("A6 network rejects ftp", lambda: cs.validate_address("network", "ftp://x"))
    expect_error("A7 unknown kind", lambda: cs.validate_address("wifi", "0"))
    check("A8 name validation", cs.validate_name("top") == "top")
    expect_error("A9 name rejects slash", lambda: cs.validate_name("a/b"))

    # ---- B. address resolution ----
    check("B1 local digit -> int", cs.source_address({"kind": "local", "address": "2"}) == 2)
    check("B2 local path -> str",
          cs.source_address({"kind": "local", "address": "/dev/video0"}) == "/dev/video0")
    check("B3 network -> url",
          cs.source_address({"kind": "network", "address": "http://x"}) == "http://x")

    # ---- C. registry ----
    reg = cs.CameraRegistry(tmp)
    check("C1 empty registry", reg.sources == [] and reg.capture_id is None)
    a = reg.add("network", "http://192.0.2.10:8080/stream", name="cam_front")
    check("C2 add network", a["id"] == "net-1" and a["name"] == "cam_front")
    check("C3 first source auto-capture", reg.capture_id == "net-1")
    b = reg.add("local", "0", name="top")
    check("C4 add local gets distinct id", b["id"] == "local-1")
    check("C5 add local does not steal capture", reg.capture_id == "net-1")
    dup = reg.add("network", "http://192.0.2.10:8080/stream")
    check("C6 dedup by kind+address", dup["id"] == a["id"] and len(reg.sources) == 2)
    check("C7 capture_source resolves", reg.capture_source()["id"] == "net-1")

    # persistence
    reg2 = cs.CameraRegistry(tmp)
    check("C8 persists across reload", len(reg2.sources) == 2 and reg2.capture_id == "net-1")
    reg2.set_capture("local-1")
    check("C9 set_capture", reg2.capture_id == "local-1"
          and reg2.capture_source()["name"] == "top")
    reg2.set_enabled("local-1", False)
    check("C10 set_enabled", reg2.get("local-1")["enabled"] is False)
    reg2.rename("local-1", "wrist")
    check("C11 rename", reg2.get("local-1")["name"] == "wrist")
    expect_error("C12 rename missing", lambda: reg2.rename("nope", "x"))
    expect_error("C13 set_capture missing", lambda: reg2.set_capture("nope"))
    reg2.remove("local-1")
    check("C14 remove", reg2.get("local-1") is None and len(reg2.sources) == 1)
    check("C15 capture falls back after remove", reg2.capture_id == "net-1")
    expect_error("C16 remove missing", lambda: reg2.remove("nope"))

    # ensure_default
    reg3 = cs.CameraRegistry(Path("artifacts/_cam_src_default.json"))
    reg3.path.unlink(missing_ok=True)
    reg3 = cs.CameraRegistry(reg3.path)
    reg3.ensure_default("http://phone/stream")
    check("C17 ensure_default seeds one", len(reg3.sources) == 1
          and reg3.sources[0]["name"] == "cam_front")
    reg3.ensure_default("http://other/stream")
    check("C18 ensure_default idempotent", len(reg3.sources) == 1)
    reg3.path.unlink(missing_ok=True)

    # ---- D. discovery (injected fake cv2) ----
    FakeCap.instances = []
    found = cs.discover_local_cameras(max_index=3, read_timeout=2.0, cv2_module=FakeCv2)
    check("D1 discovers working indices only", [d["index"] for d in found] == [0, 1],
          str([d["index"] for d in found]))
    check("D2 reports resolution/fps", found[0]["width"] == 640
          and found[0]["height"] == 480 and found[0]["fps"] == 30.0)
    opened = [c for c in FakeCap.instances if c.isOpened()]
    check("D3 sets 1-frame buffer on open",
          len(opened) >= 1 and all((38, 1) in c.props for c in opened))
    check("D4 releases every probe", all(cap.released for cap in FakeCap.instances))

    # ---- E. probe_source (injected fake cv2) ----
    ok, detail = cs.probe_source({"kind": "network", "address": "http://ok/stream"},
                                 cv2_module=FakeCv2, seconds=2.0)
    check("E1 probe working source", ok is True and "640x480" in detail, detail)
    ok2, detail2 = cs.probe_source({"kind": "network", "address": "http://empty/stream"},
                                   cv2_module=FakeCv2, seconds=2.0)
    check("E2 probe empty source", ok2 is False, detail2)

    # ---- F. summary shape ----
    s = reg2.summary()
    check("F1 summary marks is_capture",
          s["capture_id"] == "net-1" and s["sources"][0]["is_capture"] is True)

    print("\n" + "=" * 56)
    print(f"RESULT: {len(PASS)} passed, {len(FAIL)} failed")
    if FAIL:
        print("FAILED TESTS:")
        for f in FAIL:
            print("  -", f)
    else:
        print("ALL CAMERA SOURCE TESTS PASSED")
    tmp.unlink(missing_ok=True)
    return 1 if FAIL else 0


if __name__ == "__main__":
    sys.exit(main())
