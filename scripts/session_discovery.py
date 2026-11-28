"""Locate the LIVE teleop service, whatever checkout it runs from.

Why this file exists (learned the hard way):

  * The service writes its session metadata to ``<its own project root>/
    artifacts/pico-teleop/real-session.json``. The GUI is often started from a
    *different* checkout (a copy of the GUI folder, a release folder, another
    drive), so looking only next to the GUI finds nothing — the UI then shows
    OFFLINE while the service is happily running and streaming.
  * A stale ``virtual-session.json`` from an old run can shadow the live one.
    Preferring "first file found" made the GUI connect to a dead port forever.
  * The service binds 127.0.0.1 only, so probing "localhost" may hit ::1.

Strategy, cheapest first:
  1. manual URL (user pasted it once)  →
  2. session files in known roots (GUI dir, siblings, SO101_SESSION_DIR)  →
  3. **live discovery**: enumerate local LISTENING ports, call /health, and for
     the process that answers as an SO-101 teleop service read its working
     directory (Windows PEB) to find its session file — this works no matter
     where that checkout lives.
"""
import ctypes
import json
import os
import re
import socket
import struct
import sys
import threading
import time
import urllib.request
from pathlib import Path
from urllib.parse import urlsplit

_HOST_RE = re.compile(r"^[A-Za-z0-9_.\-]+$")

# Project root — derived from this file, no external package needed.
ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = ROOT.parent

SESSION_NAMES = ("real-session.json", "virtual-session.json", "session.json")

# Live-service scan is cheap but not free: cache it briefly so the 3 s
# reconnect watchdog doesn't hammer the TCP table + /health.
_LIVE_TTL = 2.0
_live_cache = {"t": 0.0, "items": []}
_live_lock = threading.Lock()
_cwd_cache = {}                    # pid -> (cwd, timestamp)
_CWD_TTL = 30.0


def _extra_roots():
    """Directories that may host a teleop checkout (dynamic, never hard-coded)."""
    out = []
    override = os.environ.get("SO101_SESSION_DIR", "").strip()
    if override:
        for part in override.split(os.pathsep):
            part = part.strip()
            if part:
                out.append(Path(part).expanduser())
    try:
        for p in sorted(REPO_ROOT.iterdir()):
            if p.is_dir() and p != ROOT:
                out.append(p)
    except OSError:
        pass
    return out


def _session_paths(roots):
    for root in roots:
        for name in SESSION_NAMES:
            path = root / "artifacts/pico-teleop" / name
            if path.is_file():
                yield root, name, path


def _url_from(path):
    try:
        data = json.loads(path.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError):
        return None
    desktop = data.get("desktop_url", "")
    if desktop.startswith("http://localhost:") or desktop.startswith("http://127.0.0.1:"):
        parts = urlsplit(desktop)
        # Never keep "localhost": on Windows it may resolve to ::1 while the
        # service binds 127.0.0.1 only, and the socket then hangs/fails.
        host_port = f"127.0.0.1:{parts.port}"
        query = parts.query
        return f"ws://{host_port}/ws?{query}" if query else f"ws://{host_port}/ws"
    return None


def ws_url_from_text(text):
    """Accept a desktop link or a ws:// URL and return a usable ws:// URL.

    Users copy the line the service prints:
        http://localhost:8444/?token=...&role=monitor
    The status stream lives at /ws with the same query string. Garbage input
    must return None — silently building "ws://not a url at all/ws" made the
    GUI look connected while it was not.
    """
    text = (text or "").strip().strip('"').strip("'")
    if not text:
        return None
    if text.startswith("ws://") or text.startswith("wss://"):
        candidate = text
    else:
        candidate = text if "://" in text else "http://" + text
    try:
        parts = urlsplit(candidate)
        host = parts.hostname or ""
        port = parts.port
    except ValueError:
        return None
    if not host or not _HOST_RE.match(host):
        return None
    if parts.scheme not in ("http", "https", "ws", "wss"):
        return None
    if not port:
        return None
    if host == "localhost":
        host = "127.0.0.1"
    query = parts.query
    scheme = "wss" if parts.scheme in ("https", "wss") else "ws"
    return f"{scheme}://{host}:{port}/ws" + (f"?{query}" if query else "")


def _health_urls(url):
    """Candidate HTTP health URLs, IPv4 first (service binds 127.0.0.1)."""
    try:
        parts = urlsplit(url)
        port = parts.port or 80
    except ValueError:
        return []
    out = []
    for host in ("127.0.0.1", "localhost", parts.hostname):
        if host and f"http://{host}:{port}/health" not in out:
            out.append(f"http://{host}:{port}/health")
    return out


def probe(url, timeout=1.5):
    """Return (alive: bool, detail: str) for a ws:// URL's /health endpoint."""
    tried, last = [], ""
    for candidate in _health_urls(url):
        try:
            with urllib.request.urlopen(candidate, timeout=timeout) as r:
                if r.status == 200:
                    body = r.read(512)
                    try:
                        info = json.loads(body)
                        detail = (f"backend={info.get('backend', '?')} "
                                  f"virtual={info.get('is_virtual', '?')}")
                    except (ValueError, TypeError):
                        detail = "health=200"
                    return True, f"{candidate} {detail}"
        except Exception as exc:                        # noqa: BLE001
            last = f"{type(exc).__name__}: {exc}"
            tried.append(candidate.split("/")[2])
    return False, (f"no response from {', '.join(tried)}; {last}" if tried
                   else "invalid service URL")


def _is_alive(url):
    """Backwards-compatible boolean wrapper around probe()."""
    return probe(url)[0]


# --------------------------------------------------------------- live service
def listening_ports():
    """[(port, pid)] of local IPv4 listeners — no subprocess, no psutil."""
    if os.name != "nt":
        try:
            out = []
            for line in Path("/proc/net/tcp").read_text().splitlines()[1:]:
                f = line.split()
                if len(f) < 10 or f[3] != "0A":        # 0A = LISTEN
                    continue
                port = int(f[1].split(":")[1], 16)
                out.append((port, int(f[9])))
            return out
        except OSError:
            return []
    try:
        from ctypes import wintypes

        class MIB_TCPROW_OWNER_PID(ctypes.Structure):
            _fields_ = [("dwState", wintypes.DWORD),
                        ("dwLocalAddr", wintypes.DWORD),
                        ("dwLocalPort", wintypes.DWORD),
                        ("dwRemoteAddr", wintypes.DWORD),
                        ("dwRemotePort", wintypes.DWORD),
                        ("dwOwningPid", wintypes.DWORD)]

        AF_INET, TCP_TABLE_OWNER_PID_LISTEN = 2, 3
        iphlp = ctypes.WinDLL("iphlpapi")
        size = wintypes.DWORD(0)
        if iphlp.GetExtendedTcpTable(None, ctypes.byref(size), False, AF_INET,
                                     TCP_TABLE_OWNER_PID_LISTEN, 0) != 122:
            return []
        buf = ctypes.create_string_buffer(size.value)
        if iphlp.GetExtendedTcpTable(buf, ctypes.byref(size), False, AF_INET,
                                     TCP_TABLE_OWNER_PID_LISTEN, 0) != 0:
            return []
        count = wintypes.DWORD.from_buffer_copy(buf.raw[:4]).value
        row_size = ctypes.sizeof(MIB_TCPROW_OWNER_PID)
        out = []
        for i in range(count):
            row = MIB_TCPROW_OWNER_PID.from_buffer_copy(
                buf.raw[4 + i * row_size: 4 + (i + 1) * row_size])
            addr = socket.inet_ntoa(struct.pack("<I", row.dwLocalAddr))
            if addr not in ("127.0.0.1", "0.0.0.0"):
                continue
            out.append((socket.ntohs(row.dwLocalPort & 0xFFFF), int(row.dwOwningPid)))
        return out
    except Exception:                                    # noqa: BLE001
        return []


def service_health(port, timeout=0.4):
    """Return the /health JSON when *port* is an SO-101 teleop service."""
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{int(port)}/health",
                                    timeout=timeout) as r:
            if r.status != 200:
                return None
            info = json.loads(r.read(1024) or b"{}")
    except Exception:                                    # noqa: BLE001
        return None
    if not isinstance(info, dict):
        return None
    backend = str(info.get("backend", ""))
    if not (backend.startswith("so101") or "teleop" in backend):
        return None
    return info


def live_services(force=False, timeout=0.4):
    """Detected teleop services on this machine: [{port, pid, backend, ...}]."""
    now = time.monotonic()
    with _live_lock:
        if not force and _live_cache["items"] and now - _live_cache["t"] < _LIVE_TTL:
            return list(_live_cache["items"])
    found = []
    me = os.getpid()
    for port, pid in listening_ports():
        if pid == me:
            continue
        info = service_health(port, timeout=timeout)
        if not info:
            continue
        found.append({
            "port": port, "pid": pid,
            "backend": info.get("backend", "?"),
            "is_virtual": info.get("is_virtual"),
            "instance_id": info.get("instance_id"),
            "version": info.get("version"),
        })
    with _live_lock:
        _live_cache["t"] = time.monotonic()
        _live_cache["items"] = list(found)
    return found


def process_cwd(pid):
    """Working directory of *pid* (Windows PEB read; best effort, cached).

    Needed because the session file lives under the SERVICE's project root,
    which is not necessarily anywhere near the GUI's folder.
    """
    if os.name != "nt" or not pid:
        return None
    now = time.monotonic()
    hit = _cwd_cache.get(pid)
    if hit and now - hit[1] < _CWD_TTL:
        return hit[0]
    try:
        from ctypes import wintypes

        class UNICODE_STRING(ctypes.Structure):
            _fields_ = [("Length", wintypes.USHORT),
                        ("MaximumLength", wintypes.USHORT),
                        ("Buffer", ctypes.c_void_p)]

        class PBI(ctypes.Structure):
            _fields_ = [("Reserved1", ctypes.c_void_p),
                        ("PebBaseAddress", ctypes.c_void_p),
                        ("Reserved2", ctypes.c_void_p * 2),
                        ("UniqueProcessId", ctypes.c_void_p),
                        ("Reserved3", ctypes.c_void_p)]

        k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        ntdll = ctypes.WinDLL("ntdll")
        handle = k32.OpenProcess(0x0400 | 0x0010, False, int(pid))
        if not handle:
            return None
        try:
            pbi, got = PBI(), ctypes.c_ulong(0)
            if ntdll.NtQueryInformationProcess(
                    handle, 0, ctypes.byref(pbi), ctypes.sizeof(pbi),
                    ctypes.byref(got)) != 0:
                return None
            buf = ctypes.create_string_buffer(8)
            n = ctypes.c_size_t(0)
            if not k32.ReadProcessMemory(handle, ctypes.c_void_p(pbi.PebBaseAddress + 0x20),
                                         buf, 8, ctypes.byref(n)):
                return None
            params = ctypes.c_void_p.from_buffer_copy(buf.raw).value
            if not params:
                return None
            raw = ctypes.create_string_buffer(16)
            if not k32.ReadProcessMemory(handle, ctypes.c_void_p(params + 0x38),
                                         raw, 16, ctypes.byref(n)):
                return None
            us = UNICODE_STRING.from_buffer_copy(raw.raw)
            if not us.Buffer or us.Length == 0:
                return None
            text = ctypes.create_string_buffer(us.Length)
            if not k32.ReadProcessMemory(handle, ctypes.c_void_p(us.Buffer),
                                         text, us.Length, ctypes.byref(n)):
                return None
            cwd = text.raw[:us.Length].decode("utf-16-le", "replace")
        finally:
            k32.CloseHandle(handle)
    except Exception:                                    # noqa: BLE001
        return None
    if cwd:
        _cwd_cache[pid] = (cwd, now)
    return cwd


def service_roots():
    """Project roots derived from running teleop services (their cwd)."""
    out = []
    for svc in live_services():
        cwd = process_cwd(svc.get("pid"))
        if not cwd:
            continue
        path = Path(cwd)
        for cand in (path, path.parent):
            if cand not in out:
                out.append(cand)
    return out


def session_roots(include_services=True):
    roots = [ROOT] + _extra_roots()
    if include_services:
        roots += service_roots()
    out, seen = [], set()
    for root in roots:
        try:
            key = str(root.resolve()).lower()
        except OSError:
            key = str(root).lower()
        if key in seen:
            continue
        seen.add(key)
        out.append(root)
    return out


# ------------------------------------------------------------------ sessions
def candidates(real_only=False, roots=None):
    """All session files found, each with its parsed fields and ws URL."""
    names = ("real-session.json",) if real_only else SESSION_NAMES
    out = []
    for root in (roots if roots is not None else session_roots()):
        for name in names:
            path = root / "artifacts/pico-teleop" / name
            if not path.is_file():
                continue
            try:
                data = json.loads(path.read_text(encoding="utf-8-sig"))
            except (OSError, ValueError) as exc:
                out.append({"file": str(path), "root": root.name, "kind": name,
                            "url": None, "backend": "?", "is_virtual": None,
                            "error": f"unreadable: {exc}"})
                continue
            out.append({
                "file": str(path), "root": root.name, "kind": name,
                "url": _url_from(path),
                "backend": data.get("backend", "?"),
                "is_virtual": data.get("is_virtual"),
                "pid": data.get("pid"),
                "port": data.get("port"),
                "instance_id": data.get("instance_id"),
            })
    return out


def _matches_service(session, services):
    """Session file belongs to one of the detected live services?"""
    for svc in services:
        if session.get("instance_id") and svc.get("instance_id"):
            if session["instance_id"] == svc["instance_id"]:
                return svc
            continue
        if str(session.get("port")) == str(svc["port"]):
            return svc
    return None


def diagnose(real_only=True, timeout=1.5):
    """Structured connection diagnostics for the GUI.

    Returns {sessions, services, live_url, live_name, reason}. Each session
    gets alive/alive_detail so the UI can say "session found but port 8444 is
    not responding" instead of a generic "offline".
    """
    services = live_services()
    sessions = candidates(real_only=False)
    live_url, live_name = None, None
    for s in sessions:
        url = s.get("url")
        if not url:
            s["alive"] = False
            s["alive_detail"] = s.get("error") or "desktop_url 缺失，无法生成 ws 地址"
            continue
        svc = _matches_service(s, services)
        if svc:
            s["alive"], s["alive_detail"] = True, f"端口 {svc['port']} 正在运行"
        else:
            s["alive"], s["alive_detail"] = probe(url, timeout=timeout)
        if (s["alive"] and live_url is None
                and (not real_only
                     or (s.get("backend") == "so101_real" and not s.get("is_virtual")))):
            live_url, live_name = url, f"{s['root']}/{s['kind']}"
    if live_url:
        reason = "已找到可用服务"
    elif services:
        reason = (f"检测到遥操作服务（端口 "
                  f"{', '.join(str(s['port']) for s in services)}），"
                  "但没有找到它的 session 文件；可在下方粘贴服务窗口打印的桌面上链接")
    elif not sessions:
        reason = ("未找到任何 session 文件，也没有发现正在监听的遥操作服务；"
                  "请先启动 PICO 真机遥操作服务")
    else:
        dead = [s for s in sessions if not s["alive"]]
        reason = (f"找到 {len(sessions)} 个 session 文件，但服务均无响应"
                  f"（{', '.join(str(s.get('port')) for s in dead if s.get('port')) or '端口未知'}）；"
                  "确认服务窗口没被关掉，或检查串口是否被其他程序占用")
    return {"sessions": sessions, "services": services,
            "live_url": live_url, "live_name": live_name, "reason": reason}


def discover(real_only=False, check_alive=True, manual_url=None):
    """Return (ws_url, source_name) or (None, None).

    Priority: manual override → session that belongs to a DETECTED live service
    → any live session → (check_alive=False only) best-effort session.
    """
    if manual_url:
        url = ws_url_from_text(manual_url)
        if not url:
            return None, None
        if not check_alive or probe(url)[0]:
            return url, "手动指定"
        return None, None

    services = live_services()
    sessions = candidates(real_only=real_only)
    matching = [(s, _matches_service(s, services)) for s in sessions]
    url_key = lambda s: s.get("url") or ""

    # 1) The file that belongs to a service we can SEE listening.
    for s, svc in matching:
        if svc and url_key(s):
            return url_key(s), f"{s['root']}/{s['kind']}（端口 {svc['port']}）"

    # 2) Any session whose service answers /health.
    for s, _ in matching:
        url = url_key(s)
        if url and (not check_alive or _is_alive(url)):
            return url, f"{s['root']}/{s['kind']}"

    # 3) Permissive mode: use the newest-looking session anyway. connect_once
    #    passes check_alive=False so a just-started service isn't rejected
    #    before its HTTP health endpoint settles.
    if not check_alive:
        for s, _ in matching:
            if url_key(s):
                return url_key(s), f"{s['root']}/{s['kind']}（未确认存活）"
    if sessions and not services:
        import sys as _sys
        print(f"[discover] {len(sessions)} session(s), none reachable: "
              f"{', '.join(s['root'] + '/' + s['kind'] for s in sessions)}",
              file=_sys.stderr)
    return None, None


def explain():
    """One-shot human-readable snapshot for the UI status line."""
    info = diagnose(real_only=False)
    port = info["services"][0]["port"] if info["services"] else None
    backend = info["services"][0]["backend"] if info["services"] else None
    return {"ok": bool(info["live_url"]), "reason": info["reason"],
            "port": port, "backend": backend,
            "services": len(info["services"]), "sessions": len(info["sessions"])}
