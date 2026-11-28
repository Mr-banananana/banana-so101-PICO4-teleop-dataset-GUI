"""Portable runtime resolution for the SO-101 capture GUI.

Everything that legitimately differs between machines lives here, in one place:

* where the LeRobot console scripts live (same venv / PATH / module fallback)
* which serial port the arm is probably on (Windows COMx, Linux ttyACM/ttyUSB,
  macOS tty.usbmodem)
* where configs and datasets live (overridable, never assumed to be this repo)
* where LeRobot keeps calibration files (honours the official env vars)
* which Hugging Face namespace a locally-created dataset belongs to

Nothing in this module imports lerobot, torch or OpenCV, so it is cheap and
safe to call on any OS. It also never writes to disk.

Environment overrides (all optional):

    SO101_CONFIG_DIR        directory holding cameras.json / datasets.json
    SO101_DATA_DIR          default parent for new datasets
    SO101_REPO_NAMESPACE    namespace for auto-generated repo_id (default: local)
    HF_USER                 Hugging Face user, used when SO101_REPO_NAMESPACE unset
    SO101_LEROBOT_REPLAY    full command for lerobot-replay (spaces allowed)
    SO101_LEROBOT_RECORD    full command for lerobot-record
    LEROBOT_PYTHON          interpreter that has lerobot installed, if not this one
    HF_LEROBOT_CALIBRATION  calibration dir (official LeRobot variable)
    HF_LEROBOT_HOME         LeRobot home; calibration defaults to <home>/calibration
"""
import os
import queue
import re
import shlex
import shutil
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

# Console script -> importable module, for the "no exe on disk" fallback.
# Mirrors lerobot's own entry_points.txt (replay/record are top-level modules).
TOOL_MODULES = {
    "lerobot-replay": "lerobot.replay",
    "lerobot-record": "lerobot.record",
    "lerobot-teleoperate": "lerobot.teleoperate",
    "lerobot-calibrate": "lerobot.calibrate",
    "lerobot-setup-motors": "lerobot.setup_motors",
    "lerobot-find-cameras": "lerobot.find_cameras",
    "lerobot-find-port": "lerobot.find_port",
    "lerobot-train": "lerobot.scripts.train",
}

# USB-serial bridges commonly found on SO-101 / Feetech control boards.
_SERIAL_VIDS = {
    0x1A86: "WCH CH34x",      # CH340 / CH343 — the usual SO-101 board
    0x0403: "FTDI",
    0x10C4: "Silicon Labs CP210x",
    0x2E8A: "Raspberry Pi",
    0x2341: "Arduino",
}
_STRONG_HINTS = ("ch34", "ch340", "ch343", "ftdi", "cp210", "usb-serial",
                 "usb serial", "acm", "usbmodem", "feetech", "waveshare")


# --------------------------------------------------------------- config/data
def env_text(name, default=""):
    """Read an env var as stripped text (missing/blank -> default)."""
    return (os.environ.get(name) or "").strip() or default


def env_path(name):
    """Read an env var as an expanded absolute-ish Path, or None."""
    raw = env_text(name)
    return Path(raw).expanduser() if raw else None


def _in_project(p):
    """Make relative paths relative to the project root, not the CWD."""
    p = Path(p).expanduser()
    return p if p.is_absolute() else (ROOT / p)


def config_dir():
    return _in_project(env_path("SO101_CONFIG_DIR") or (ROOT / "configs"))


def config_file(name):
    return config_dir() / name


def data_dir():
    return _in_project(env_path("SO101_DATA_DIR") or (ROOT / "data"))


def default_dataset_root():
    """Neutral default: <data>/dataset, never a user-specific folder name."""
    return data_dir() / "dataset"


def display_path(path):
    """Show a project-relative path in the UI; absolute paths leak machine info."""
    p = Path(path).expanduser()
    try:
        rel = p.resolve().relative_to(ROOT.resolve())
        return str(rel) or "."
    except (OSError, ValueError):
        return str(p)


def repo_namespace():
    """Namespace for auto-generated repo_ids.

    LeRobot expects ``owner/name``. Locally-created datasets never touch the
    Hub, so any syntactically valid owner works; we prefer an explicit setting,
    then the user's HF account name, then the neutral literal ``local``.
    """
    return (env_text("SO101_REPO_NAMESPACE")
            or env_text("LEROBOT_REPO_NAMESPACE")
            or env_text("HF_USER")
            or "local")


def default_repo_id(name="dataset"):
    return f"{repo_namespace()}/{name}"


def calibration_dir():
    """LeRobot's calibration directory, honouring its official env vars."""
    explicit = env_path("HF_LEROBOT_CALIBRATION")
    if explicit:
        return explicit
    home = env_path("HF_LEROBOT_HOME")
    if home:
        return home / "calibration"
    hf_home = env_path("HF_HOME")
    if hf_home:
        return hf_home / "lerobot" / "calibration"
    return Path.home() / ".cache" / "huggingface" / "lerobot" / "calibration"


def expected_calibration_file(robot_id, robot_type="so101_follower"):
    """The exact file path LeRobot opens for a robot (NOT a recursive search).

    LeRobot builds ``HF_LEROBOT_CALIBRATION / robots / <Robot.name> / <id>.json``
    where ``<Robot.name>`` is the robot TYPE (e.g. ``so101_follower``), not a
    free-form name. A calibration saved under an old type name (``so_follower``
    before the SO-100 -> SO-101 rename) is invisible to the driver, which then
    drops into an interactive calibration prompt and hangs the replay child.
    """
    return calibration_dir() / "robots" / robot_type / f"{robot_id}.json"


def find_calibration_candidates(robot_id, robot_type="so101_follower"):
    """Calibration files with this id found in sibling robot-type folders."""
    root = calibration_dir() / "robots"
    if not root.is_dir():
        return []
    return [p for p in root.glob(f"*/{robot_id}.json")
            if p.parent.name != robot_type]


# ------------------------------------------------------------- lerobot tools
def _script_names(tool):
    """Candidate file names for a console script on this OS."""
    if os.name == "nt":
        return [f"{tool}.exe", f"{tool}.cmd", f"{tool}.bat", tool]
    return [tool]


def _bin_dirs():
    """Directories worth probing, most-specific first."""
    dirs = [Path(sys.executable).resolve().parent]
    venv_names = (".venv", ".venv-so101-hardware", ".venv-lerobot", ".venv-act", "venv")
    for name in venv_names:
        base = ROOT / name
        dirs.extend([base / "Scripts", base / "bin"])
    # A GUI subfolder often sits next to the project that owns the venv.
    for name in venv_names:
        base = ROOT.parent / name
        dirs.extend([base / "Scripts", base / "bin"])
    # ...or one level down: <parent>/<project>/.venv-so101-hardware
    try:
        for child in ROOT.parent.iterdir():
            if child.is_dir():
                for name in venv_names:
                    dirs.extend([child / name / "Scripts", child / name / "bin"])
    except OSError:
        pass
    dirs.append(Path.home() / ".local" / "bin")
    return dirs


def _override_env(tool):
    return "SO101_" + tool.upper().replace("-", "_")


def _split_override(value):
    # posix=False keeps Windows backslashes intact ("C:\venv\Scripts\python.exe").
    return shlex.split(value, posix=(os.name != "nt"))


def resolve_lerobot_tool(tool):
    """Locate a lerobot console script without assuming any install layout.

    Order: explicit env override -> PATH -> this interpreter's own bin dir ->
    project-local virtualenvs -> ``python -m <module>``. Returns
    ``{"command": [...], "source": str}``; the command is always runnable, even
    in the last resort case (it then fails with a clear "no module" message).
    """
    override = env_text(_override_env(tool))
    if override:
        return {"command": _split_override(override), "source": "env"}

    found = shutil.which(tool)
    if found:
        return {"command": [found], "source": "path"}

    for d in _bin_dirs():
        for name in _script_names(tool):
            p = d / name
            if p.is_file():
                return {"command": [str(p)], "source": "venv"}

    # Last resort: same interpreter, module entry point. Pick the interpreter
    # the user pointed at, else the running one.
    python = env_text("LEROBOT_PYTHON") or sys.executable
    module = TOOL_MODULES.get(tool) or tool.replace("-", "_")
    return {"command": [python, "-m", module], "source": "module"}


def lerobot_tool_command(tool):
    return list(resolve_lerobot_tool(tool)["command"])


# ------------------------------------------------------------------ serial IO
def serial_ports():
    """Read-only enumeration of serial devices. Never opens a port.

    Returns a list of ``{"device", "description", "vid", "pid"}`` sorted with
    the most likely robot adapter first. Empty list when pyserial is missing
    (the GUI then asks the user to type the port instead of guessing).
    """
    try:
        from serial.tools import list_ports
    except ImportError:
        return []

    out = []
    for p in list_ports.comports():
        out.append({
            "device": str(p.device),
            "description": str(p.description or ""),
            "vid": getattr(p, "vid", None),
            "pid": getattr(p, "pid", None),
        })
    out.sort(key=lambda p: (-_port_score(p), p["device"]))
    return out


def _port_score(port):
    """Heuristic 0..3: how likely is this port the SO-101 control board?"""
    vid = port.get("vid")
    desc = (port.get("description") or "").lower()
    dev = (port.get("device") or "").lower()
    score = 0
    if vid in _SERIAL_VIDS:
        score += 3
    if any(h in desc for h in _STRONG_HINTS):
        score += 2
    if "ttyacm" in dev or "usbmodem" in dev:
        score += 2            # native CDC-ACM: almost always a dev board
    elif "ttyusb" in dev:
        score += 1
    # A bare "COM1/COM2" with no USB-serial signature is a motherboard port,
    # not the arm — deliberately not scored.
    return score


def guess_robot_port(ports=None):
    """Best-guess arm port, or "" when nothing plausible is attached."""
    ports = serial_ports() if ports is None else ports
    scored = [(p, _port_score(p)) for p in ports]
    scored = [(p, s) for p, s in scored if s > 0]
    if not scored:
        return ""
    best, best_score = max(scored, key=lambda pair: pair[1])
    return str(best.get("device") or "")


def platform_port_hint():
    """Documented last-resort default when enumeration finds nothing."""
    if os.name == "nt":
        return "COM3"
    if sys.platform == "darwin":
        return "/dev/tty.usbmodem1"
    return "/dev/ttyACM0"


# -------------------------------------------------------------- native dialog
class NativeFolderPicker:
    """OS-native folder chooser, in its OWN process.

    ``tkinter.filedialog.askdirectory`` is the real system dialog (IFileDialog
    on Windows, NSOpenPanel on macOS, GTK on Linux). It MUST own the process
    main thread: creating Tk on a worker thread of this threaded HTTP server
    made the modal dialog hang without ever appearing on Windows.

    Speed: the helper runs in ``--serve`` mode, keeping Tk initialised so the
    FIRST and every later click open the dialog almost instantly (the original
    per-click subprocess re-paid Tk startup each time, which looked slow). If
    the server can't start (headless / no tkinter), ``available=False`` is
    returned so the UI falls back to the built-in browser.
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._disabled = None        # sticky failure reason, if any
        self._proc = None            # persistent --serve child

    def shutdown(self):
        proc = self._proc
        self._proc = None
        if proc is not None and proc.poll() is None:
            try:
                proc.stdin.close()
                proc.wait(timeout=2)
            except Exception:                            # noqa: BLE001
                try:
                    proc.kill()
                except Exception:                        # noqa: BLE001
                    pass

    @staticmethod
    def _interpreter():
        # pythonw.exe avoids a console window flashing on each dialog open.
        exe = Path(sys.executable)
        cand = exe.with_name("pythonw.exe")
        if cand.is_file():
            return str(cand)
        return sys.executable

    @staticmethod
    def _readline(proc, timeout):
        """Read one stdout line with a timeout (select doesn't work on Win pipes)."""
        q = queue.Queue()

        def reader():
            try:
                q.put(proc.stdout.readline())
            except Exception:                            # noqa: BLE001
                q.put(None)

        threading.Thread(target=reader, daemon=True).start()
        try:
            return q.get(timeout=timeout)
        except queue.Empty:
            return None

    def _ensure_server(self):
        if self._proc is not None and self._proc.poll() is None:
            return True
        self._proc = None
        if self._disabled:
            return False
        import subprocess
        script = Path(__file__).with_name("folder_dialog.py")
        try:
            proc = subprocess.Popen(
                [self._interpreter(), "-u", str(script), "--serve"],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True, encoding="utf-8", errors="replace")
        except OSError as exc:
            self._disabled = f"无法启动系统对话框：{exc}"
            return False
        # Wait for the "READY" line = Tk initialised. First cold start can take
        # a couple of seconds; later calls reuse the process so no wait.
        ready = self._readline(proc, 10.0)
        if not ready or ready.strip() != "READY" or proc.poll() is not None:
            try:
                proc.kill()
            except Exception:                            # noqa: BLE001
                pass
            self._disabled = "系统对话框初始化失败（无图形界面或缺少 tkinter）"
            return False
        self._proc = proc
        return True

    @staticmethod
    def _find_dialog():
        """Find a folder-dialog window; empty list when none is open."""
        if os.name != "nt":
            return []
        try:
            import ctypes
            from ctypes import wintypes
            user32 = ctypes.windll.user32
            found = []
            cb_type = ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND,
                                         wintypes.LPARAM)

            def visit(hwnd, _):
                if user32.IsWindowVisible(hwnd):
                    n = user32.GetWindowTextLengthW(hwnd)
                    if n:
                        buf = ctypes.create_unicode_buffer(n + 1)
                        user32.GetWindowTextW(hwnd, buf, n + 1)
                        title = buf.value
                        if ("选择文件夹" in title or "Select Folder" in title
                                or "Browse For Folder" in title):
                            found.append(hwnd)
                return True

            user32.EnumWindows(cb_type(visit), 0)
            return found
        except Exception:                                # noqa: BLE001
            return []

    @staticmethod
    def _bring_front(hwnd):
        """Put an already-open dialog above the browser so the click isn't 'dead'."""
        if os.name != "nt" or not isinstance(hwnd, int) or hwnd <= 0:
            return
        try:
            import ctypes
            u = ctypes.windll.user32
            u.ShowWindow(hwnd, 9)          # SW_RESTORE
            u.SetWindowPos(hwnd, -1, 0, 0, 0, 0, 0x0001 | 0x0002)  # TOPMOST|SHOWWINDOW
            u.BringWindowToTop(hwnd)
            u.SetForegroundWindow(hwnd)
        except Exception:                                # noqa: BLE001
            pass

    def pick(self, initial=None, timeout=120):
        """Open the native chooser; return a JSON-serialisable result dict."""
        with self._lock:
            if self._disabled:
                return {"available": False, "error": self._disabled}
            if not self._ensure_server():
                return {"available": False, "error": self._disabled}
            proc = self._proc
            try:
                proc.stdin.write((str(initial or "") + "\n"))
                proc.stdin.flush()
            except (BrokenPipeError, OSError):
                # Server died since last call — restart once and retry.
                self._proc = None
                if not self._ensure_server():
                    return {"available": False, "error": self._disabled}
                proc = self._proc
                try:
                    proc.stdin.write((str(initial or "") + "\n"))
                    proc.stdin.flush()
                except (BrokenPipeError, OSError) as exc:
                    self._disabled = f"系统对话框通信失败：{exc}"
                    return {"available": False, "error": self._disabled}

            before = set(self._find_dialog()) if os.name == "nt" else set()
            # The dialog should appear almost instantly (Tk already initialised);
            # poll fast and force it to the foreground so it isn't hidden behind
            # the browser.
            if os.name == "nt":
                deadline = time.monotonic() + 4.0
                while time.monotonic() < deadline:
                    fresh = [h for h in self._find_dialog() if h not in before]
                    if fresh:
                        self._bring_front(fresh[0])
                        break
                    if proc.poll() is not None:
                        break
                    time.sleep(0.05)
            line = self._readline(proc, timeout)
            if line is None:
                return {"ok": False, "error": "选择超时", "native": True}
            if proc.poll() is not None:
                self._proc = None
            path = line.strip()
            return {"ok": True, "path": path, "native": True}


# -------------------------------------------------------------- folder picker
def list_folders(path=None):
    """Subdirectories of *path* for the GUI's click-to-browse picker.

    Read-only, no files, no hidden folders, never raises. A blank path opens at
    the project data dir (created on demand so it is always a valid entry), and
    ``shortcuts`` gives one-click jumps to the common roots on this machine.
    """
    def entry(p):
        return {"name": p.name or str(p), "path": str(p)}

    # One-click shortcuts: project data, project root, home, and drive roots.
    shortcuts = []
    for label, candidate in (("data", data_dir()), ("项目", ROOT), ("家目录", Path.home())):
        try:
            candidate.mkdir(parents=True, exist_ok=True) if label == "data" else None
            if candidate.is_dir():
                shortcuts.append({"name": label, "path": str(candidate)})
        except OSError:
            pass
    if os.name == "nt":
        for letter in "CDEFGHIJKLMNOPQRSTUVWXYZ":
            drive = Path(f"{letter}:\\")
            try:
                if drive.is_dir():
                    shortcuts.append({"name": f"{letter}:", "path": str(drive)})
            except OSError:
                pass

    raw = str(path or "").strip().strip('"')
    target = Path(raw).expanduser() if raw else data_dir()
    if not target.is_absolute():
        target = ROOT / target
    try:
        target = target.resolve()
    except OSError:
        pass
    if not target.is_dir():
        # A typed-but-wrong path must not kill the picker: fall back to data/.
        target = data_dir()
        try:
            target.mkdir(parents=True, exist_ok=True)
        except OSError:
            pass

    folders = []
    try:
        for child in target.iterdir():
            try:
                if child.is_dir() and not child.name.startswith("."):
                    folders.append(entry(child))
            except OSError:
                pass
    except OSError:
        pass
    folders.sort(key=lambda d: d["name"].lower())
    parent = target.parent if str(target.parent) != str(target) else target
    return {
        "ok": True,
        "path": str(target),
        "parent": str(parent),
        "folders": folders,
        "shortcuts": shortcuts,
    }


_PYTHON_PROBE_CACHE = {}


def clear_python_probe_cache():
    """Forget resolved interpreters (tests / mid-session environment changes)."""
    _PYTHON_PROBE_CACHE.clear()


_CANDIDATES_CACHE = None


def _local_drive_roots():
    """Fixed/removable drive roots only (skip mapped network drives).

    A disconnected ``Z:`` makes any path operation block for many seconds;
    LeRobot environments live on local disks anyway.
    """
    if os.name != "nt":
        return [Path("/")]
    roots = []
    try:
        import ctypes
        mask = ctypes.windll.kernel32.GetLogicalDrives()
        for i, letter in enumerate("ABCDEFGHIJKLMNOPQRSTUVWXYZ"):
            if not (mask >> i) & 1:
                continue
            root = f"{letter}:\\"
            typ = ctypes.windll.kernel32.GetDriveTypeW(root)
            if typ in (2, 3):        # DRIVE_REMOVABLE, DRIVE_FIXED
                roots.append(Path(root))
    except Exception:                                # noqa: BLE001
        roots = [Path("C:\\"), Path("D:\\")]
    return roots


def _candidate_pythons(fast=False):
    """Likely interpreters, ordered from cheapest/most-specific to broad.

    ``fast=True`` skips the all-drive scan (which can hit slow/network folders);
    use it for version matching, where sys.executable / env / PATH almost always
    contain the answer. The full list is cached for the session.
    """
    global _CANDIDATES_CACHE
    if not fast and _CANDIDATES_CACHE is not None:
        return list(_CANDIDATES_CACHE)
    candidates = []
    for extra in (os.environ.get("SO101_PYTHON"), os.environ.get("LEROBOT_PYTHON"),
                  sys.executable):
        if extra and extra not in candidates:
            candidates.append(extra)
    cmd = None if fast else lerobot_tool_command("lerobot-replay")
    if cmd:
        exe = Path(cmd[0])
        if exe.name.lower().endswith(".exe") and exe.parent.name.lower() == "scripts":
            sib = str(exe.with_name("python.exe"))
            if sib not in candidates:
                candidates.append(sib)
    if fast:
        # Only env + the running interpreter: PATH can contain unreachable
        # UNC/network entries where shutil.which() stalls for seconds.
        return candidates
    for d in _bin_dirs():
        for name in ("python.exe", "python3", "python"):
            p = str(d / name)
            if p not in candidates and Path(p).is_file():
                candidates.append(p)
    # Drive-root venvs (C:\lerobot-act, D:\my-venv, ...) BEFORE PATH/home.
    # This is where training environments usually live, and scanning only the
    # first level is fast. PATH may contain dead network shares, so it comes
    # last — otherwise it eats the time budget and we miss the real env.
    for base in _local_drive_roots():
        for pattern in ("*/Scripts/python.exe", "*/bin/python3"):
            try:
                for d in base.glob(pattern):
                    p = str(d)
                    if p not in candidates:
                        candidates.append(p)
            except OSError:
                pass
    for name in ("python.exe", "python3", "python", "py"):
        found = shutil.which(name)
        if found and found not in candidates and "WindowsApps" not in found:
            candidates.append(found)
    _CANDIDATES_CACHE = list(candidates)
    return candidates


_VERSION_RE = re.compile(r"""CODEBASE_VERSION\s*=\s*['"]([^'"]+)['"]""")


def _site_packages(python):
    """Best-effort site-packages dirs for *python*, without starting it.

    Also follows simple ``*.pth`` directories: some setups (including the
    project's own .venv-so101-hardware) expose LeRobot through a .pth pointing
    at an external checkout, so the package is not physically under the venv.
    """
    exe = Path(str(python))
    base = exe.parent.parent if exe.parent.name.lower() == "scripts" else exe.parent
    out = [base / "Lib" / "site-packages"]
    try:
        out += list(base.glob("lib/python*/site-packages"))
    except OSError:
        pass
    extra = []
    for sp in list(out):
        try:
            for pth in sp.glob("*.pth"):
                try:
                    for line in pth.read_text(encoding="utf-8", errors="ignore").splitlines():
                        line = line.strip()
                        if (line and not line.startswith(("#", "import ", "import\t"))
                                and Path(line).is_dir()):
                            extra.append(Path(line))
                except OSError:
                    continue
        except OSError:
            continue
    for d in extra:
        if d not in out:
            out.append(d)
    return out


def _has_lerobot_file(python, rel):
    for sp in _site_packages(python):
        try:
            if (sp / rel).is_file():
                return True
        except OSError:
            pass
    return False


def installed_lerobot_version(python):
    """Read LeRobot's codebase version from disk WITHOUT importing lerobot.

    ``import lerobot`` pulls in torch (seconds per candidate) — probing dozens
    of interpreters that way is exactly why dataset creation once took minutes.
    A venv's site-packages layout is predictable, so a small file read is both
    accurate and ~1000x cheaper.
    """
    for sp in _site_packages(python):
        for rel in ("lerobot/datasets/lerobot_dataset.py",
                    "lerobot/datasets/dataset_metadata.py"):
            f = sp / rel
            try:
                text = f.read_text(encoding="utf-8", errors="ignore")
            except OSError:
                continue
            m = _VERSION_RE.search(text)
            if m:
                return m.group(1)
    return None


def lerobot_python(probe="import lerobot.replay"):
    """Interpreter that can actually import LeRobot (may differ from GUI's).

    The GUI can run on a bare Python (cv2+numpy only) while LeRobot lives in a
    different venv. Resolve from the lerobot-replay console script's sibling
    python.exe first, then LEROBOT_PYTHON, then the current interpreter. Returns
    None if no candidate can import *probe* — callers must handle that.
    """
    import subprocess as _sp
    key = str(probe)
    if key in _PYTHON_PROBE_CACHE:
        return _PYTHON_PROBE_CACHE[key]
    candidates = _candidate_pythons()
    found = None
    for python in candidates:
        try:
            got = _sp.run([python, "-c", probe], capture_output=True, timeout=20)
            if got.returncode == 0:
                found = python
                break
        except (OSError, _sp.TimeoutExpired):
            pass
    # Probing every drive on EVERY replay precheck made the UI look frozen.
    # Cache positives only: a transient failure (busy interpreter, momentary
    # import error) must not disable a working environment for the rest of the
    # session — and tests that force a failure then restore it need to see the
    # restored state too.
    if found is not None:
        _PYTHON_PROBE_CACHE[key] = found
    return found


def lerobot_python_for_version(version, probe="import lerobot"):
    """Interpreter whose installed LeRobot writes ``version`` datasets.

    A machine can have both a v2.1 (0.3.3) and a v3 (0.7+) environment. The GUI
    itself may run on either, so creation and replay must be dispatched to the
    interpreter that actually has the requested codebase version.

    FAST PATH FIRST: read CODEBASE_VERSION straight from each candidate's
    site-packages. Importing lerobot just to ask its version loads torch and
    takes seconds per candidate — with a bare-Python GUI (the common real-world
    case) that scan could take MINUTES before creating a dataset. File reads
    make it sub-second.
    """
    want = str(version or "").strip()
    if not want.startswith("v"):
        return None
    def match(python):
        try:
            if installed_lerobot_version(python) != want:
                return False
            # When the caller needs `lerobot.replay`, a version match alone is
            # not enough: some v3 forks ship the dataset code but no replay.
            if "lerobot.replay" in probe and not _has_lerobot_file(
                    python, "lerobot/replay.py"):
                return False
            return True
        except OSError:
            return False

    fast = _candidate_pythons(fast=True)
    for python in fast:
        if match(python):
            _PYTHON_PROBE_CACHE[probe + "\n#version=" + want] = python
            return python
    seen = set(fast)
    for python in _candidate_pythons():
        if python in seen:
            continue
        if match(python):
            _PYTHON_PROBE_CACHE[probe + "\n#version=" + want] = python
            return python
    # Unusual layout: probe only the explicit/user candidates, never all drives.
    explicit = [p for p in (os.environ.get("SO101_PYTHON"),
                            os.environ.get("LEROBOT_PYTHON"),
                            sys.executable) if p]
    code = probe + "\n" + (
        "import sys\n"
        "try:\n"
        "    from lerobot.datasets.dataset_metadata import CODEBASE_VERSION as C\n"
        "except ImportError:\n"
        "    from lerobot.datasets.lerobot_dataset import CODEBASE_VERSION as C\n"
        "sys.exit(0 if C == %r else 1)\n" % want
    )
    import subprocess as _sp
    for python in dict.fromkeys(explicit):
        try:
            got = _sp.run([python, "-c", code], capture_output=True, timeout=8)
            if got.returncode == 0:
                return python
        except (OSError, _sp.TimeoutExpired):
            continue
    return None


# -------------------------------------------------------------- diagnostics
def describe_environment():
    """One-shot summary for the UI / bug reports (no secrets, no imports)."""
    tool = resolve_lerobot_tool("lerobot-replay")
    return {
        "platform": sys.platform,
        "python": sys.executable,
        "repo_root": str(ROOT),
        "config_dir": str(config_dir()),
        "data_dir": str(data_dir()),
        "calibration_dir": str(calibration_dir()),
        "repo_namespace": repo_namespace(),
        "lerobot_replay": " ".join(tool["command"]),
        "lerobot_replay_source": tool["source"],
        "serial_ports": serial_ports(),
        "suggested_port": guess_robot_port(),
    }
