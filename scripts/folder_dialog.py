"""OS-native folder chooser, in its OWN process.

Run as its own process so Tk (and therefore the native IFileDialog / NSOpenPanel
/ GTK chooser) owns the process main thread. The capture GUI is a threaded HTTP
server; creating Tk there made the modal dialog hang without ever showing a
window on Windows. See ``runtime_env.NativeFolderPicker`` for the caller.

Two modes:
* default (single shot): ``python folder_dialog.py [initial]`` prints the chosen
  path and exits. Kept for tests and as a fallback.
* ``--serve``: keep Tk initialised and loop on stdin — each line is an initial
  directory, each call opens the dialog almost instantly because the slow Tk
  startup happens once. This is the path used by the GUI's 📁 button.
"""
import sys
from pathlib import Path


def _choose(root, initial):
    import tkinter as tk
    from tkinter import filedialog

    options = {"title": "选择文件夹", "parent": root, "mustexist": True}
    if initial and Path(initial).is_dir():
        options["initialdir"] = str(initial)
    try:
        return filedialog.askdirectory(**options) or ""
    except Exception:                                # noqa: BLE001
        return ""


def serve():
    import tkinter as tk

    root = tk.Tk()
    root.withdraw()
    try:
        root.attributes("-topmost", True)
    except tk.TclError:
        pass
    root.update()
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except AttributeError:
        pass
    # Signal "server ready" so the caller knows Tk is initialised.
    sys.stdout.write("READY\n")
    sys.stdout.flush()
    for line in sys.stdin:
        initial = line.strip()
        chosen = _choose(root, initial)
        sys.stdout.write((chosen or "") + "\n")
        sys.stdout.flush()
    try:
        root.destroy()
    except tk.TclError:
        pass


def main():
    if "--serve" in sys.argv:
        serve()
        return 0
    import tkinter as tk

    initial = sys.argv[1] if len(sys.argv) > 1 else ""
    root = tk.Tk()
    root.withdraw()
    try:
        root.attributes("-topmost", True)
    except tk.TclError:
        pass
    root.update()
    chosen = _choose(root, initial)
    try:
        root.destroy()
    except tk.TclError:
        pass
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except AttributeError:
        pass
    print(chosen or "", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
