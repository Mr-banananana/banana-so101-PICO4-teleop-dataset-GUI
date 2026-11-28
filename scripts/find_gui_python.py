"""Print the best Python interpreter for the capture GUI (stdlib only).

The launcher scripts call this so no absolute path to a personal virtualenv is
shipped with the project.

* no ``--format``: prefer cv2 + numpy + a working lerobot.replay; fall back to
  cv2 + numpy only (the GUI still starts and explains what is missing).
* ``--format v2.1|v3.0``: prefer cv2 + numpy + a LeRobot that WRITES that
  version. This is what the launcher's startup version prompt uses.
"""
import argparse
import sys
from pathlib import Path

# Work whether launched as `python -m scripts.find_gui_python` (package on path)
# or `python scripts/find_gui_python.py` (scripts dir on path, no package).
try:
    from scripts import runtime_env
except ImportError:
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    import runtime_env  # noqa: E402

BEST = "import cv2, numpy, lerobot.replay\nimport lerobot.datasets.lerobot_dataset"
MINIMAL = "import cv2, numpy"


def version_probe(version):
    return (
        "import cv2, numpy\n"
        "import sys\n"
        "try:\n"
        "    from lerobot.datasets.dataset_metadata import CODEBASE_VERSION as C\n"
        "except ImportError:\n"
        "    from lerobot.datasets.lerobot_dataset import CODEBASE_VERSION as C\n"
        f"sys.exit(0 if C == {version!r} else 1)\n"
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--format", choices=("v2.1", "v3.0", "auto"), default="auto")
    args = ap.parse_args()

    if args.format in ("v2.1", "v3.0"):
        # Fast path: read versions from disk; only fall back to an import probe
        # for unusual layouts (e.g. a .pth that points at LeRobot elsewhere).
        found = runtime_env.lerobot_python_for_version(
            args.format,
            probe="import cv2, numpy\nimport lerobot.datasets.lerobot_dataset")
        if not found:
            found = runtime_env.lerobot_python(version_probe(args.format))
        print(found or "")
        return 0

    print(runtime_env.lerobot_python(BEST)
          or runtime_env.lerobot_python(MINIMAL) or "")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
