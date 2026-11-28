#!/usr/bin/env sh
# SO-101 ACT capture GUI launcher (Linux / macOS).
# Windows users: double-click 启动采集GUI.cmd instead.
#
# Picks the first Python that can actually import the GUI's deps:
#   SO101_PYTHON -> .venv -> .venv-so101-hardware -> python3 -> python
# Extra arguments are forwarded to scripts.capture_gui.
set -u
cd "$(dirname "$0")" || exit 1

# Startup framework choice: the running interpreter must match the dataset
# version you want to collect (v2.1 = lerobot 0.3.3, v3.0 = lerobot 0.7+).
FMT=auto
FMTARG=""
if [ "$#" -eq 0 ] && [ -t 0 ]; then
  echo "Which LeRobot framework do you want to run?"
  echo "  1. V2.1  (lerobot 0.3.3, recommended)"
  echo "  2. V3.0  (lerobot 0.7+)"
  echo "  3. Auto  (use whatever is installed)"
  printf "Enter 1/2/3 [1]: "
  read -r VC || VC=""
  case "${VC:-1}" in
    2) FMT=v3.0 ;;
    3) FMT=auto ;;
    *) FMT=v2.1 ;;
  esac
fi
[ "$FMT" = "v2.1" ] && FMTARG="--dataset-format v2.1"
[ "$FMT" = "v3.0" ] && FMTARG="--dataset-format v3.0"
echo "[0/2] Framework: $FMT"
echo

PY=""
PY_FB=""
probe() {
  [ -n "$PY" ] && return 0
  [ -n "${1:-}" ] || return 0
  [ -x "$1" ] || return 0
  if ! "$1" -c "import cv2, numpy" >/dev/null 2>&1; then
    echo "      skip  $1  (no OpenCV/numpy)"
    return 0
  fi
  # Prefer an interpreter that also has LeRobot; keep the rest as fallback.
  if "$1" -c "import lerobot.replay" >/dev/null 2>&1; then
    echo "      USE   $1"
    PY="$1"
  elif [ -z "$PY_FB" ]; then
    echo "      ok    $1  (no LeRobot - kept as fallback)"
    PY_FB="$1"
  else
    echo "      ok    $1  (no LeRobot - already have a fallback)"
  fi
  return 0
}

echo "[1/2] Looking for a Python with OpenCV + numpy..."
probe "${SO101_PYTHON:-}"
if [ -f python_path.txt ]; then
  probe "$(head -n 1 python_path.txt)"
fi
probe ".venv/bin/python"
probe ".venv-so101-hardware/bin/python"
probe "../.venv/bin/python"
probe "../.venv-so101-hardware/bin/python"
for candidate in python3 python; do
  probe "$(command -v "$candidate" 2>/dev/null || true)"
done
# Portable discovery: a stdlib-only helper scans venvs under the project, the
# home dir and (on Windows) all drive roots. No personal path is shipped.
BOOT="${SO101_PYTHON:-}"
[ -z "$BOOT" ] && BOOT="$(command -v python3 2>/dev/null || command -v python 2>/dev/null || true)"
if [ -n "$BOOT" ]; then
  if [ "$FMT" = "auto" ]; then
    probe "$("$BOOT" scripts/find_gui_python.py 2>/dev/null | head -n 1)"
  else
    FOUND="$("$BOOT" scripts/find_gui_python.py --format "$FMT" 2>/dev/null | head -n 1)"
    if [ -n "$FOUND" ]; then
      PY="$FOUND"
    else
      echo "[WARN] No Python with LeRobot $FMT found; using the best available."
    fi
  fi
fi
[ -z "$PY" ] && PY="$PY_FB"

if [ -z "$PY" ]; then
  echo
  echo "[ERROR] None of the Pythons above can import OpenCV + numpy." >&2
  echo "  Fastest fix - point this script at the Python you already use:" >&2
  echo "    export SO101_PYTHON=/path/to/python" >&2
  echo "  or put that path (one line) in python_path.txt next to this script." >&2
  echo "  Or install the deps: <python3> -m pip install -r requirements.txt" >&2
  exit 1
fi

echo
echo "[2/2] Using: $PY"
if ! "$PY" -c "import lerobot" >/dev/null 2>&1; then
  echo "[WARN] LeRobot is not importable by this Python - recording/replay will fail."
  echo "       Already have a LeRobot env?  export SO101_PYTHON=/path/to/that/python"
  echo "       Or install it here: $PY -m pip install 'lerobot==0.3.3'"
  echo
fi
echo "Browser opens automatically. Manual URL: http://127.0.0.1:8765/"
echo "Cameras: add them in the Camera tab (USB auto-detect or stream URL)."
echo "Config:  configs/cameras.json + configs/datasets.json (or SO101_CONFIG_DIR)"
echo

exec "$PY" -m scripts.capture_gui --port 8765 $FMTARG "$@"
