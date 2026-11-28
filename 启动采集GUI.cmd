@echo off
setlocal EnableExtensions EnableDelayedExpansion
cd /d "%~dp0"

echo ============================================
echo   SO-101 ACT capture GUI
echo ============================================
echo.

rem ======================================================================
rem  Startup framework choice. The GUI can write v2.1 (lerobot 0.3.3) or
rem  v3.0 (lerobot 0.7+) datasets, but the RUNNING interpreter must match the
rem  version you want to collect. Ask before probing so we can pick the right
rem  venv instead of silently starting the wrong one.
rem ======================================================================
set "FMT=auto"
set "FMTARG="
if "%~1"=="" (
  echo Which LeRobot framework do you want to run?
  echo   1. V2.1  ^(lerobot 0.3.3, recommended^)
  echo   2. V3.0  ^(lerobot 0.7+^)
  echo   3. Auto  ^(use whatever is installed^)
  set /p "VC=Enter 1/2/3 [1]: "
  if not defined VC set "FMT=v2.1"
  if "!VC!"=="1" set "FMT=v2.1"
  if "!VC!"=="2" set "FMT=v3.0"
  if "!VC!"=="3" set "FMT=auto"
)
if /i "!FMT!"=="v2.1" set "FMTARG=--dataset-format v2.1"
if /i "!FMT!"=="v3.0" set "FMTARG=--dataset-format v3.0"
echo [0/2] Framework: !FMT!
echo.

rem ======================================================================
rem  Pick a Python that can actually run this GUI.
rem  Hard requirement: cv2 + numpy. Preference: one that also has LeRobot.
rem  Nothing is hard-coded to a machine — see the search order below.
rem ======================================================================
set "PY="
set "PY_FB="
echo [1/2] Looking for a Python with OpenCV + numpy...

rem 1) explicit hints: env var, or python_path.txt next to this file
call :probe "%SO101_PYTHON%"
if exist "%~dp0python_path.txt" (
  set /p PY_HINT=<"%~dp0python_path.txt"
  call :probe "!PY_HINT!"
)

rem 2) virtualenvs inside this folder, and next to it (common layouts)
call :probe "%CD%\.venv\Scripts\python.exe"
call :probe "%CD%\.venv-so101-hardware\Scripts\python.exe"
call :probe "%CD%\..\.venv\Scripts\python.exe"
call :probe "%CD%\..\.venv-so101-hardware\Scripts\python.exe"

rem 3) the Python Launcher's default interpreter
for /f "delims=" %%I in ('py -3 -c "import sys;print(sys.executable)" 2^>nul') do call :probe "%%I"

rem 4) standard per-user and machine-wide install locations
for /d %%D in ("%LOCALAPPDATA%\Programs\Python\Python3*") do call :probe "%%D\python.exe"
for /d %%D in ("%ProgramFiles%\Python3*") do call :probe "%%D\python.exe"
for /d %%D in ("C:\Python3*") do call :probe "%%D\python.exe"

rem 5) whatever "python" resolves to on PATH
for /f "delims=" %%I in ('where python 2^>nul') do call :probe "%%I"

rem 6) portable discovery: any bootstrap Python runs our stdlib-only helper,
rem    which scans drives/venvs for cv2+numpy (+ lerobot.replay when possible).
rem    This is why no machine-specific python_path.txt is shipped.
rem    Use the cv2 fallback as the bootstrap (never the WindowsApps stub, which
rem    redirects to the Store and silently drops the helper output).
set "BOOT=%SO101_PYTHON%"
if defined BOOT if not exist "%BOOT%" set "BOOT="
if not defined BOOT if defined PY_FB set "BOOT=%PY_FB%"
set "FMT_OPT="
if /i "!FMT!"=="v2.1" set "FMT_OPT=--format v2.1"
if /i "!FMT!"=="v3.0" set "FMT_OPT=--format v3.0"
set "CHOICE_FILE=%~dp0scripts\.python_choice.tmp"
set "CHOICE_ERR=%~dp0scripts\.python_choice.err"
if defined BOOT (
  rem Redirect to a file instead of `for /f`: cmd re-parses a for-command line,
  rem and a project path containing Chinese characters can get mangled there
  rem (the helper then "returns nothing" even though it works when run by hand).
  if defined FMT_OPT (
    "%BOOT%" "%~dp0scripts\find_gui_python.py" !FMT_OPT! > "%CHOICE_FILE%" 2> "%CHOICE_ERR%"
  ) else (
    "%BOOT%" "%~dp0scripts\find_gui_python.py" > "%CHOICE_FILE%" 2> "%CHOICE_ERR%"
  )
  set /p PY=<"%CHOICE_FILE%"
  del "%CHOICE_FILE%" >nul 2>nul
)
if defined FMT_OPT if not defined PY (
  echo.
  if exist "%CHOICE_ERR%" (
    echo [debug] Interpreter probe output:
    type "%CHOICE_ERR%"
  )
  echo [WARN] No Python with LeRobot !FMT! was found.
  echo        Install it, or point this script at it once:
  echo          setx SO101_PYTHON "C:\path\to\python.exe"
  echo        Continuing with the best available Python...
  echo.
)
if exist "%CHOICE_ERR%" del "%CHOICE_ERR%" >nul 2>nul

rem A candidate without LeRobot can still open the GUI (recording would fail),
rem so keep it only as a fallback and let the warning below explain it.
if not defined PY if defined PY_FB set "PY=%PY_FB%"

if not defined PY (
  echo.
  echo [ERROR] None of the Pythons above can import OpenCV + numpy.
  echo.
  echo   Fastest fix - point this script at the Python you already use:
  echo     setx SO101_PYTHON "C:\path\to\python.exe"
  echo   or create python_path.txt next to this .cmd containing that one path.
  echo.
  echo   Or install the dependencies into a Python on PATH:
  echo     python -m pip install -r requirements.txt
  echo.
  set /p "PY=  Paste the full path to python.exe and press Enter (blank = quit): "
  if defined PY (
    call :probe "!PY!"
    if not defined PY if defined PY_FB set "PY=%PY_FB%"
  )
)

if not defined PY (
  echo.
  echo Nothing selected. See README.md "快速开始" for setup.
  pause
  exit /b 1
)

echo.
echo [2/2] Using: %PY%
"%PY%" -c "import lerobot" >nul 2>nul
if errorlevel 1 (
  echo [WARN] LeRobot is not importable by this Python - recording/replay will fail.
  echo        Already have a LeRobot environment? Point this script at it once:
  echo          setx SO101_PYTHON "C:\path\to\that\python.exe"
  echo        Or install LeRobot here: "%PY%" -m pip install "lerobot==0.3.3"
  echo.
)
"%PY%" -c "import serial" >nul 2>nul
if errorlevel 1 (
  echo [WARN] pyserial is missing - serial-port detection and replay will fail.
  echo        "%PY%" -m pip install pyserial
  echo.
)

echo Browser opens automatically. Manual URL: http://127.0.0.1:8765/
echo.
echo Cameras: add them in the Camera tab (USB auto-detect or stream URL).
echo Datasets: create/switch in the Dataset tab. Last choice is remembered.
echo Config:   configs\cameras.json + configs\datasets.json (or SO101_CONFIG_DIR)
echo Keep this window open while collecting; close it to stop the GUI.
echo.

"%PY%" -m scripts.capture_gui --port 8765 !FMTARG! %*
echo.
echo GUI exited. See messages above.
pause
exit /b 0

rem ----------------------------------------------------------------------
rem :probe <path> - accept the first interpreter that imports cv2+numpy.
rem Prints why a candidate was skipped, so a failure is never a black box.
rem ----------------------------------------------------------------------
:probe
if defined PY exit /b 0
if "%~1"=="" exit /b 0
if not exist "%~1" exit /b 0
"%~1" -c "import cv2, numpy" >nul 2>nul
if errorlevel 1 (
  echo       skip  %~1  ^(no OpenCV/numpy^)
  exit /b 0
)
rem Check for lerobot.replay, not just `import lerobot`: a venv can have a
rem v3 lerobot fork on sys.path via .pth that imports but has no replay module
rem and cannot read our v2.1 datasets.
"%~1" -c "import lerobot.replay" >nul 2>nul
if not errorlevel 1 (
  echo       USE   %~1
  set "PY=%~1"
  exit /b 0
)
if not defined PY_FB (
  echo       ok    %~1  ^(no LeRobot - kept as fallback^)
  set "PY_FB=%~1"
) else (
  echo       ok    %~1  ^(no LeRobot - already have a fallback^)
)
exit /b 0
