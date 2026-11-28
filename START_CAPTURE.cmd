@echo off
setlocal
cd /d "%~dp0"

echo ============================================
echo   SO-101 data collection - headless recorder
echo ============================================
echo.

rem ---- configure here, or export the same names before running ------------
rem   SO101_CAMERA_URL   MJPEG/RTSP stream, e.g. http://<phone-ip>:8080/stream
rem   SO101_DATASET      folder name under data\  (default: so101_box_a)
rem   SO101_PYTHON       interpreter that has LeRobot installed
set "CAMERA_URL=%SO101_CAMERA_URL%"
set "DATASET=%SO101_DATASET%"
if not defined DATASET set "DATASET=so101_box_a"

set "PY=%SO101_PYTHON%"
if not defined PY if exist "%CD%\.venv\Scripts\python.exe" set "PY=%CD%\.venv\Scripts\python.exe"
if not defined PY if exist "%CD%\.venv-so101-hardware\Scripts\python.exe" set "PY=%CD%\.venv-so101-hardware\Scripts\python.exe"
if not defined PY for /f "delims=" %%I in ('where python 2^>nul') do if not defined PY set "PY=%%I"

if not defined PY (
  echo [ERROR] Python not found. Install Python 3.10+ and LeRobot,
  echo         or set SO101_PYTHON to that interpreter.
  pause
  exit /b 1
)
if not defined CAMERA_URL (
  echo [ERROR] No camera configured.
  echo         Set SO101_CAMERA_URL, e.g.
  echo         set SO101_CAMERA_URL=http://<camera-ip>:8080/stream
  echo         or pass --camera-index 0 to use a USB camera.
  echo.
  pause
  exit /b 1
)

echo Python:  %PY%
echo Camera:  %CAMERA_URL%
echo Dataset: data\%DATASET%  ^(existing data is resumed, not overwritten^)
echo.
echo Keys: s=start e=save r=discard q=quit
echo Keep this window open while collecting.
echo.

"%PY%" -m scripts.pico_record_act --camera-url "%CAMERA_URL%" --repo-id "user/%DATASET%" --dataset-root "data/%DATASET%" %*
echo.
echo Recorder exited. Check output above.
pause
