@echo off
REM TentaPick gesture control (Windows). First run: makes a Python environment here, installs MediaPipe and
REM OpenCV, downloads the hand model. Arguments are passed on, e.g.  run_gestures.bat --host 172.20.1.5
cd /d %~dp0
where py >nul 2>nul
if errorlevel 1 (
  echo Python is not installed. Install it once, then run this again:
  echo   winget install -e --id Python.Python.3.12
  echo or from https://www.python.org/downloads/ with "Add python.exe to PATH" ticked.
  pause
  exit /b 1
)
if not exist .venv\Scripts\python.exe (
  echo Setting up the Python environment, this takes a few minutes the first time ...
  py -3 -m venv .venv
)
.venv\Scripts\python -c "import mediapipe, cv2" >nul 2>nul
if errorlevel 1 (
  .venv\Scripts\python -m pip install --upgrade pip
  .venv\Scripts\python -m pip install -r requirements.txt
)
.venv\Scripts\python tentapick_gestures.py %*
pause
