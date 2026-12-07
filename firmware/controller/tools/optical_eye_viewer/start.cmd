@echo off
setlocal
set "VIEWER_PY=%USERPROFILE%\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"
if not exist "%VIEWER_PY%" set "VIEWER_PY=%USERPROFILE%\.platformio\penv\Scripts\pythonw.exe"
if not exist "%VIEWER_PY%" set "VIEWER_PY=%USERPROFILE%\.platformio\penv\Scripts\python.exe"
if not exist "%VIEWER_PY%" (
  echo Python runtime not found. Install the existing PlatformIO environment first.
  pause
  exit /b 1
)
start "" "%VIEWER_PY%" -X utf8 "%~dp0viewer.py" %*
