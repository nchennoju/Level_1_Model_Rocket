@echo off
setlocal
cd /d "%~dp0"
set "PY=.venv\Scripts\python.exe"
if not exist "%PY%" set "PY=..\GS_GUI_V2\.venv\Scripts\python.exe"
if not exist "%PY%" (
  echo See README.md for standalone setup.
  pause
  exit /b 1
)
"%PY%" -B main.py %*
if errorlevel 1 pause