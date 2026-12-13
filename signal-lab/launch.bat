@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  if not exist "wheels" goto setup
  python -m venv .venv
  if errorlevel 1 goto failed
)
if exist "wheels" (
  ".venv\Scripts\python.exe" -m pip install --no-index --find-links wheels --disable-pip-version-check -q -r requirements.txt
  if errorlevel 1 goto failed
)
if not exist "frontend\dist\index.html" goto setup
".venv\Scripts\python.exe" -B launch.py
if errorlevel 1 goto failed
exit /b 0
:setup
echo Run setup.bat once from a source checkout or use the offline bundle. See README.md.
:failed
pause
exit /b 1