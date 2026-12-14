@echo off
rem Crab Studio setup for a new computer: finds (or installs) Python 3.12, then creates crab\.venv with the Python
rem packages and downloads the 3D viewer library. Needs internet, a few minutes the first time. Run it again any time.
cd /d "%~dp0..\.."
set "PY="
set "CHK=import sys; sys.exit(0 if (3,10)<=sys.version_info[:2]<=(3,12) else 1)"
for %%v in (3.12 3.11 3.10) do if not defined PY (py -%%v -c "%CHK%" >nul 2>&1 && set "PY=py -%%v")
if not defined PY (python -c "%CHK%" >nul 2>&1 && set "PY=python")
if not defined PY if exist "%LOCALAPPDATA%\Programs\Python\Python312\python.exe" set "PY="%LOCALAPPDATA%\Programs\Python\Python312\python.exe""
if not defined PY (
  echo Python 3.10-3.12 not found. Installing Python 3.12 with winget...
  winget install -e --id Python.Python.3.12 --scope user --silent --accept-package-agreements --accept-source-agreements
  if exist "%LOCALAPPDATA%\Programs\Python\Python312\python.exe" set "PY="%LOCALAPPDATA%\Programs\Python\Python312\python.exe""
)
if not defined PY (
  echo Python could not be installed automatically. Install Python 3.12 from python.org and run this again.
  pause
  exit /b 1
)
echo Using %PY%
%PY% -u app\install.py
echo.
echo Setup finished. Start Crab Studio with "Start Crab Studio.cmd" in the crab folder.
pause
