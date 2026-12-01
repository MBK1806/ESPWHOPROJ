@echo off
setlocal
where py >nul 2>&1
if not errorlevel 1 (
  py -3 "%~dp0pedestrian_control.py" %*
  exit /b
)
where python >nul 2>&1
if not errorlevel 1 (
  python "%~dp0pedestrian_control.py" %*
  exit /b
)
for /d %%D in ("C:\Espressif\python_env\idf*") do if exist "%%~fD\Scripts\python.exe" (
  "%%~fD\Scripts\python.exe" "%~dp0pedestrian_control.py" %*
  exit /b
)
echo Python not found. Install Python 3.11 and enable Add Python to PATH.
start "" "https://www.python.org/downloads/windows/"
exit /b 1
