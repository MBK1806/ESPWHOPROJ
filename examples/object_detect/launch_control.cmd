@echo off
setlocal
py -3.11 -c "import sys; assert sys.version_info[:2]==(3,11)" >nul 2>&1
if not errorlevel 1 goto runpy
python -c "import sys; assert sys.version_info[:2]==(3,11)" >nul 2>&1
if not errorlevel 1 goto runpython
if exist "%LocalAppData%\Programs\Python\Python311\python.exe" goto runlocal
for /d %%D in ("C:\Espressif\python_env\idf*py3.11*") do if exist "%%~fD\Scripts\python.exe" (
  "%%~fD\Scripts\python.exe" "%~dp0pedestrian_control.py" %*
  exit /b
)
echo Python 3.11 is required. Internet access is needed for installation.
choice /c YN /n /m "Install Python 3.11 using winget? [Y/N] "
if errorlevel 2 exit /b 1
where winget >nul 2>&1
if errorlevel 1 goto manual
winget install --id Python.Python.3.11 --exact --source winget --scope user --accept-package-agreements --accept-source-agreements
if errorlevel 1 goto manual
if exist "%LocalAppData%\Programs\Python\Python311\python.exe" goto runlocal
py -3.11 -c "import sys" >nul 2>&1
if not errorlevel 1 goto runpy
echo Installation finished. Restart VS Code and press Ctrl+Shift+B again.
exit /b 0
:manual
echo Automatic installation unavailable. Install Python 3.11 manually and restart VS Code.
start "" "https://www.python.org/downloads/windows/"
exit /b 1
:runpy
py -3.11 "%~dp0pedestrian_control.py" %*
exit /b
:runpython
python "%~dp0pedestrian_control.py" %*
exit /b
:runlocal
"%LocalAppData%\Programs\Python\Python311\python.exe" "%~dp0pedestrian_control.py" %*
exit /b
