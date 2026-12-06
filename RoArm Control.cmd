@echo off
setlocal
cd /d "%~dp0"

set "clanki_python=python"
where py.exe >nul 2>&1 && set "clanki_python=py -3"
%clanki_python% -c "import tkinter, serial" >nul 2>&1
if errorlevel 1 (
    echo RoArm Control requires Python 3 with Tkinter and pyserial.
    echo If Python is installed, load pyserial with: %clanki_python% -m pip install -r requirements-motor-control.txt
    pause
    exit /b 1
)

%clanki_python% -c "from pathlib import Path; import subprocess, sys; subprocess.Popen([str(Path(sys.executable).with_name('pythonw.exe')), '-B', 'roarm_control.py'])"
if errorlevel 1 pause
