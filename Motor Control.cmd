@echo off
setlocal
cd /d "%~dp0"

set "clanki_python=python"
where py.exe >nul 2>&1 && set "clanki_python=py -3"
%clanki_python% -c "import sys" >nul 2>&1
if errorlevel 1 (
    echo Python 3 is required to open Clanki Motor Control.
    pause
    exit /b 1
)

%clanki_python% -c "import tkinter, serial" >nul 2>&1
if errorlevel 1 (
    echo Clanki Motor Control requires Python with Tkinter and pyserial.
    echo Install pyserial with: %clanki_python% -m pip install pyserial
    pause
    exit /b 1
)

%clanki_python% -c "from pathlib import Path; import subprocess, sys; subprocess.Popen([str(Path(sys.executable).with_name('pythonw.exe')), '-B', 'motor_control.py'])"
if errorlevel 1 pause
