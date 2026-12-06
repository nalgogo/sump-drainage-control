@echo off
setlocal
chcp 65001 >nul
set "PYTHONUTF8=1"
cd /d "%~dp0"
if exist "%~dp0.venv\Scripts\python.exe" goto usevenv
py -3 -c "import sys" >nul 2>nul
if not errorlevel 1 goto usepy
python -c "import sys; assert sys.version_info.major == 3" >nul 2>nul
if not errorlevel 1 goto usepython
echo Python 3 was not found. Install Python 3, then run DEMO.cmd again.
goto done
:usevenv
set "PYCMD=.venv\Scripts\python.exe"
goto check
:usepy
set "PYCMD=py -3"
goto check
:usepython
set "PYCMD=python"
:check
%PYCMD% -c "from serial import Serial; from serial.tools import list_ports" >nul 2>nul
if not errorlevel 1 goto start
echo Installing pyserial for the USB connection...
%PYCMD% -m pip install -r "%~dp0requirements.txt"
if errorlevel 1 goto done
:start
%PYCMD% -u "%~dp0demo_console.py" %*
:done
pause
