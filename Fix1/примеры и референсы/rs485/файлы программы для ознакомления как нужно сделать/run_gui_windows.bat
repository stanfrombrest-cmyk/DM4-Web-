@echo off
setlocal
title Modbus Sniffer GUI (console mode)
cd /d "%~dp0"

rem ---------- Find Python -------------------------------------------------------
set "PY="
where py >nul 2>nul && set "PY=py -3"
if not defined PY (
    where python >nul 2>nul && set "PY=python"
)
if not defined PY (
    echo [ERROR] Python not found.
    echo         Install Python from https://www.python.org/downloads/
    echo         and enable "Add python.exe to PATH" during setup.
    echo.
    pause
    exit /b 1
)

rem ---------- Dependencies ------------------------------------------------------
%PY% -c "import serial, PySide6" 2>nul
if errorlevel 1 (
    echo Installing dependencies, please wait...
    %PY% -m pip install pyserial PySide6-Essentials
)

echo Starting Modbus Sniffer GUI...
echo (this console window shows error messages; you can minimize it)
echo.
%PY% modbus_sniffer.py --gui

echo.
echo GUI closed, exit code %errorlevel%.
echo If the GUI did not start, read or copy the error text above.
pause
