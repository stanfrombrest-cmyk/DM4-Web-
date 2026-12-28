@echo off
setlocal
title Modbus Sniffer - setup (dependencies + desktop shortcut)

echo ==============================================
echo  Modbus Sniffer GUI - one-time setup for Windows
echo ==============================================
echo.

rem ---------- 1. Find Python ----------------------------------------------------
set "PY="
where py >nul 2>nul && set "PY=py -3"
if not defined PY (
    where python >nul 2>nul && set "PY=python"
)
if not defined PY (
    echo [ERROR] Python not found.
    echo.
    echo Install Python 3.9+ from https://www.python.org/downloads/
    echo and enable "Add python.exe to PATH" during installation,
    echo then run this file again.
    echo.
    pause
    exit /b 1
)

for /f "delims=" %%i in ('%PY% -c "import sys; print(sys.executable)"') do set "PY_EXE=%%i"
if not defined PY_EXE (
    echo [ERROR] Cannot get python.exe path.
    pause
    exit /b 1
)
echo Found Python: %PY_EXE%
%PY% --version
echo.

rem ---------- 2. Install dependencies ------------------------------------------
echo [1/3] Checking dependencies (pyserial, PySide6)...
%PY% -c "import serial, PySide6" 2>nul
if errorlevel 1 (
    echo       Installing, please wait ^(1-2 minutes^)...
    %PY% -m pip install --upgrade pyserial PySide6-Essentials
    if errorlevel 1 (
        echo.
        echo [ERROR] pip install failed. Check internet connection,
        echo         or install manually:
        echo         %PY% -m pip install pyserial PySide6-Essentials
        echo.
        pause
        exit /b 1
    )
) else (
    echo       Already installed - OK.
)
echo.

rem ---------- 3. Create desktop shortcuts --------------------------------------
echo [2/3] Creating desktop shortcut "Modbus Sniffer GUI" (no console window)...
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0make_shortcut_windows.ps1" -PyExe "%PY_EXE%" -ScriptPath "%~dp0modbus_sniffer.py" -WorkDir "%~dp0"
if errorlevel 1 (
    echo [ERROR] Shortcut creation failed - see message above.
    pause
    exit /b 1
)

echo [3/3] Creating shortcut "Modbus Sniffer (console)" for diagnostics...
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0make_shortcut_windows.ps1" -PyExe "%PY_EXE%" -ScriptPath "%~dp0modbus_sniffer.py" -WorkDir "%~dp0" -Name "Modbus Sniffer (console)" -ConsoleMode
echo.

echo ==============================================
echo  Done!
echo.
echo  Two shortcuts are now on your Desktop:
echo    * Modbus Sniffer GUI        - normal launch, no console window
echo    * Modbus Sniffer (console)  - same, but console shows error text
echo.
echo  If the GUI window does not open, run
echo  run_gui_windows.bat and read the error message.
echo ==============================================
echo.
pause
