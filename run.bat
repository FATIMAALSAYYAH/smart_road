@echo off
REM Run script for Windows using MSYS2 MinGW

echo ========================================
echo Smart Road Simulation
echo ========================================
echo.
echo Controls:
echo   R     - Reset simulation (clears all, enables random spawning)
echo   UP    - Spawn vehicle from South
echo   DOWN  - Spawn vehicle from North
echo   LEFT  - Spawn vehicle from East
echo   RIGHT - Spawn vehicle from West
echo   ESC   - Toggle statistics
echo   Q     - Quit
echo.
echo Press 'R' to test the reset functionality!
echo.
echo ========================================
echo.

REM Check if MSYS2 is installed
if not exist "C:\msys64\msys2_shell.cmd" (
    echo ERROR: MSYS2 not found at C:\msys64\
    echo Please install MSYS2 from https://www.msys2.org/
    pause
    exit /b 1
)

REM Check if executable exists
if not exist "target\debug\smart-road.exe" (
    echo ERROR: Executable not found!
    echo Please build the project first by running: build.bat
    echo.
    pause
    exit /b 1
)

echo Starting simulation...
echo.

C:\msys64\msys2_shell.cmd -mingw64 -defterm -no-start -here -c "cargo run"

