@echo off
chcp 65001 >nul
cd /d "%~dp0"

rem 没把 gcc 加进 PATH 时，用本机 MinGW 的
where gcc >nul 2>nul
if errorlevel 1 set "PATH=F:\MinGW\bin;%PATH%"

echo === 编译 PC 回归（不接板子）===
gcc -std=c11 -O2 -Wall -Wextra -Wshadow -DRC_HOST_TEST -I. -I..\..\User\Inc sim_main.c ^
    ..\..\User\Src\motor.c ..\..\User\Src\motors.c ..\..\User\Src\pid.c ^
    ..\..\User\Src\rc_map.c ..\..\User\Src\remote_control.c -o sim.exe
if errorlevel 1 (
    echo.
    echo 编译失败：确认 gcc 可用（MinGW / TDM-GCC 都行）
    pause
    exit /b 1
)

echo === 运行 ===
sim.exe
echo.
echo 退出码：%errorlevel%（0 = 全部通过）
pause
