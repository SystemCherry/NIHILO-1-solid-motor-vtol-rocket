@echo off
title NIHILO-1 / VESPER TVC v6.2 - One-Stop Flight Test Simulator
cd /d "%~dp0"

:MENU
cls
echo ==============================================================================
echo   NIHILO-1 / VESPER TVC v6.2 - FLIGHT TEST SIMULATOR ^& FIRMWARE SUITE
echo ==============================================================================
echo.
echo   This launcher runs the EXACT C++17 ESP32-S3 flight computer code inside
echo   the 6-DOF rocket physics simulator (auto-compiles if C++ files changed).
echo.
echo   [1] Run Baseline Flight Test + Generate ^& Open Diagnostics Plot
echo   [2] Run 9-Scenario Hardware ^& Fault Stress Suite
echo   [3] Run 10-Seed Monte Carlo Sweep
echo   [4] Run C++17 Firmware Unit Tests (IK/FK, Kalman, FSM, COBS HIL)
echo   [5] Run Servo Step-Response Bench Characterization
echo   [6] Live ESP32-S3 Hardware-in-the-Loop (USB-Serial HIL)
echo   [Q] Quit
echo.
set /p choice=Select an option [1-6, Q]: 

if /i "%choice%"=="1" goto RUN_BASE
if /i "%choice%"=="2" goto RUN_STRESS
if /i "%choice%"=="3" goto RUN_MC
if /i "%choice%"=="4" goto RUN_TESTS
if /i "%choice%"=="5" goto RUN_SERVO
if /i "%choice%"=="6" goto RUN_HIL
if /i "%choice%"=="Q" exit /b 0
goto MENU

:RUN_BASE
echo.
py sim\flight_sim\run_sim.py
if errorlevel 1 goto DONE
py sim\flight_sim\plot_sil_diagnostics.py
echo.
echo Opening diagnostics plot: media\nihilo_1_sil_diagnostics.png
start "" "media\nihilo_1_sil_diagnostics.png"
goto DONE

:RUN_STRESS
echo.
py sim\flight_sim\run_sim.py --stress-suite
goto DONE

:RUN_MC
echo.
py sim\flight_sim\run_sim.py --monte-carlo 10
goto DONE

:RUN_TESTS
echo.
if not exist "firmware\nihilo_fc\build" mkdir "firmware\nihilo_fc\build"
g++ -std=c++17 -O2 -Wall -Wextra "firmware\nihilo_fc\tests\test_core.cpp" -o "firmware\nihilo_fc\build\test_core.exe"
if errorlevel 1 goto DONE
"firmware\nihilo_fc\build\test_core.exe"
goto DONE

:RUN_SERVO
echo.
py sim\flight_sim\servo_bench_fit.py
goto DONE

:RUN_HIL
echo.
set /p comport=Enter ESP32-S3 COM port (e.g. COM5): 
echo Starting live USB-Serial HIL on %comport% (921600 baud)...
py sim\flight_sim\run_sim.py --hil %comport%
goto DONE

:DONE
echo.
pause
goto MENU
