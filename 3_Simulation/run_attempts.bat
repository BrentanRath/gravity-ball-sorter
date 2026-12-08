@echo off
setlocal
REM ================================================================
REM  Ball sorter - runs a fixed number of independent attempts, each
REM  with a new random seed (one random pour of balls per attempt),
REM  and reports how many sorted all 15 balls correctly.
REM
REM  Attempts are NOT stopped at the first good one. The summary counts
REM  every attempt, so the result is the spread across seeds.
REM
REM  Double-click to run, or from Command Prompt:
REM     run_attempts.bat              (pour all 15 at once, 20 attempts)
REM     run_attempts.bat all 100      (pour all at once, 100 attempts)
REM     run_attempts.bat batch        (feed a few at a time instead)
REM
REM  Every attempt is saved in runs\attempt_NNN_seed_S\ (GIF, result.json,
REM  output.txt, result.json, replay_3d.html). runs\log.txt and
REM  runs\summary.txt list them all. Each attempt takes about 20-40 seconds.
REM ================================================================

cd /d "%~dp0"
set "STL=..\2_STL_Files\v3_final"
set "ATTEMPTS=20"
set "RELEASE=all"
if /i "%~1"=="batch" set "RELEASE="
if not "%~2"=="" set "ATTEMPTS=%~2"

REM ---- find Python ----
set "PY="
where python >nul 2>nul && set "PY=python"
if not defined PY (where py >nul 2>nul && set "PY=py")
if not defined PY (
    echo Python was not found. Install it from python.org and tick "Add python.exe to PATH".
    pause
    exit /b 1
)

REM ---- install the libraries the first time ----
%PY% -c "import pybullet, trimesh, scipy, imageio, numpy" >nul 2>nul
if errorlevel 1 (
    echo Installing simulation libraries, this only happens once...
    %PY% -m pip install -r requirements.txt
    if errorlevel 1 (
        echo Library install failed. If the error mentions "Microsoft Visual C++",
        echo install the free Microsoft C++ Build Tools and run this again.
        pause
        exit /b 1
    )
)

if not exist runs mkdir runs
if defined RELEASE (set "MODE=all 15 balls poured in at once") else (set "MODE=a few balls at a time")
echo.
echo Mode: %MODE%   ^|   STLs: %STL%   ^|   attempts: %ATTEMPTS%
echo ------------------------------------------------------------

set /a TRY=0
set /a RAN=0
set /a PERFECT=0
set /a CRASHED=0
set "FIRST="
:loop
if %TRY% GEQ %ATTEMPTS% goto summary
set /a TRY+=1
REM new random seed every attempt
set /a SEED=%RANDOM%*32768+%RANDOM%
set "N=00%TRY%"
set "N=%N:~-3%"
set "DIR=runs\attempt_%N%_seed_%SEED%"
mkdir "%DIR%" 2>nul
echo.
echo Attempt %TRY% of %ATTEMPTS%  (random seed %SEED%) - simulating, about 20-40 seconds...
set "ATTEMPT=%N%"
REM stdout goes to output.txt; errors (stderr) are NOT hidden and print on screen
%PY% sorter_sim.py "%STL%" "%DIR%" 1 > "%DIR%\output.txt"
set "RC=%errorlevel%"
type "%DIR%\output.txt" | findstr /v /c:"pybullet build time"
if exist "%DIR%\_vis" rmdir /s /q "%DIR%\_vis"
set /a RAN+=1
echo [%date% %time%] attempt %N%  seed %SEED%>> runs\log.txt
type "%DIR%\output.txt" | findstr /v /c:"pybullet build time" >> runs\log.txt

findstr /b /c:"RESULT seed" "%DIR%\output.txt" >nul 2>nul
if errorlevel 1 (
    set /a CRASHED+=1
    echo   The simulation did not finish. The error is shown above.
    echo   CRASHED: did not finish>> runs\log.txt
    goto loop
)
if "%RC%"=="0" set /a PERFECT+=1
if "%RC%"=="0" if not defined FIRST set "FIRST=%DIR%"
goto loop

:summary
echo.
echo ============================================================
echo  Result: %PERFECT% of %RAN% attempts sorted all 15 balls correctly.
if %CRASHED% GTR 0 echo  %CRASHED% attempt(s) did not finish - the errors are shown above.
echo  Every attempt is counted above, not only the good ones.
echo ============================================================
>> runs\summary.txt echo [%date% %time%] %MODE%: %PERFECT% of %RAN% attempts perfect (%CRASHED% crashed)
if defined FIRST (
    echo  Opening the replay of the first perfect attempt: %FIRST%\replay_3d.html
    echo  It is one example of a perfect pour, not a typical one.
    start "" "%FIRST%\replay_3d.html"
)
pause
if %PERFECT% GTR 0 (exit /b 0) else (exit /b 1)
