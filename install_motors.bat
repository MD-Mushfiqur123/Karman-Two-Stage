@echo off
rem Karman-Two-Stage: one-time custom motor installer for OpenRocket (Windows).
rem
rem OpenRocket 24.12 cannot read thrust curves embedded inside a .ork zip
rem (that is a 26.11+ feature). It DOES automatically load every .rse file
rem placed in %%APPDATA%%\OpenRocket\ThrustCurves at startup. Running this
rem script once copies our Q7900-P / P6300-P curves there, so opening
rem Karman-Two-Stage.ork produces ZERO warnings and auto-bound motors.

setlocal
set "SRC=%~dp0motor"
set "DEST=%APPDATA%\OpenRocket\ThrustCurves"

if not exist "%DEST%" mkdir "%DEST%"
copy /Y "%SRC%\*.rse" "%DEST%\"

echo.
echo [ok] Motor curves installed to: %DEST%
echo      Restart OpenRocket and open Karman-Two-Stage.ork -
echo      the motors will bind automatically with no warnings.
pause
