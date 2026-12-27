@echo off
setlocal
set "FOCD_MANIFEST=%~1"
set "FOCD_SCORE=%~2"
set "FOCD_RESULT=0"
if defined FOCD_MANIFEST for %%I in ("%FOCD_MANIFEST%") do set "FOCD_MANIFEST=%%~fI"
if defined FOCD_SCORE for %%I in ("%FOCD_SCORE%") do set "FOCD_SCORE=%%~fI"
cd /d "%~dp0"
if not defined FOCD_MANIFEST set "FOCD_MANIFEST=%~dp0manifest.json"
if not defined FOCD_SCORE set "FOCD_SCORE=%~dp0scores\flower_dance_foc.json"
if not exist "%FOCD_MANIFEST%" (
    echo Manifest file not found: "%FOCD_MANIFEST%"
    set "FOCD_RESULT=2"
    goto :finish
)
if not exist "%FOCD_SCORE%" (
    echo Score file not found: "%FOCD_SCORE%"
    set "FOCD_RESULT=2"
    goto :finish
)
call "%~dp0run_motion_python.cmd" "%~dp0motion_stlink.py" "%FOCD_MANIFEST%" status --check-files
if errorlevel 1 (
    set "FOCD_RESULT=%errorlevel%"
    goto :finish
)
call "%~dp0run_motion_python.cmd" "%~dp0motion_music.py" "%FOCD_SCORE%" --check-score
set "FOCD_RESULT=%errorlevel%"
:finish
if not "%FOCD_NO_PAUSE%"=="1" pause
exit /b %FOCD_RESULT%
