@echo off
setlocal
set "FOCD_MANIFEST=%~1"
if defined FOCD_MANIFEST for %%I in ("%FOCD_MANIFEST%") do set "FOCD_MANIFEST=%%~fI"
cd /d "%~dp0"
if not defined FOCD_MANIFEST if exist "prepared.json" set "FOCD_MANIFEST=%~dp0prepared.json"
if not defined FOCD_MANIFEST set "FOCD_MANIFEST=%~dp0manifest.json"
call "%~dp0run_motion_python.cmd" "%~dp0motion_panel.py" "%FOCD_MANIFEST%"
set "FOCD_RESULT=%errorlevel%"
if not "%FOCD_NO_PAUSE%"=="1" pause
exit /b %FOCD_RESULT%
