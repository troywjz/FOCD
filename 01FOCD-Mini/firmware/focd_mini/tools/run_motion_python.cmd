@echo off
setlocal
set "FOCD_CHOSEN="
set "PYLAUNCHER_ALLOW_INSTALL="

if defined FOCD_PYTHON (
    if not exist "%FOCD_PYTHON%" goto :explicit_missing
    set "FOCD_CHOSEN=%FOCD_PYTHON%"
    goto :run
)

if defined APPDATA if exist "%APPDATA%\uv\tools\pyocd\Scripts\python.exe" set "FOCD_CHOSEN=%APPDATA%\uv\tools\pyocd\Scripts\python.exe"
if defined FOCD_CHOSEN goto :run

where py >nul 2>nul
if errorlevel 1 goto :no_python
py -3 -c "import sys; raise SystemExit(0 if sys.version_info >= (3, 10) else 1)" >nul 2>nul
if errorlevel 1 goto :no_python
py -3 -B %*
exit /b %errorlevel%

:run
"%FOCD_CHOSEN%" -c "import sys; raise SystemExit(0 if sys.version_info >= (3, 10) else 1)" >nul 2>nul
if errorlevel 1 goto :too_old
"%FOCD_CHOSEN%" -B %*
exit /b %errorlevel%

:explicit_missing
echo FOCD_PYTHON points to a missing file. Set FOCD_PYTHON to an existing Python 3.10+ executable.
exit /b 2

:too_old
echo Python 3.10 or newer is required. Set FOCD_PYTHON to an existing Python 3.10+ executable.
exit /b 2

:no_python
echo Python 3.10 or newer was not found. Set FOCD_PYTHON to an existing Python 3.10+ executable.
exit /b 2
