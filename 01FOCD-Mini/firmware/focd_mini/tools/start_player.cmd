@echo off
setlocal
cd /d "%~dp0" || exit /b 1
set "PLAYER_PY=%APPDATA%\uv\tools\pyocd\Scripts\python.exe"
if exist "%PLAYER_PY%" (
  "%PLAYER_PY%" -B -c "import sys,importlib.util as u;sys.exit(0 if sys.version_info[:2] >= (3,10) and u.find_spec('pyocd') else 1)" >nul 2>nul
  if not errorlevel 1 goto run_player
)
where py.exe >nul 2>nul
if not errorlevel 1 (
  py -3 -B -c "import sys,importlib.util as u;sys.exit(0 if sys.version_info[:2] >= (3,10) and u.find_spec('pyocd') else 1)" >nul 2>nul
  if not errorlevel 1 goto run_py
)
where python.exe >nul 2>nul
if not errorlevel 1 (
  python -B -c "import sys;sys.exit(0 if sys.version_info[:2] >= (3,10) else 1)" >nul 2>nul
  if not errorlevel 1 goto run_python
)
py -3 -B -c "import sys;sys.exit(0 if sys.version_info[:2] >= (3,10) else 1)" >nul 2>nul
if not errorlevel 1 goto run_py
echo Python 3.10 or later is required. See README.md.
pause
exit /b 9009
:run_py
py -3 -B player_menu.py
goto done
:run_python
python -B player_menu.py
goto done
:run_player
"%PLAYER_PY%" -B player_menu.py
:done
set "PLAYER_RC=%errorlevel%"
if errorlevel 1 echo Exit code %PLAYER_RC%
pause
exit /b %PLAYER_RC%
