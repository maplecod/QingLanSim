@echo off
setlocal
chcp 65001 >nul
pushd "%~dp0.." || exit /b 1
set "MODE=check"
if /I "%~1"=="test" set "MODE=test"
if /I "%~1"=="build" set "MODE=build"
set "PROBE=import sys,numpy; sys.exit(sys.version_info < (3,11))"
if exist ".venv\Scripts\python.exe" (
    ".venv\Scripts\python.exe" -c "%PROBE%" >nul 2>&1
    if not errorlevel 1 goto venv
)
py -3 -c "%PROBE%" >nul 2>&1
if not errorlevel 1 goto launcher
python -c "%PROBE%" >nul 2>&1
if not errorlevel 1 goto pathpython
set "RUNTIME=%USERPROFILE%\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"
if not exist "%RUNTIME%" goto missing
"%RUNTIME%" -c "%PROBE%" >nul 2>&1
if errorlevel 1 goto missing
"%RUNTIME%" -B -X utf8 workspace.py %MODE%
goto done
:venv
".venv\Scripts\python.exe" -B -X utf8 workspace.py %MODE%
goto done
:launcher
py -3 -B -X utf8 workspace.py %MODE%
goto done
:pathpython
python -B -X utf8 workspace.py %MODE%
goto done
:missing
echo Python 3.11+ and NumPy are required. Try: py -3 -m pip install numpy
popd
if "%~1"=="" pause
exit /b 1
:done
set "RC=%ERRORLEVEL%"
popd
if "%RC%"=="0" (echo PASS) else (echo FAILED)
if "%~1"=="" pause
exit /b %RC%
