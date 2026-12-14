@echo off
setlocal
for %%I in ("%~dp0..") do set "ROOT=%%~fI"
if not exist "%ROOT%\worlds\qinglan.sdf" (
  echo Missing worlds\qinglan.sdf. Run python workspace.py build from the repository root.
  goto preview
)
where gz >nul 2>nul
if errorlevel 1 (
  echo Gazebo was not found on PATH. Simulation did not start.
  goto preview
)
pushd "%ROOT%\worlds" || exit /b 1
set "GZ_SIM_RESOURCE_PATH=%CD%;%ROOT%;%GZ_SIM_RESOURCE_PATH%"
call gz sim -r qinglan.sdf
set "RESULT=%ERRORLEVEL%"
popd
if not "%RESULT%"=="0" pause
exit /b %RESULT%

:preview
if exist "%ROOT%\docs\previews\Qinglan_3D.html" (
  echo Opening the full map preview, including the eastern highlands.
  start "" "%ROOT%\docs\previews\Qinglan_3D.html"
) else if exist "%ROOT%\docs\previews\Terrain_3D.html" (
  echo Opening the eastern-area preview only.
  start "" "%ROOT%\docs\previews\Terrain_3D.html"
) else (
  echo To generate offline previews run python workspace.py build from the repository root.
)
pause
exit /b 1
