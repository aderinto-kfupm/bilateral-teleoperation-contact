@echo off
rem Opens the user-study launcher (study_ui.py) with a Python that has pybullet, tkinter and pydualsense.
rem To force a specific Python, set BTELEOP_PY first:  set BTELEOP_PY=C:\path\to\python.exe
rem Extra arguments are passed on, e.g.  launch_studies.bat --selftest
setlocal
cd /d "%~dp0"
set "PY=%BTELEOP_PY%"
if defined PY goto run

rem first choice: an environment with the pad library, then any with pybullet and tkinter
for %%P in (
  "%CONDA_PREFIX%\python.exe"
  "%USERPROFILE%\miniconda3\envs\bteleop\python.exe"
  "%USERPROFILE%\anaconda3\envs\bteleop\python.exe"
  "%LOCALAPPDATA%\miniconda3\envs\bteleop\python.exe"
  "C:\ProgramData\miniconda3\envs\bteleop\python.exe"
  "C:\ProgramData\anaconda3\envs\bteleop\python.exe"
) do (
  if not defined PY if exist %%P %%P -c "import pybullet, tkinter, pydualsense" >nul 2>&1 && set "PY=%%~P"
)
for %%P in (
  "%CONDA_PREFIX%\python.exe"
  "%USERPROFILE%\miniconda3\envs\franka-haptics\python.exe"
  "%USERPROFILE%\anaconda3\envs\franka-haptics\python.exe"
  "%LOCALAPPDATA%\miniconda3\envs\franka-haptics\python.exe"
) do (
  if not defined PY if exist %%P %%P -c "import pybullet, tkinter" >nul 2>&1 && set "PY=%%~P"
)

:run
if not defined PY set "PY=python"
echo Using Python: %PY%
"%PY%" study_ui.py %*
if errorlevel 1 (
  echo.
  echo The launcher stopped with an error. The Python above needs pybullet, numpy, matplotlib, pydualsense and opencv-python.
  echo Install them as in ..\src\bteleop\README.md, or set BTELEOP_PY to the Python of that environment.
  pause
)
endlocal
