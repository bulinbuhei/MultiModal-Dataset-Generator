@echo off
setlocal
set "ROOT=%~dp0"
for %%I in ("%ROOT%..\..") do set "REPO_ROOT=%%~fI"
set "PYTHON_EXE=%REPO_ROOT%\.venv\Scripts\python.exe"
if not exist "%PYTHON_EXE%" (
  echo Missing project environment. Run "%REPO_ROOT%\setup.cmd" first.
  exit /b 1
)

"%PYTHON_EXE%" -c "import mujoco, mujoco.viewer; print('MuJoCo viewer:', mujoco.__version__, mujoco.viewer.__file__)"
if errorlevel 1 exit /b 1
if "%MUJOCO_VIEWER_PREFLIGHT_ONLY%"=="1" exit /b 0

"%PYTHON_EXE%" "%ROOT%interactive.py"
