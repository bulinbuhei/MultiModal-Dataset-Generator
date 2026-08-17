@echo off
setlocal
set "ROOT=%~dp0"

if not exist "%ROOT%.venv\Scripts\python.exe" (
  python -m venv "%ROOT%.venv"
  if errorlevel 1 exit /b 1
)

"%ROOT%.venv\Scripts\python.exe" -m pip install --upgrade pip
if errorlevel 1 exit /b 1
"%ROOT%.venv\Scripts\python.exe" -m pip install --retries 20 --timeout 120 -r "%ROOT%requirements.txt"
if errorlevel 1 exit /b 1

"%ROOT%.venv\Scripts\python.exe" -c "import mujoco, mujoco.viewer; print('MuJoCo ready:', mujoco.__version__, mujoco.viewer.__file__)"
