@echo off
setlocal
set "ROOT=%~dp0"
set "PYTHON_EXE=%ROOT%.venv\Scripts\python.exe"
if not exist "%PYTHON_EXE%" (
  echo Missing project environment. Run "%ROOT%setup.cmd" first.
  exit /b 1
)
"%PYTHON_EXE%" "%ROOT%work\mujoco-cr5-ik\gui.py" %*
