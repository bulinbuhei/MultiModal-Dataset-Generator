@echo off
setlocal
set "ROOT=%~dp0"
for %%I in ("%ROOT%..\..") do set "REPO_ROOT=%%~fI"
set "PYTHON_EXE=%REPO_ROOT%\.venv\Scripts\python.exe"
if not exist "%PYTHON_EXE%" (
  echo Missing project environment. Run "%REPO_ROOT%\setup.cmd" first.
  exit /b 1
)
if "%~1"=="" (
  echo Usage: run-robot-interactive.cmd robot-key
  exit /b 1
)
"%PYTHON_EXE%" "%ROOT%interactive_robot.py" "%ROOT%robots\%~1"
