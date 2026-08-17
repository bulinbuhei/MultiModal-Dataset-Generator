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
  echo Usage: import-robot.cmd robot.urdf [key]
  echo For mesh roots, custom TCP, or home pose, call import_robot.py directly.
  exit /b 1
)
set "KEY=%~2"
if "%KEY%"=="" set "KEY=%~n1"
"%PYTHON_EXE%" "%ROOT%import_robot.py" "%~1" --key "%KEY%" --output-root "%ROOT%robots"
