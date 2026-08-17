@echo off
setlocal
set "ROOT=%~dp0"
for %%I in ("%ROOT%..\..") do set "REPO_ROOT=%%~fI"
set "PYTHON_EXE=%REPO_ROOT%\.venv\Scripts\python.exe"
if not exist "%PYTHON_EXE%" (
  echo Missing MuJoCo environment. Run "%REPO_ROOT%\setup.cmd" first.
  exit /b 1
)
if "%~1"=="" (
  echo Usage: import-step.cmd "model.step" [object-key] [mass-kg]
  exit /b 1
)
set "KEY=%~2"
set "MASS=%~3"
if "%MASS%"=="" set "MASS=0.10"
if "%KEY%"=="" (
  "%PYTHON_EXE%" "%ROOT%import_step.py" "%~1" --mass "%MASS%"
) else (
  "%PYTHON_EXE%" "%ROOT%import_step.py" "%~1" --key "%KEY%" --mass "%MASS%"
)
