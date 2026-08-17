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
  echo Usage: run-step-grasp.cmd object-key [seed] [physics^|hybrid]
  exit /b 1
)
set "SEED=%~2"
if "%SEED%"=="" set "SEED=0"
set "MODE=%~3"
if "%MODE%"=="" set "MODE=hybrid"
"%PYTHON_EXE%" "%ROOT%run_grasp.py" --object "%~1" --asset-root "%ROOT%user_objects" --randomize --seed "%SEED%" --grasp-mode "%MODE%" --output "%ROOT%grasp-output\%~1-%MODE%-seed-%SEED%"
