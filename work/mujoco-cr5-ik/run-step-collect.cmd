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
  echo Usage: run-step-collect.cmd object-key [episodes] [seed] [physics^|hybrid] [output]
  exit /b 1
)
set "EPISODES=%~2"
if "%EPISODES%"=="" set "EPISODES=1"
set "SEED=%~3"
if "%SEED%"=="" set "SEED=0"
set "MODE=%~4"
if "%MODE%"=="" set "MODE=physics"
set "OUTPUT=%~5"
if "%OUTPUT%"=="" set "OUTPUT=%ROOT%dataset-output\%~1"
"%PYTHON_EXE%" "%ROOT%collect_dataset.py" --object "%~1" --asset-root "%ROOT%user_objects" --episodes "%EPISODES%" --seed "%SEED%" --grasp-mode "%MODE%" --randomize --camera front --modalities rgb,depth,seg,state --output "%OUTPUT%"
