@echo off
setlocal
set "ROOT=%~dp0"
for %%I in ("%ROOT%..\..") do set "REPO_ROOT=%%~fI"
set "PYTHON_EXE=%REPO_ROOT%\.venv\Scripts\python.exe"
if not exist "%PYTHON_EXE%" (
  echo Missing project environment. Run "%REPO_ROOT%\setup.cmd" first.
  exit /b 1
)
set "OBJECT=%~1"
if "%OBJECT%"=="" set "OBJECT=tennis"
set "EPISODES=%~2"
if "%EPISODES%"=="" set "EPISODES=1"
set "MODE=%~3"
if "%MODE%"=="" set "MODE=physics"
set "OUTPUT=%~4"
if "%OUTPUT%"=="" set "OUTPUT=%ROOT%dataset-output\%OBJECT%"
"%PYTHON_EXE%" "%ROOT%collect_dataset.py" --object "%OBJECT%" --episodes "%EPISODES%" --grasp-mode "%MODE%" --randomize --camera front --modalities rgb,depth,seg,state --output "%OUTPUT%"
