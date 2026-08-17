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
"%PYTHON_EXE%" "%ROOT%run_grasp.py" --object "%OBJECT%" --output "%ROOT%grasp-output\%OBJECT%"
