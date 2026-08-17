@echo off
setlocal
set "ROOT=%~dp0"
set "STEP_PYTHON=%ROOT%.step-venv\Scripts\python.exe"
set "XDG_CACHE_HOME=%TEMP%\multimodal-step-cache"

if not exist "%STEP_PYTHON%" (
  if defined STEP_BOOTSTRAP_PYTHON (
    "%STEP_BOOTSTRAP_PYTHON%" -m venv "%ROOT%.step-venv"
  ) else (
    py -3.10 -m venv "%ROOT%.step-venv"
  )
  if errorlevel 1 (
    echo Python 3.10 is required for the STEP runtime.
    echo Install Python 3.10 or set STEP_BOOTSTRAP_PYTHON to its python.exe.
    exit /b 1
  )
)

"%STEP_PYTHON%" -m pip install --upgrade pip
if errorlevel 1 exit /b 1
"%STEP_PYTHON%" -m pip install --retries 20 --timeout 120 -r "%ROOT%requirements-step.txt"
if errorlevel 1 exit /b 1
"%STEP_PYTHON%" -c "import cadquery; print('STEP runtime ready:', cadquery.__version__)"
