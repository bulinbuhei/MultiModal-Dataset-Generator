@echo off
setlocal
set "ROOT=%~dp0"
for %%I in ("%ROOT%..\..") do set "REPO_ROOT=%%~fI"
set "PYTHON_EXE=%REPO_ROOT%\.venv\Scripts\python.exe"
if not exist "%PYTHON_EXE%" (
  echo Missing project environment. Run "%REPO_ROOT%\setup.cmd" first.
  exit /b 1
)

if not exist "%ROOT%meshes\base_link.obj" (
  echo Missing converted CR5 mesh: meshes\base_link.obj
  exit /b 1
)

if not exist "%ROOT%meshes\gripper_base.stl" (
  echo Missing TG9801 mesh: meshes\gripper_base.stl
  exit /b 1
)

"%PYTHON_EXE%" "%ROOT%main.py" --output "%ROOT%output" %*
