@echo off
setlocal
set "PYTHONHOME="
set "PYTHONPATH="
set "PYTHONUTF8=1"
set "QT_PLUGIN_PATH="
set "QT_QPA_PLATFORM_PLUGIN_PATH="
set "QT_QPA_PLATFORM="
set "MUJOCO_GL="
set "PYOPENGL_PLATFORM="
if not exist "%~dp0.venv\Scripts\python.exe" (
  echo Run setup_windows.cmd first. See WINDOWS_CODEX.md.
  exit /b 2
)
"%~dp0.venv\Scripts\python.exe" "%~dp0main.py" %*
exit /b %errorlevel%
