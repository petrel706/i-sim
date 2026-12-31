@echo off
setlocal
cd /d "%~dp0" || exit /b 1
set "PYTHONHOME="
set "PYTHONPATH="
set "PYTHONUTF8=1"
set "PIP_CONFIG_FILE=NUL"
set "venvpy=.venv\Scripts\python.exe"
if not exist "windows\requirements-win312.lock" goto incomplete
if not exist "windows\wheels\*.whl" goto incomplete
if exist "%venvpy%" goto check
if exist ".venv" goto invalid
py -3.12 -I -c "import sysconfig; assert sysconfig.get_platform()=='win-amd64'" >nul 2>&1
if errorlevel 1 goto fallback
py -3.12 -I -m venv .venv || exit /b 1
goto check
:fallback
python -I -c "import sys,sysconfig; assert sys.version_info[:2]==(3,12) and sysconfig.get_platform()=='win-amd64'" >nul 2>&1
if errorlevel 1 goto missing
python -I -m venv .venv || exit /b 1
:check
"%venvpy%" -I -c "import sys,sysconfig; assert sys.version_info[:2]==(3,12) and sysconfig.get_platform()=='win-amd64' and sys.prefix!=sys.base_prefix; print(sys.executable,sys.version)" || goto invalid
"%venvpy%" -I -m pip --isolated --disable-pip-version-check install --no-index --no-cache-dir --only-binary=:all: --find-links=windows\wheels --require-hashes -r windows\requirements-win312.lock || exit /b 1
"%venvpy%" -I -m pip --isolated --disable-pip-version-check check || exit /b 1
echo Offline installation complete. Run .venv\Scripts\python.exe tools\windows_acceptance.py
exit /b 0
:missing
echo CPython 3.12 x64 is required. See WINDOWS_CODEX.md.
exit /b 2
:invalid
echo Incompatible .venv. Keep it intact and extract to a new empty folder.
exit /b 3
:incomplete
echo Offline files missing. Use the full Windows transfer ZIP. See WINDOWS_CODEX.md.
exit /b 4
