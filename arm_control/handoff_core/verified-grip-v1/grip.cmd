@echo off
setlocal
cd /d "%~dp0"
set "CONDA_PREFIX=D:\PantheraEnv\py310"
set "PATH=%CONDA_PREFIX%;%CONDA_PREFIX%\Library\bin;%CONDA_PREFIX%\Scripts;%PATH%"
set PYTHONUTF8=1
"%CONDA_PREFIX%\python.exe" -B "%~dp0grip.py"
exit /b %errorlevel%

