@echo off
chcp 65001 >nul
setlocal

set "PYTHONUTF8=1"
set "RT=D:\PHT\runtime"
set "TEMP=%RT%\tmp"
set "TMP=%RT%\tmp"
if not exist "%TEMP%" mkdir "%TEMP%"
set "PY_EXE=%RT%\py310\python.exe"
set "PANTHERA_TEAM_SDK=%RT%\Panthera-HT_SDK-Windows\panthera_python"
set "PATH=%RT%\py310;%RT%\py310\Scripts;%RT%\py310\Library\bin;%PATH%"
set "APP_SCRIPT=D:\PHT\Panthera3D\live_dashboard.py"
set "URL=http://127.0.0.1:8765"

if not exist "%PY_EXE%" (
    echo [ERROR] Python runtime not found: %PY_EXE%
    pause
    exit /b 1
)
if not exist "%APP_SCRIPT%" (
    echo [ERROR] Dashboard script not found: %APP_SCRIPT%
    pause
    exit /b 1
)

echo ============================================================
echo   Panthera-HT 实时 3D 数字孪生 ^& 多机位监控
echo   Dashboard URL: %URL%
echo   (默认只读，解锁后可发送运动指令)
echo ============================================================

start "" /b cmd /c "timeout /t 2 /nobreak >nul & start "" "%URL%""
"%PY_EXE%" -B "%APP_SCRIPT%" %*
set "RC=%ERRORLEVEL%"

if not "%RC%"=="0" (
    echo.
    echo [EXIT] Dashboard exited with code %RC%.
    pause
)
exit /b %RC%
