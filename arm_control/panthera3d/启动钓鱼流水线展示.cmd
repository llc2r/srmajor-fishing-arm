@echo off
chcp 65001 >nul
setlocal

set "PYTHONUTF8=1"
set "RT=D:\PHT\runtime"
set "PY_EXE=%RT%\py310\python.exe"
set "PATH=%RT%\py310;%RT%\py310\Scripts;%RT%\py310\Library\bin;%PATH%"
set "APP_SCRIPT=D:\PHT\Panthera3D\fishing_exhibition.py"
set "DEFAULT_URL=http://127.0.0.1:8765"

if not exist "%PY_EXE%" (
    echo [ERROR] Python runtime not found: %PY_EXE%
    pause
    exit /b 1
)
if not exist "%APP_SCRIPT%" (
    echo [ERROR] Exhibition script not found: %APP_SCRIPT%
    pause
    exit /b 1
)

echo ============================================================
echo   Panthera-HT 自动钓鱼流水线长时展示程序
echo   Dashboard URL: %DEFAULT_URL%
echo   提示: 运行期间按 Ctrl+C 可平稳收竿折回并保持夹持鱼竿
echo ============================================================

"%PY_EXE%" -B -c "import sys, urllib.request; url = '%DEFAULT_URL%'; args = sys.argv[1:]; url = next((args[i+1] for i, a in enumerate(args[:-1]) if a == '--url'), next((a.split('=', 1)[1] for a in args if a.startswith('--url=')), url)).rstrip('/'); op = urllib.request.build_opener(urllib.request.ProxyHandler({})); op.open(url + '/api/state', timeout=2).read()" %* >nul 2>&1
if errorlevel 1 (
    echo.
    echo [提示] 无法连接到实时 3D 监控服务 (%DEFAULT_URL%)！
    echo        请先双击运行 %~dp0启动实时3D监控.cmd 启动监控服务，
    echo        待浏览器打开 3D 数字孪生界面且机械臂连接正常后，再运行本程序。
    echo.
    pause
    exit /b 1
)

"%PY_EXE%" -B "%APP_SCRIPT%" %*
set "RC=%ERRORLEVEL%"

if not "%RC%"=="0" (
    echo.
    echo [EXIT] Exhibition program exited with code %RC%.
    pause
)
exit /b %RC%
