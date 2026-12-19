@echo off
setlocal
set "PYTHONUTF8=1"
set "RT=D:\PHT\runtime"
set "PANTHERA_TEAM_SDK=%RT%\Panthera-HT_SDK-Windows\panthera_python"
set "PATH=%RT%\py310;%RT%\py310\Scripts;%RT%\py310\Library\bin;%PATH%"
pushd "D:\PHT\Panthera-Handoff-project" || exit /b 1
"%RT%\py310\python.exe" -B -m unittest checks test_grip test_lift test_diagnosis
if errorlevel 1 exit /b 1
popd
pushd "D:\PHT\Panthera3D" || exit /b 1
"%RT%\py310\python.exe" -B test_exhibition.py
set "RC=%ERRORLEVEL%"
popd
exit /b %RC%
