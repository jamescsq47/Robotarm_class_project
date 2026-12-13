@echo off
setlocal
pushd "%~dp0" || exit /b 1
set "WAND_PY=%USERPROFILE%\.platformio\penv\Scripts\python.exe"
if exist "%WAND_PY%" goto serve
set "WAND_PY=%TEMP%\wand-bench-pio\Scripts\python.exe"
if exist "%WAND_PY%" goto serve
set "WAND_PY=py"
where py >nul 2>&1 && goto serve
set "WAND_PY=python"
:serve
"%WAND_PY%" -c "from http.server import SimpleHTTPRequestHandler,ThreadingHTTPServer; import webbrowser; s=ThreadingHTTPServer(('127.0.0.1',0),SimpleHTTPRequestHandler); u='http://127.0.0.1:'+str(s.server_port)+'/pose-view.html';print(u,flush=True);webbrowser.open(u);s.serve_forever()"
if errorlevel 1 pause
popd
