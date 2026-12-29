@echo off
chcp 65001 >nul
set "SCRIPT=%~dp0interp1000_monitor.py"
set "PYW=C:\Users\92093\AppData\Local\Programs\Python\Python312\pythonw.exe"
if exist "%PYW%" (
    start "" "%PYW%" "%SCRIPT%"
    exit /b 0
)
where pythonw >nul 2>nul
if %errorlevel%==0 (
    start "" pythonw "%SCRIPT%"
    exit /b 0
)
python "%SCRIPT%"
