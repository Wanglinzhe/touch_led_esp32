@echo off
setlocal
cd /d "%~dp0"
echo ============================================================
echo   debug_box_g431 - Build Allegro .brd via IPC-2581 Rev B
echo ============================================================

set "IPC_EXE="
where ipc2581_in.exe >nul 2>&1 && set "IPC_EXE=ipc2581_in.exe"
if "%IPC_EXE%"=="" if defined CDSROOT if exist "%CDSROOT%\tools\bin\ipc2581_in.exe" set "IPC_EXE=%CDSROOT%\tools\bin\ipc2581_in.exe"
if "%IPC_EXE%"=="" if defined CDSROOT if exist "%CDSROOT%\tools\pcb\bin\ipc2581_in.exe" set "IPC_EXE=%CDSROOT%\tools\pcb\bin\ipc2581_in.exe"

if "%IPC_EXE%"=="" (
  echo [INFO] ipc2581_in.exe was not found in PATH or CDSROOT.
  echo Please open Cadence Allegro PCB Editor manually and run:
  echo   File -^> Import -^> IPC-2581...
  echo   Select: %~dp0pcb\debug_box_g431_ipc2581.xml
  echo   Then: File -^> Save As -^> %~dp0pcb\debug_box_g431.brd
  pause
  exit /b 1
)

echo Using translator: %IPC_EXE%
"%IPC_EXE%" -o "%~dp0pcb\debug_box_g431.brd" "%~dp0pcb\debug_box_g431_ipc2581.xml"
echo.
if exist "%~dp0pcb\debug_box_g431.brd" (
  echo [OK] Generated: %~dp0pcb\debug_box_g431.brd
) else (
  echo [CHECK] See generated .log file, or run 2_build_brd_via_skill.bat instead.
)
pause
