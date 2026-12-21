@echo off
setlocal
cd /d "%~dp0"
echo ============================================================
echo   debug_box_g431 - Build .pad/.dra/.psm/.brd via SKILL
echo ============================================================

set "ALG_EXE="
where allegro.exe >nul 2>&1 && set "ALG_EXE=allegro.exe"
if "%ALG_EXE%"=="" if defined CDSROOT if exist "%CDSROOT%\tools\bin\allegro.exe" set "ALG_EXE=%CDSROOT%\tools\bin\allegro.exe"
if "%ALG_EXE%"=="" if defined CDSROOT if exist "%CDSROOT%\tools\pcb\bin\allegro.exe" set "ALG_EXE=%CDSROOT%\tools\pcb\bin\allegro.exe"

if "%ALG_EXE%"=="" (
  echo [INFO] allegro.exe was not found in PATH or CDSROOT.
  echo Please open Cadence Allegro PCB Editor in folder:
  echo   %~dp0
  echo and run in the Allegro command window:
  echo   skill load("pcb/skill/build_all.il")
  pause
  exit /b 1
)

echo Launching: %ALG_EXE% -s pcb\skill\build_all.scr
"%ALG_EXE%" -s "pcb\skill\build_all.scr"
echo.
if exist "%~dp0pcb\debug_box_g431.brd" (
  echo [OK] Generated: %~dp0pcb\debug_box_g431.brd
  echo [OK] Libraries: %~dp0pcb\symbols\ (*.pad, *.dra, *.psm)
) else (
  echo [CHECK] Please check Allegro command log for any version-specific warnings.
)
pause
