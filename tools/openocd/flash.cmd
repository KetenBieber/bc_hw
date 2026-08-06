@echo off
setlocal

if "%~1"=="" (
  echo Usage: %~nx0 path\to\firmware.elf
  echo ELF, HEX and SREC are supported. BIN needs an explicit load address and is not used here.
  exit /b 2
)
if not exist "%~f1" (
  echo ERROR: Firmware image not found: %~f1
  exit /b 2
)

set "TOOL_DIR=%~dp0"
set "CFG=%TOOL_DIR%stm32f103c8t6-daplink.cfg"
set "IMAGE=%~f1"
set "IMAGE=%IMAGE:\=/%"

if defined OPENOCD_EXE (
  set "OCD=%OPENOCD_EXE%"
) else (
  set "OCD=openocd.exe"
)

echo [OpenOCD] Erase/program/verify/reset: %IMAGE%
"%OCD%" -f "%CFG%" -c "program {%IMAGE%} verify reset exit"
if errorlevel 1 (
  echo ERROR: Programming failed.
  exit /b 1
)
echo SUCCESS: Firmware programmed and verified.

