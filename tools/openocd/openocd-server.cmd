@echo off
setlocal

set "TOOL_DIR=%~dp0"
set "CFG=%TOOL_DIR%stm32f103c8t6-daplink.cfg"

if defined OPENOCD_EXE (
  set "OCD=%OPENOCD_EXE%"
) else (
  set "OCD=openocd.exe"
)

echo [OpenOCD] STM32F103C8T6 / DAPLink / SWD
echo [OpenOCD] GDB endpoint: localhost:3333
echo [OpenOCD] Press Ctrl+C to stop the server.

if "%~1"=="" goto server_only
if not exist "%~f1" (
  echo ERROR: Firmware image not found: %~f1
  echo Usage: %~nx0 [firmware.elf]
  exit /b 2
)
set "IMAGE=%~f1"
set "IMAGE=%IMAGE:\=/%"
echo [OpenOCD] Programming and verifying: %IMAGE%
"%OCD%" -f "%CFG%" -c "program {%IMAGE%} verify reset halt"
exit /b %ERRORLEVEL%

:server_only
"%OCD%" -f "%CFG%"
exit /b %ERRORLEVEL%

