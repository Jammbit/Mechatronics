@echo off
setlocal
cd /d "%~dp0"
where node.exe >nul 2>&1
if errorlevel 1 (
  echo Install 64-bit Node.js 18 or newer, then try again.
  pause
  exit /b 1
)
node.exe launch.cjs
if errorlevel 1 pause

