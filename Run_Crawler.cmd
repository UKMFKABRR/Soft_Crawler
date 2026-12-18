@echo off
setlocal
wsl.exe --distribution Ubuntu-22.04 --cd "%~dp0." --exec bash ./run.sh %*
if errorlevel 1 (
  echo The crawler could not start. See the error above and README.md.
  pause
  exit /b 1
)
