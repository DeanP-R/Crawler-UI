@echo off
powershell.exe -NoProfile -ExecutionPolicy RemoteSigned -File "%~dp0docker\setup-windows.ps1"
set "SETUP_EXIT=%ERRORLEVEL%"
pause
exit /b %SETUP_EXIT%
