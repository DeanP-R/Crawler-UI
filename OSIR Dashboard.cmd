@echo off
powershell.exe -NoProfile -ExecutionPolicy RemoteSigned -File "%~dp0docker\run-dashboard.ps1"
if errorlevel 1 pause
