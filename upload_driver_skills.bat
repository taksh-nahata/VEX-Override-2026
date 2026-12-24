@echo off
rem double-click this with the Brain plugged in: builds the driver skills program and uploads it to slot 2
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\upload_driver_skills.ps1"
pause
