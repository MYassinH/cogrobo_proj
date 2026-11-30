@echo off
title Stop Cogrobo Quest
wsl.exe -d Ubuntu-22.04 -- python3 /home/nurchools/cogrobo_quest3/quest-control.py stop
if errorlevel 1 (
  echo Stop needs attention. See the message above.
  pause
  exit /b 1
)
powershell.exe -NoProfile -Command "Start-Sleep -Seconds 5"
exit /b 0
