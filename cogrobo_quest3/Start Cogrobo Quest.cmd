@echo off
title Start Cogrobo Quest
wsl.exe -d Ubuntu-22.04 -- python3 /home/nurchools/cogrobo_quest3/quest-control.py start
if errorlevel 1 (
  echo Start failed. See the message above.
  pause
  exit /b 1
)
powershell.exe -NoProfile -Command "Start-Sleep -Seconds 5"
exit /b 0
