@echo off
title HEU_car Track + Arm Console v5.0
cd /d "%~dp0"
where python >nul 2>nul
if errorlevel 1 (
  echo Python not found. Install Python 3 first.
  pause
  exit /b
)
python serve.py
pause
