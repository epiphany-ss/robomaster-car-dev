@echo off
chcp 65001 >nul
"%~dp0.venv\Scripts\python.exe" -X utf8 "%~dp0detect.py" --source "%~dp0samples\bus.jpg"
pause
