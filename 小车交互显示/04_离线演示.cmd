@echo off
set "EP_PYTHON=%~dp0..\RoboMaster Python SDK\venv\Scripts\pythonw.exe"
if not exist "%EP_PYTHON%" (
  echo Python environment not found. Please check the RoboMaster Python SDK folder.
  pause
  exit /b 1
)
start "" "%EP_PYTHON%" -X utf8 "%~dp004_ep_console.py" --demo
