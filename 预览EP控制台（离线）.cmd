@echo off
chcp 65001 >nul
set "EP_PYTHON=%~dp0RoboMaster Python SDK\venv\Scripts\pythonw.exe"
if not exist "%EP_PYTHON%" (
  echo 未找到 Python 环境，请检查 RoboMaster Python SDK 文件夹。
  pause
  exit /b 1
)
start "" "%EP_PYTHON%" -X utf8 "%~dp0小车交互显示\04_ep_console.py" --demo
