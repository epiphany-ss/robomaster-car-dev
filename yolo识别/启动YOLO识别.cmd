@echo off
chcp 65001 >nul
set "YOLO_PYTHON=%~dp0.venv\Scripts\pythonw.exe"
if not exist "%YOLO_PYTHON%" (
  echo 未找到环境，请先运行 配置或修复环境.ps1。
  pause
  exit /b 1
)
start "" "%YOLO_PYTHON%" -X utf8 "%~dp0yolo_app.py"
