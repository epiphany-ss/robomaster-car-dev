@echo off
chcp 65001 >nul
cd /d "%~dp0"
set "YOLO_CONFIG_DIR=%~dp0config"
set "MPLCONFIGDIR=%~dp0config\matplotlib"
set "TORCH_HOME=%~dp0config\torch"
call "%~dp0.venv\Scripts\activate.bat"
cmd /k
