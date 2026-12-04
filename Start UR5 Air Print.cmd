@echo off
cd /d "%~dp0"
set "ur5python=%~dp0.venv-win\Scripts\pythonw.exe"
if exist "%ur5python%" (
  start "" "%ur5python%" "%~dp0tools\ur5_live\operator_ui.py"
  exit /b
)
python "%~dp0tools\ur5_live\operator_ui.py"
if errorlevel 1 pause
