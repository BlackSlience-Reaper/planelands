@echo off
setlocal
if not exist "%~dp0.venv\Scripts\pythonw.exe" (
    echo Planelands could not start: .venv\Scripts\pythonw.exe is missing.
    echo Create the project virtual environment and install requirements.txt and requirements-desktop.txt.
    pause
    exit /b 1
)
start "Planelands" "%~dp0.venv\Scripts\pythonw.exe" "%~dp0desktop.py" %*
