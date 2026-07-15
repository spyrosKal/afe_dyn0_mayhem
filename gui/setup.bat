@echo off
setlocal
cd /d "%~dp0"
echo Creating virtual environment (.venv)...
python -m venv .venv
echo Installing packages...
".\.venv\Scripts\python.exe" -m pip install --upgrade pip
".\.venv\Scripts\python.exe" -m pip install -r requirements.txt
echo.
echo Done. Use launcher.bat to start the GUI.
pause
endlocal
