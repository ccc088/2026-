@echo off
setlocal
cd /d "%~dp0.."
set "CODEX_PYTHON=%USERPROFILE%\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"

if exist "%CODEX_PYTHON%" goto use_codex_python

where py >nul 2>nul
if not errorlevel 1 goto use_launcher

where python >nul 2>nul
if not errorlevel 1 goto use_python

echo Python not found. Please install Python 3 and pyserial first.
pause
exit /b 1

:use_launcher
py .\tools\bt_assistant.py --port COM14 --log .\bt_session.csv
goto finished

:use_python
python .\tools\bt_assistant.py --port COM14 --log .\bt_session.csv
goto finished

:use_codex_python
"%CODEX_PYTHON%" .\tools\bt_assistant.py --port COM14 --log .\bt_session.csv

:finished
if errorlevel 1 pause
endlocal
