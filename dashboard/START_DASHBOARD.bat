@echo off
cd /d "%~dp0"
if exist "..\tools\python\python.exe" (
  "..\tools\python\python.exe" -B reii_dashboard.py --wireless
  if errorlevel 1 (
    pause
    exit /b 1
  )
  exit /b 0
)
py -3 -c "import sys, tkinter; sys.exit(sys.version_info < (3, 10))" >nul 2>&1
if not errorlevel 1 (
  py -3 -B reii_dashboard.py --wireless
  goto :done
)

python -c "import sys, tkinter; sys.exit(sys.version_info < (3, 10))" >nul 2>&1
if errorlevel 1 (
  echo Install Python 3.10 or later with Tcl/Tk support to start the dashboard.
  pause
  exit /b 1
)
python -B reii_dashboard.py --wireless

:done
if errorlevel 1 pause
