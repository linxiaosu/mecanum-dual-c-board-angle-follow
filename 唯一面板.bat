@echo off
setlocal
set "PYTHONDONTWRITEBYTECODE=1"
set "PYTHONUTF8=1"
pushd "%~dp0" || exit /b 1

py -3 -c "import sys, tkinter; assert sys.version_info >= (3, 10)" >nul 2>&1
if not errorlevel 1 goto run_py
python -c "import sys, tkinter; assert sys.version_info >= (3, 10)" >nul 2>&1
if not errorlevel 1 goto run_python
echo Python 3.10 or newer with Tcl/Tk is required.
echo Install it with the Python launcher or add python.exe to PATH.
popd
pause
exit /b 1

:run_py
py -3 -B "Keyboard\dual_follow_panel.py"
goto done

:run_python
python -B "Keyboard\dual_follow_panel.py"

:done
set "PANEL_EXIT=%errorlevel%"
popd
if not "%PANEL_EXIT%"=="0" pause
exit /b %PANEL_EXIT%
