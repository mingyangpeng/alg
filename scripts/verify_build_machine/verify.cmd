@echo off
setlocal
rem ---------------------------------------------------------------------------
rem  Build-machine acceptance wrapper. ASCII-only on purpose: cmd.exe reads
rem  batch files in the OEM codepage. All Chinese diagnostics are printed by
rem  verify.py (UTF-8 source), not by this file.
rem  Usage: scripts\verify_build_machine\verify.cmd [options]
rem         Options are forwarded to verify.py unchanged.
rem ---------------------------------------------------------------------------

for %%I in ("%~dp0..\..") do set "ROOT=%%~fI"

set "PY=python"
if defined ALGO_VERIFY_PYTHON set "PY=%ALGO_VERIFY_PYTHON%"
"%PY%" --version >nul 2>&1
if errorlevel 1 goto :nopython

"%PY%" -I "%ROOT%\scripts\verify_build_machine\verify.py" %*
set "RC=%ERRORLEVEL%"
endlocal & exit /b %RC%

:nopython
echo Python not found. Set ALGO_VERIFY_PYTHON to the full python.exe path.
endlocal & exit /b 1
