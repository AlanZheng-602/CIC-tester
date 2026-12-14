@echo off
setlocal
pushd "%~dp0"
where py >nul 2>nul
if errorlevel 1 (
    python -B cic_host.py
) else (
    py -3 -B cic_host.py
)
if errorlevel 1 (
    echo See README.md for Python and dependency setup.
    pause
)
popd
