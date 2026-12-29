@echo off
chcp 65001 >nul
setlocal
set "PYTHONW=C:\Users\z'z'z\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\pythonw.exe"
set "IDF_SITE=C:\Espressif\tools\python\v6.1.1\venv\Lib\site-packages"
set "PYTHONPATH=%IDF_SITE%;%PYTHONPATH%"
cd /d "%~dp0"
start "" "%PYTHONW%" one_turn_test.py %*
endlocal
