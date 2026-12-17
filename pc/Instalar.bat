@echo off
chcp 65001 >nul
cd /d "%~dp0"
set "PY="
py -3.13 -V >nul 2>&1 && set "PY=py -3.13"
if not defined PY (py -3 -V >nul 2>&1 && set "PY=py -3")
if not defined PY (python -V >nul 2>&1 && set "PY=python")
if not defined PY (
  echo Python nao encontrado neste computador.
  echo Instale pelo python.org marcando "Add python.exe to PATH".
  pause
  exit /b
)
echo Usando: %PY%
echo Instalando bibliotecas do face tracking...
%PY% -m pip install --upgrade opencv-python numpy obsws-python
echo.
echo Pronto! Agora use o "Iniciar tracker.bat".
pause
