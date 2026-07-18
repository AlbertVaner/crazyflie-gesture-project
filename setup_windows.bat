@echo off
setlocal
py -3.11 -m venv .venv || goto :error
call .venv\Scripts\activate.bat || goto :error
python -m pip install --upgrade pip setuptools wheel || goto :error
pip install -r requirements.txt || goto :error
echo.
echo Instalacion terminada.
echo Activa el entorno con: .venv\Scripts\activate.bat
echo Prueba la camara con: cd vision_campu ^&^& python test_camera.py
exit /b 0
:error
echo Ocurrio un error durante la instalacion.
exit /b 1
