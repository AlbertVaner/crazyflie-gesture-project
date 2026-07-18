# Restauración después de formatear

1. Instala Python 3.11 y Git.
2. Clona o descarga este repositorio.
3. Abre PowerShell en la carpeta raíz.
4. Ejecuta `Set-ExecutionPolicy -Scope Process Bypass`.
5. Ejecuta `.\setup_windows.ps1`.
6. Conecta Crazyradio o la cámara, según la prueba.
7. Verifica las IP y URI configuradas en el script que usarás.

## Comprobaciones

```powershell
python --version
pip list
cd vision_campu
python test_camera.py
```

Para comprobar Crazyflie:

```powershell
cd ..\crazyflie_control
python test_salud.py
```

No ejecutes vuelos automáticos sin revisar previamente el área, batería, URI y límites del script.
