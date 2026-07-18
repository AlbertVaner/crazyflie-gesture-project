# Crazyflie + Robotat + reconocimiento de gestos

Repositorio de respaldo para los scripts de control y visualización de **Crazyflie 2.1**, comunicación con **Robotat/MQTT** y reconocimiento de gestos mediante cámara web.

## Estructura

```text
crazyflie-gesture-project/
├── crazyflie_control/   # Scripts históricos de vuelo, MQTT, mediciones y visualización
├── vision_campu/        # Detector de gestos corporales y de mano con MediaPipe
├── docs/                # Notas de mantenimiento y restauración
├── requirements.txt     # Dependencias reconstruibles
├── setup_windows.ps1    # Instalación automática en PowerShell
└── setup_windows.bat    # Instalación automática en CMD
```

## Restauración rápida en Windows

Requisitos:

- Windows 10/11.
- Python **3.11** instalado con la opción **Add Python to PATH**.
- Git, si se descargará con `git clone`.
- Crazyradio conectado para los scripts que controlan el dron.
- Acceso a la red del broker MQTT/Robotat cuando corresponda.

### Opción A: PowerShell

```powershell
git clone <URL-DEL-REPOSITORIO>
cd crazyflie-gesture-project
Set-ExecutionPolicy -Scope Process Bypass
.\setup_windows.ps1
```

### Opción B: CMD

```bat
git clone <URL-DEL-REPOSITORIO>
cd crazyflie-gesture-project
setup_windows.bat
```

Para volver a activar el entorno en sesiones posteriores:

```powershell
.\.venv\Scripts\Activate.ps1
```

## Prueba rápida de visión

```powershell
cd vision_campu
python test_camera.py
python main.py
```

Para el detector de gestos de mano:

```powershell
python main_hands.py
```

## Scripts de Crazyflie

Los scripts históricos están en `crazyflie_control/`. Antes de ejecutarlos, revisa en cada archivo:

- `URI` del Crazyflie.
- IP del broker MQTT, históricamente `192.168.50.200`.
- Identificador del rigid body de Robotat.
- Límites y alturas de vuelo.

Ejemplo:

```powershell
cd crazyflie_control
python simple_flight.py
```

> **Seguridad:** prueba primero sin hélices o en una zona controlada. Varios scripts envían órdenes reales al dron.

## Archivos que no se guardan en GitHub

El repositorio excluye deliberadamente:

- `.venv/`: ocupa cientos de MB y se reconstruye con `requirements.txt`.
- `__pycache__/` y `*.pyc`: bytecode generado por Python.
- `cache/`: caché temporal.
- `vision_campu/data/*.csv`: registros generados durante las pruebas.
- ZIP/RAR internos y otros respaldos duplicados.

Los CSV históricos no son necesarios para ejecutar el sistema. Consérvalos únicamente en tu copia de seguridad si los necesitas para análisis.

## Estado del código

La carpeta `crazyflie_control` conserva scripts experimentales e históricos para evitar perder avances. Algunos tienen configuración fija y funciones similares. No se eliminaron automáticamente porque podrían representar pruebas distintas.

El antiguo archivo con nombre poco descriptivo `penis.py` fue renombrado a `control_gestos_legacy.py`. Se dejó un pequeño archivo de compatibilidad con el nombre anterior para no romper comandos antiguos.
