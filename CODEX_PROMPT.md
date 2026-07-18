# Prompt sugerido para Codex

Trabaja sobre este repositorio de Python para Crazyflie, Robotat/MQTT y reconocimiento de gestos.

Objetivos:

1. No elimines scripts históricos sin demostrar que son duplicados exactos o sin moverlos primero a una rama de respaldo.
2. Centraliza las configuraciones repetidas (`MQTT_BROKER`, `MQTT_PORT`, URI del Crazyflie, rigid body ID y parámetros de vuelo) en archivos de configuración o variables de entorno.
3. Mantén compatibilidad con Windows y Python 3.11.
4. No subas `.venv`, cachés, bytecode, CSV generados, credenciales ni archivos grandes.
5. Antes de modificar comportamiento de vuelo, explica el riesgo y agrega validaciones de límites, aterrizaje seguro y desconexión.
6. Ejecuta validación sintáctica sobre todos los `.py` después de cada cambio.
7. Actualiza `README.md` y `requirements.txt` cuando cambien comandos o dependencias.
8. Prefiere cambios pequeños, verificables y con mensajes de commit claros.

Primera tarea recomendada: analiza los scripts de `crazyflie_control`, agrúpalos por función, detecta código repetido y propón una refactorización incremental sin cambiar todavía la lógica de vuelo.
