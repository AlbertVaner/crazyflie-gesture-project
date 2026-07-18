# Avances del prototipo de control por gestos

## Descripción del prototipo

Este prototipo usa cámara web y visión por computadora para detectar la pose corporal en tiempo real. La detección de gestos es simple y basada en reglas geométricas de posiciones relativas de manos, hombros y cadera. El sistema funciona en modo simulación; no se conecta al Crazyflie real.

## Arquitectura del sistema

- `main.py`: bucle principal de captura de cámara, procesamiento y visualización.
- `pose_tracker.py`: detecta pose con MediaPipe y dibuja landmarks en el frame.
- `gesture_detector.py`: interpreta posturas corporales como comandos de vuelo.
- `logger_csv.py`: guarda registros de cada frame y gesto en CSV.
- `utils.py`: funciones auxiliares para distancia, texto y FPS.

## Librerías usadas

- OpenCV (`opencv-python`)
- MediaPipe
- NumPy
- pandas
- SciPy
- matplotlib
- scikit-learn

## Justificación de usar visión por computadora

La visión por computadora permite detectar gestos sin hardware adicional y es una forma práctica de validar comandos seguros antes de conectar el dron real. Esta etapa sirve para demostrar detección y registro de gestos de forma transparente y explicable.

## Tabla de gestos y comandos

| Gesto detectado | Comando simulado |
| --- | --- |
| Ambas manos arriba del hombro | DESPEGUE |
| Mano derecha arriba del hombro derecho | SUBIR |
| Mano izquierda arriba del hombro izquierdo | BAJAR |
| Brazo derecho extendido hacia la derecha | DERECHA |
| Brazo izquierdo extendido hacia la izquierda | IZQUIERDA |
| Muñecas cerca entre sí | STOP |
| Ambas manos debajo de la cadera | ATERRIZAJE |
| No se cumple ninguna regla | REPOSO |
| Sin pose detectada | SIN_DETECCION |

## Limitaciones actuales

- El sistema usa reglas simples y puede fallar con fondos complejos.
- La calibración es genérica y no se ajusta a todos los cuerpos.
- No hay clasificación entrenada; la detección se basa en heurísticas.
- El prototipo está limitado a cámara web y no envía comandos a hardware.

## Siguientes pasos

1. Mejorar calibración por usuario.
2. Guardar dataset de gestos.
3. Entrenar clasificador con scikit-learn.
4. Comparar con datos MoCap.
5. Integrar comandos seguros con Crazyflie en simulación.
6. Integrar con el dron real solo después de validar seguridad.
