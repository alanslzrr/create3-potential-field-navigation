# Laboratorio 1 — Navegación básica

Primera práctica evaluada de la asignatura. Su objetivo es familiarizarse con `irobot-edu-sdk` y con los movimientos básicos del iRobot Create 3: salida del dock, desplazamientos y giros, señalización con luces y sonido, y detección de un obstáculo frontal con el sensor IR central (índice 3, umbral `IR_THRESHOLD` = 150).

## Contenido

| Fichero | Descripción |
|---|---|
| `Parte_A.py` | Paso 1: aviso con luz roja y pitido, retroceso de 20 cm para salir del dock, fijación del origen con `reset_navigation()` y señal verde. |
| `Parte_B.py` | Paso 2: secuencia anterior seguida de un primer tramo de 180 cm. |
| `Parte_C.py` | Paso 3: secuencia anterior con un segundo tramo de 180 cm. |
| `Ronda_II.py` | Paso 4: recorrido completo y regreso al dock por el mismo camino. |
| `inspeccion.py` | Recorrido con inspección del área (giro completo en pasos de 30°) en cada parada. |

## Ejecución

Cada script es independiente y se conecta por Bluetooth al robot `C3_UIEC_Grupo1`:

```bash
cd laboratorio_1_navegacion_basica
python Parte_A.py
```

## Relación con el resto del trabajo

Los patrones de conexión, señalización y salida del dock de este laboratorio se reutilizan en todos los laboratorios posteriores y en la secuencia de desacoplamiento de `navegacion_por_nodos/core/undock.py`.
