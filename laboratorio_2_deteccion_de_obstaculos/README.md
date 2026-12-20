# Laboratorio 2 — Detección de obstáculos

Segunda práctica evaluada, finalizada el 7 de octubre de 2025. El robot avanza a velocidad constante, se detiene a unos 15 cm de un obstáculo y decide hacia qué lado girar comparando las lecturas de los sensores IR laterales.

## Parámetros principales

| Parámetro | Valor | Uso |
|---|---|---|
| `IR_OBS_THRESHOLD` | 120 | Lectura del sensor frontal (índice 3) que corresponde a unos 15 cm. |
| `IR_DIR_THRESHOLD` | 200 | Umbral de los sensores laterales (0, 1 a la izquierda y 5, 6 a la derecha) para decidir el giro. |
| Velocidad de avance | 5 cm/s | Velocidad constante en la Etapa 01. |

## Contenido

| Fichero | Descripción |
|---|---|
| `T02_Etapa01.py` | Avance en línea recta y parada a 15 cm del obstáculo; informa de la distancia recorrida. |
| `T02_Etapa02.py` | Etapa 01 más inspección lateral, giro de 90° hacia el lado más libre y avance hasta el siguiente obstáculo. |
| `T02_Etapa03.py` | Repetición del modelo de decisión de la Etapa 02 en dos ciclos adicionales. |
| `T02_Etapa04.py` | Navegación continua hasta un punto en el que ambos lados están bloqueados. |

## Ejecución

```bash
cd laboratorio_2_deteccion_de_obstaculos
python T02_Etapa01.py
```

## Relación con el resto del trabajo

Los umbrales y velocidades de este laboratorio son la referencia de `navegacion_por_nodos/config.yaml` y de su validador (`core/config_validator.py`), y el umbral frontal de 120 se mantiene como `ir_obs_threshold` del navegador Bug2.
