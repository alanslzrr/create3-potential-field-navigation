# Laboratorio 4 — Campos de potencial de punto a punto

Cuarta práctica evaluada, finalizada el 6 de noviembre de 2025. Es la primera implementación de la navegación por campos de potencial: el robot se desplaza desde una pose inicial $q_i$ hasta un punto final $q_f$, primero solo con un potencial atractivo (Parte 01) y después combinándolo con un potencial repulsivo calculado a partir de los siete sensores IR (Parte 02). Se implementan cuatro funciones de potencial atractivo: lineal, cuadrática, cónica y exponencial.

## Contenido

| Fichero o carpeta | Descripción |
|---|---|
| `PRM01_P01.py` | Parte 01: navegación con potencial atractivo. |
| `PRM01_P02_EQUIPO01.py` | Parte 02: navegación con potencial atractivo y repulsivo. |
| `src/config.py` | Parámetros del robot, ganancias, umbrales IR y niveles de seguridad. |
| `src/potential_fields.py` | Funciones de potencial atractivo y repulsivo y conversión a velocidades de rueda. |
| `src/safety.py` | Saturación de velocidades y detección de obstáculos. |
| `src/sensor_logger.py`, `src/velocity_logger.py` | Monitorización de sensores y registro CSV de cada ejecución. |
| `utils/point_manager.py`, `utils/visual_point_config.py` | Definición de $q_i$ y $q_f$ en `data/points.json`. |
| `analysis/analyze_results.py`, `analysis/visualize_safety.py` | Análisis comparativo de los CSV y gráficas del sistema de seguridad (`images/`). |
| `logs/` | Seis ejecuciones con potencial cónico del 28 de octubre de 2025. |
| `docs/informe_tecnico.md` | Informe técnico completo del laboratorio. |
| `docs/calibracion.md` | Copia de la calibración de los sensores IR usada en el laboratorio. |

## Ejecución

```bash
cd laboratorio_4_potencial_punto_a_punto
python utils/point_manager.py                       # definir q_i y q_f
python PRM01_P01.py --potential linear               # linear, quadratic, conic o exponential
python PRM01_P02_EQUIPO01.py --potential conic --k-rep 300 --d-influence 100
python analysis/analyze_results.py
python analysis/visualize_safety.py
```

Los scripts deben ejecutarse desde esta carpeta, ya que importan `src` y usan las rutas relativas `data/` y `logs/`.

## Relación con el resto del trabajo

El Laboratorio 5 parte de este código y lo amplía con navegación por waypoints. Los módulos `navegacion_por_nodos/core/potential_*.py` son una adaptación de `src/` de este laboratorio para integrar un modo de navegación por campos de potencial en la interfaz de navegación entre nodos.
