# Laboratorio 5 — Campos de potencial con waypoints

Quinta práctica evaluada, finalizada el 11 de noviembre de 2025. Contiene la implementación de referencia del algoritmo de esquive por campos de potencial descrito en el [README principal](../README.es.md#2-algoritmo-de-esquive-por-campos-de-potencial) y la amplía con navegación secuencial por waypoints: el robot recorre $q_i \rightarrow wp_1 \rightarrow \dots \rightarrow wp_n \rightarrow q_f$ con una tolerancia de llegada que crece con la distancia recorrida.

## Contenido

| Fichero o carpeta | Descripción |
|---|---|
| `PRM02_P01.py` | Parte 01: navegación de $q_i$ a $q_f$ con potencial atractivo; ignora los waypoints del fichero de puntos. |
| `PRM02_P02_EQUIPO1.py` | Parte 02: navegación por waypoints con potencial combinado (atractivo y repulsivo). |
| `src/config.py` | Parámetros calibrados: geometría, ganancias, umbrales IR, niveles de seguridad, huecos y escape de trampas. |
| `src/potential_fields.py` | Algoritmo: `attractive_wheel_speeds`, `repulsive_force`, `detect_navigable_gaps` y `combined_potential_speeds`. |
| `src/safety.py`, `src/sensor_logger.py`, `src/velocity_logger.py` | Seguridad, monitorización de sensores y registro CSV. |
| `utils/visual_point_config.py` | Editor gráfico de rutas que guarda `data/points.json`. |
| `utils/point_manager.py` | Definición manual de puntos. |
| `utils/analyze_logs.py` | Análisis de registros: estadísticas, paneles de gráficas, comparación entre ejecuciones y mapa de la trayectoria. |
| `analysis/` | Análisis comparativo de resultados y gráficas del sistema de seguridad. |
| `grafos/` | Primera versión del grafo con Dijkstra (`prueba.py`), editor gráfico (`visualize.py`) y grafo de ejemplo de 14 nodos (`grafo.json`). |
| `data/points.json` | Ruta activa: $q_i$, cuatro waypoints y $q_f$. |
| `data/ruta_alternativa/points.json` | Ruta con el mismo formato que se encontraba en la raíz del repositorio. |
| `logs/` | Registros de las ejecuciones del 11 y 13 de noviembre de 2025. |
| `images/` | Paneles de análisis de la ejecución `velocities_quadratic_combined_20251113_173725.csv`. |
| `docs/informe_tecnico.md` | Informe técnico completo del laboratorio. |
| `docs/calibracion.md` | Copia de la calibración de los sensores IR usada en el laboratorio. |

## Ejecución

```bash
cd laboratorio_5_campos_de_potencial
python utils/visual_point_config.py
python PRM02_P01.py --potential conic
python PRM02_P02_EQUIPO1.py --potential conic
python PRM02_P02_EQUIPO1.py --potential quadratic --points data/ruta_alternativa/points.json --debug
python utils/analyze_logs.py logs/velocities_quadratic_combined_20251113_173725.csv --plot
python utils/analyze_logs.py logs/ --compare
```

Los scripts deben ejecutarse desde esta carpeta, ya que importan `src` y usan las rutas relativas `data/` y `logs/`.

## Relación con el resto del trabajo

La entrega final (`navegacion_topologica_por_voz`) parte de una copia de este laboratorio. Sobre ella añade la prioridad del objetivo frente a los obstáculos cercanos a un waypoint, la planificación de rutas con Dijkstra sobre el mapa del edificio y el control por voz. Los cambios respecto a esta carpeta se detallan en el [README principal](../README.es.md#4-progresión-de-los-laboratorios-hacia-la-entrega-final).
