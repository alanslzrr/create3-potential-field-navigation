# Navegación por nodos

Sistema de mapeo y navegación autónoma entre nodos para el iRobot Create 3, desarrollado entre el Laboratorio 3 y el Laboratorio 4 (primera versión del 23 de octubre de 2025, modo de campos de potencial añadido el 11 de noviembre de 2025). El entorno se mapea por teleoperación marcando nodos, y el robot navega después entre ellos con odometría y evasión reactiva de obstáculos mediante el algoritmo Bug2. Fue el prototipo previo a la navegación por campos de potencial de la entrega final.

## Funcionamiento

- Mapeo: `teleop_mark_nodes.py` mueve el robot con las flechas del teclado y guarda un nodo con la tecla `G`. Cada nodo se añade a `nodes/nodes.jsonl` y cada tramo entre nodos a `nodes/edges.jsonl`, con sus segmentos cinemáticos y los errores de odometría.
- Navegación: `nav_menu.py` es una interfaz Tkinter que fija el origen (salida del dock o nodo conocido) y el destino (por identificador o por nombre), con tres modos:
  - `Direct`: navegación con `core/ir_avoid.py` (Bug2 con sensores IR).
  - `Replay`: reproducción de las aristas registradas con `navigate_to`.
  - `Potential`: navegación por campos de potencial con `core/potential_nav.py`.
- Seguridad y telemetría: `core/safety.py` supervisa IR, bumpers y sensores de caída, y `core/telemetry.py` registra pose, comandos y batería a 10 Hz en `nodes/logs/`.

El algoritmo Bug2 y sus condiciones de abandono del bordeo se resumen en el [README principal](../README.es.md#5-prototipo-previo-navegación-bug2-sobre-un-mapa-de-nodos) y se documentan en detalle en [`docs/documentacion_tecnica.md`](docs/documentacion_tecnica.md).

## Contenido

| Fichero o carpeta | Descripción |
|---|---|
| `nav_menu.py` | Interfaz de navegación entre nodos. |
| `teleop_mark_nodes.py` | Teleoperación y marcado de nodos. |
| `nodes_io.py` | Lectura y escritura de nodos, aristas, segmentos e intentos de navegación. |
| `visualize_nodes.py` | Visualización del grafo de nodos con la calidad de las aristas. |
| `reset_nodes.py` | Borra los datos de `nodes/` para empezar un mapa nuevo. |
| `config.yaml` | Parámetros de movimiento, seguridad, telemetría, Bug2 (`avoidance`) y campos de potencial (`potential_nav`). |
| `core/ir_avoid.py` | Navegador Bug2 (`IRAvoidNavigator`). |
| `core/potential_*.py` | Navegador por campos de potencial adaptado del Laboratorio 4. |
| `core/safety.py`, `core/telemetry.py`, `core/undock.py`, `core/calib.py`, `core/config_validator.py` | Seguridad, telemetría, salida del dock, calibración y validación de la configuración. |
| `nodes/` | Mapa registrado (15 nodos y 4 aristas) y registros CSV de telemetría y de aristas del 23 de octubre de 2025. |
| `registros_iniciales/` | Datos de ejecuciones del 21 y 23 de octubre de 2025 lanzadas desde la raíz del repositorio. Se conservan como histórico y ningún script los lee. |
| `docs/` | Documentación técnica, plan y resumen de la migración del Laboratorio 4 y copia de la calibración IR. |
| `requirements.txt` | Dependencias de esta carpeta. |

## Ejecución

Los scripts deben ejecutarse desde esta carpeta, ya que importan `core` y usan la ruta relativa `nodes/`:

```bash
cd navegacion_por_nodos
pip install -r requirements.txt
python teleop_mark_nodes.py
python nav_menu.py
python visualize_nodes.py
```

`reset_nodes.py` elimina `nodes/nodes.jsonl`, `nodes/edges.jsonl`, `nodes/VERSION` y el contenido de `nodes/logs/`, incluidos los registros versionados en el repositorio.

## Relación con los laboratorios

| Origen | Uso en esta carpeta |
|---|---|
| Laboratorio 2 y `ejemplos_sdk/manual_move.py` | Secuencia de salida del dock (`core/undock.py`), velocidades de teleoperación y ancho de vía de `config.yaml`. |
| Laboratorio 2 | Umbral frontal de 120 y velocidades de referencia de `config.yaml` y `core/config_validator.py`. |
| Laboratorio 3 | Concepto de mapa persistente de lugares y aristas en JSON Lines. |
| `calibracion/` | Lecturas IR de referencia, copiadas en `docs/CALIBRACION_create3.md`. |
| Laboratorio 4 | Copia adaptada de `src/` en `core/potential_config.py`, `core/potential_fields.py`, `core/potential_safety.py`, `core/potential_sensor_logger.py` y `core/potential_velocity_logger.py`. |

No hay importaciones entre carpetas: el código reutilizado está copiado en `core/`.
