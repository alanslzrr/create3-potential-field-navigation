# Navegación topológica por voz — entrega final

Sistema integrado de la entrega final de la asignatura. El robot navega entre los lugares de un mapa topológico del edificio: la ruta se calcula con el algoritmo de Dijkstra, cada tramo se recorre con el navegador por campos de potencial del Laboratorio 5 y el destino puede indicarse por voz a través de la API Realtime de OpenAI y un servidor MCP.

## Flujo de una orden

1. El usuario habla en la interfaz web (`static/index.html`), que envía el audio a `robot_bridge.py` por WebSocket.
2. `robot_bridge.py` (FastAPI, puerto 8000) reenvía el audio a la API Realtime de OpenAI (modelo `gpt-4o-realtime-preview-2024-12-17`) e inyecta en las instrucciones la lista de nodos del mapa.
3. Cuando el modelo solicita una herramienta, el puente la ejecuta en `mcp_server.py` (FastMCP, transporte SSE, puerto 8001): `list_available_locations`, `navigate_robot(destination_id, origin_id)`, `emergency_stop` o `get_robot_status`.
4. `robot_service.py` calcula el camino mínimo con `grafos/prueba.py` (`Camino_Minimo_Dijkstra`) sobre `grafos/grafo.json`, convierte los nodos del camino en $q_i$, waypoints y $q_f$, y ejecuta la navegación con `CombinedPotentialNavigator` de `PRM02_P02_EQUIPO1_grafos.py` en un hilo con su propio bucle de eventos.
5. Al terminar, el último nodo y la orientación del robot se guardan en `last_state.json` para la siguiente orden, y la telemetría se envía a la interfaz web.

El mapa `grafos/grafo.json` contiene 31 nodos con nombre (por ejemplo `inicio`, `impresora_3d`, `mesa_profesor`, `ascensor` o `puerta_cambio_ala`), sus coordenadas y 32 aristas no dirigidas con peso; el fichero tiene 33 entradas porque la arista 19-21 está repetida. Las aristas conectan 24 nodos.

## Contenido

| Fichero o carpeta | Descripción |
|---|---|
| `robot_bridge.py` | Puente entre navegador, API Realtime de OpenAI y servidor MCP. |
| `mcp_server.py` | Servidor FastMCP que expone las herramientas del robot. |
| `robot_service.py` | Controlador del robot: conexión Bluetooth, estado, planificación con Dijkstra y ejecución de misiones. |
| `static/index.html` | Interfaz web de control por voz. |
| `PRM02_P02_EQUIPO1_grafos.py` | Navegación por campos de potencial entre dos nodos del grafo (`--origin-node`, `--dest-node`). |
| `PRM02_P01.py`, `PRM02_P02_EQUIPO1.py` | Partes 01 y 02 heredadas del Laboratorio 5. |
| `src/` | Campos de potencial, configuración, seguridad y registro. |
| `grafos/` | Mapa del edificio (`grafo.json`, `layout.json`), Dijkstra (`prueba.py`) y editor gráfico del grafo (`visualize.py`). |
| `utils/`, `analysis/` | Configuración de puntos y análisis de registros, heredados del Laboratorio 5. |
| `data/points.json` | Último fichero de puntos generado a partir del grafo. |
| `images/` | Paneles de análisis heredados del Laboratorio 5. |
| `prototipo_realtime/` | Prototipo anterior de control por voz que simula las acciones del robot por consola (modelo `gpt-realtime`). |
| `docs/integracion_mcp.md` | Documentación de la arquitectura de voz y MCP. |
| `docs/informe_tecnico.md` | Informe técnico de la navegación con campos de potencial, waypoints y grafo. |
| `docs/flujo_de_trabajo.txt` | Diagrama del flujo de `PRM02_P02_EQUIPO1_grafos.py`. |
| [`../docs/paper_es.pdf`](../docs/paper_es.pdf), [`../docs/paper_en.pdf`](../docs/paper_en.pdf) | Artículo técnico del proyecto, en español y en inglés. |
| `docs/calibracion.md` | Copia de la calibración de los sensores IR. |
| `terceros/realtime-to-mcp/` | Copia de la biblioteca TypeScript de terceros Realtime MCP Proxy (licencia MIT propia). El código Python no la utiliza. |

## Ejecución

Requiere las dependencias de voz de `requirements.txt` (en la raíz del repositorio), FFmpeg para `pydub` y un fichero `.env` en esta carpeta:

```
OPENAI_API_KEY=...
MCP_SERVER_URL=http://localhost:8001/sse
```

En dos terminales, desde esta carpeta:

```bash
cd navegacion_topologica_por_voz
python mcp_server.py        # servidor MCP en http://localhost:8001/sse
python robot_bridge.py      # interfaz web en http://localhost:8000
```

Con la variable de entorno `CONNECT_ROBOT=false`, `mcp_server.py` arranca sin conectarse al robot. La navegación entre dos nodos también puede lanzarse sin voz:

```bash
python PRM02_P02_EQUIPO1_grafos.py --origin-node 5 --dest-node 4 --potential conic
python grafos/visualize.py
```

## Limitaciones y seguridad

- `mcp_server.py` (puerto 8001) y `robot_bridge.py` (puerto 8000) escuchan en todas las interfaces de red (`0.0.0.0`) y no exigen autenticación. Solo deben ejecutarse en una red de confianza o con esos puertos cerrados en el cortafuegos.
- `emergency_stop` envía velocidad cero, pero no cancela la misión en curso: la señal de parada solo se comprueba antes de iniciar la misión y el bucle de `navigate()` vuelve a enviar velocidades en el ciclo siguiente. No debe ser la única medida de parada: el robot debe permanecer al alcance para apagarlo manualmente.
- El puente usa el modelo `gpt-4o-realtime-preview-2024-12-17` y la interfaz `OpenAI-Beta: realtime=v1`, [retirados por OpenAI](https://developers.openai.com/api/docs/deprecations) el 7 y el 12 de mayo de 2026. Además consulta el atributo `closed` de la conexión, que no existe en `websockets` 14 o posterior. El control por voz requiere adaptar `robot_bridge.py` a la interfaz actual; la navegación entre nodos sin voz no depende de él.
- El campo `position` de `get_robot_status` se inicializa a cero y no se actualiza durante la navegación.
- Los nodos 24 a 30 del mapa (entre ellos `aula_307` y `fin_pasillo`) no tienen aristas, por lo que no existe ruta hasta ellos.

## Dependencia de los laboratorios

Esta carpeta no importa código de otras carpetas: reutiliza el de los laboratorios mediante copias.

| Origen | Uso en esta carpeta |
|---|---|
| `laboratorio_5_campos_de_potencial/` | Copia de partida. Salvo los finales de línea, son idénticos `src/safety.py`, `src/sensor_logger.py`, `src/velocity_logger.py`, `PRM02_P01.py`, `utils/visual_point_config.py`, `utils/point_manager.py` y `analysis/`; `PRM02_P02_EQUIPO1.py` y `utils/analyze_logs.py` solo difieren en el enlace al repositorio y en las rutas de búsqueda. |
| `laboratorio_5_campos_de_potencial/src/` | `config.py` y `potential_fields.py` amplían la versión del laboratorio con la prioridad del objetivo sobre un obstáculo más lejano (`GOAL_PRIORITY_*`) y la atenuación de la repulsión a menos de 25 cm de un waypoint (`APPROACH_*`). |
| `laboratorio_5_campos_de_potencial/grafos/` | Primera versión de Dijkstra y del editor del grafo, ampliadas aquí con el mapa del edificio. |
| `laboratorio_4_potencial_punto_a_punto/` | Origen del algoritmo de campos de potencial, a través del Laboratorio 5. |
| `calibracion/` | Factores de sensibilidad de los sensores IR presentes en `src/config.py`. |

La descripción completa del algoritmo de esquive y de la progresión de los laboratorios está en el [README principal](../README.es.md).
