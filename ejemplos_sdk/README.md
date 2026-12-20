# Ejemplos del SDK

Ejemplos breves de `irobot-edu-sdk` usados para familiarizarse con el iRobot Create 3 antes de los laboratorios, junto con una referencia de comandos del robot.

| Fichero | Descripción |
|---|---|
| `create3_commands.md` | Referencia de eventos y comandos del Create 3 (movimiento, luces, sonido y sensores). |
| `manual_move.py` | Control manual con el teclado (W, A, S, D) y registro por consola de todos los sensores. |
| `recorrido_con_evasion.py` | Recorrido recto de 120 cm en tramos de 10 cm con evasión ante el sensor IR central. |
| `navigation.py` | Navegación por coordenadas con `navigate_to()`. |
| `get_position.py`, `nivel_bateria.py`, `docking.py` | Odometría, nivel de batería y acoplamiento al dock. |
| `ir_proximity_print.py`, `ir_proximity_obstacles.py`, `ir_proximity_light.py`, `ir_proximity_note.py` | Lectura de los sensores IR de proximidad y reacciones con movimiento, luces y sonido. |
| `cliff_sensors.py` | Sensores de caída. |
| `touch_music.py` | Botones táctiles y reproducción de notas. |
| `disconnect.py` | Movimiento de 20 cm y cierre del programa. |

Los ficheros que conservan la cabecera de licencia de iRobot Corporation (BSD de 3 cláusulas) proceden de los ejemplos oficiales del SDK. Cada script se ejecuta de forma independiente:

```bash
cd ejemplos_sdk
python manual_move.py
```

`manual_move.py` es la referencia de las velocidades de teleoperación y del ancho de vía usados en `navegacion_por_nodos/config.yaml`.
