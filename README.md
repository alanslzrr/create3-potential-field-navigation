# iRobot Create 3 Navigation with Potential Fields, Topological Planning and Voice Control

**English** | [Español](README.es.md)

**A small robot that reaches the room you ask for and avoids the obstacles on the way.**

[Project presentation](https://alansalazar.com/projects/robot-create-3/1)

The project comes from the need to give autonomous navigation to a low-cost robot that has no laser scanner and no detailed map of the building. Its main value is to achieve it with the sensors that the robot already has: the user names a destination, and the robot plans the route and reacts to what it finds.

This repository contains an indoor navigation system for the iRobot Create 3, a differential-drive robot with seven infrared (IR) proximity sensors and wheel odometry, without LiDAR or SLAM. A reactive controller combines an attractive potential towards the goal with a repulsive potential computed from the calibrated IR readings. A Dijkstra planner over a topological map of the building supplies the sequence of goals, and a voice interface built on a realtime speech API and the Model Context Protocol (MCP) selects the destination. In nine logged runs on a six-goal, 11.73 m circuit, seven runs passed the five intermediate goals and ended 5.5 to 10.4 cm from the final one. The system is written in Python with `irobot-edu-sdk` (Bluetooth Low Energy), FastMCP, FastAPI, WebSockets, NumPy, pandas and Matplotlib.

![Four logged trajectories on the six-goal circuit: conic potential with almost no detections, conic with obstacles, quadratic with obstacles, and a conic run that circles the first waypoint without reaching it](docs/figures/trajectories_20251113.png)

*Odometry logged on 13 November 2025. Orange marks the samples in which at least one IR sensor detected an obstacle. In the last run the robot circled the first waypoint without coming closer than 13.4 cm. Generated from the CSV logs by [`docs/figures/plot_logged_runs.py`](docs/figures/plot_logged_runs.py).*

## Contents

- [Results](#results)
- [Architecture](#architecture)
- [Method](#method)
- [Development stages](#development-stages)
- [Repository structure](#repository-structure)
- [Getting started](#getting-started)
- [Safety notes](#safety-notes)
- [Limitations](#limitations)
- [Context and authorship](#context-and-authorship)
- [Licence](#licence)

## Results

### Waypoint circuit

The table covers every waypoint run in [`laboratorio_5_campos_de_potencial/logs/`](laboratorio_5_campos_de_potencial/logs/). All values are computed from the CSV files by `python docs/figures/plot_logged_runs.py`.

| Run (2025) | Attractive potential | Duration (s) | Path (m) | Peak commanded speed (cm/s) | Samples with IR detections | Intermediate goals reached | Final distance to active goal (cm) |
|---|---|---:|---:|---:|---:|---:|---:|
| 11 Nov, 17:32 | Conic | 33.4 | 2.85 | 17.27 | 6 of 77 (7.8%) | 1 of 5 | 72.2 |
| 11 Nov, 17:41 | Conic | 141.5 | 12.51 | 23.09 | 33 of 277 (11.9%) | 5 of 5 | 10.4 |
| 13 Nov, 15:59 | Conic | 168.3 | 12.10 | 14.92 | 22 of 397 (5.5%) | 5 of 5 | 5.5 |
| 13 Nov, 16:30 | Conic | 191.7 | 11.92 | 14.43 | 47 of 483 (9.7%) | 5 of 5 | 6.1 |
| 13 Nov, 16:46 | Conic | 238.7 | 5.99 | 8.81 | 289 of 556 (52.0%) | 0 of 5 | 36.5 |
| 13 Nov, 16:53 | Conic | 166.4 | 11.79 | 15.50 | 3 of 408 (0.7%) | 5 of 5 | 5.7 |
| 13 Nov, 17:11 | Conic | 222.1 | 12.89 | 19.96 | 166 of 535 (31.0%) | 5 of 5 | 6.5 |
| 13 Nov, 17:22 | Quadratic | 227.5 | 12.61 | 23.00 | 109 of 470 (23.2%) | 5 of 5 | 7.4 |
| 13 Nov, 17:37 | Quadratic | 202.6 | 12.60 | 24.50 | 71 of 417 (17.0%) | 5 of 5 | 6.0 |

- Distances come from wheel odometry. No external ground truth was recorded.
- Goal coordinates are not stored in the logs. The circuit was recovered from the logged pose and distance to the goal; the largest disagreement over the 3,620 samples is 3.7 cm.
- With almost no detections (16:53), the robot travelled 11.79 m, against 11.73 m for the straight segments between goals.
- The 17:41 run of 11 November changed goals at 10.3 to 11.3 cm, which indicates a larger arrival tolerance than that of the versioned code (5 to 8 cm).
- None of the nine logs contains a negative wheel speed: turns were commanded as arcs and not as pivots in place.
- The mean interval between samples was 0.40 to 0.51 s, compared with a configured control period of 0.05 s. The effective control rate over Bluetooth was therefore 2.0 to 2.5 Hz.
- The runs do not establish which attractive potential is faster. With obstacles, the conic run took 222.1 s and the two quadratic runs 227.5 s and 202.6 s, and the number and location of the detections differed between them. The 8.8% reduction reported in the paper compares the 17:11 conic run with the 17:37 quadratic run only.

![Repulsive force magnitude, commanded linear speed and distance to the active goal over time in the conic run of 17:11, with the intervals of IR detection shaded](docs/figures/force_profile_20251113.png)

*Force profile of the 17:11 run. Of the 166 samples with detections, 90% have the repulsive weight at its 0.85 cap and 92% have a commanded speed below 5 cm/s.*

### Earlier stages

| Stage | Evidence | Outcome |
|---|---|---|
| Bug2 baseline, 23 October 2025 | 10 telemetry logs, 970 samples ([`nodes/logs/`](navegacion_por_nodos/nodes/logs/)) | Bumper contact in 5 of the 10 logs (27 samples) |
| Single-goal potential fields, 28 October 2025 | 6 logs, conic potential ([`logs/`](laboratorio_4_potencial_punto_a_punto/logs/)) | 3 of 6 runs ended 1.6 to 2.3 cm from the goal; the other 3 ended 178 to 318 cm away |

The Bug2 sessions followed different routes from the waypoint circuit, so the two sets of figures are not a controlled comparison.

### Topological planner

The map [`grafo.json`](navegacion_topologica_por_voz/grafos/grafo.json) has 31 named nodes. Its 32 distinct weighted edges connect 24 of them. Example routes computed by the planner:

| Origin | Destination | Path | Cost (cm) |
|---|---|---|---:|
| 0 `inicio` | 15 `impresora_3d` | 0, 5, 9, 10, 15 | 717 |
| 0 `inicio` | 22 `puerta_cambio_ala` | 0, 5, 1, 2, 13, 21, 22 | 1335 |

## Architecture

The final system is in [`navegacion_topologica_por_voz/`](navegacion_topologica_por_voz/). The planner and the controller can also be started from the command line, without the voice layer.

```mermaid
flowchart TB
    UI["Web interface<br/>static/index.html"]
    BRIDGE["Audio bridge<br/>robot_bridge.py, FastAPI, port 8000"]
    API["OpenAI Realtime API<br/>speech and tool selection"]
    MCP["MCP server<br/>mcp_server.py, FastMCP, port 8001"]
    SERVICE["RobotController<br/>robot_service.py"]
    CLI["Command line<br/>PRM02_P02_EQUIPO1_grafos.py"]
    PLAN["Dijkstra planner<br/>grafos/prueba.py and grafo.json"]
    NAV["CombinedPotentialNavigator<br/>src/potential_fields.py"]
    ROBOT["iRobot Create 3"]

    UI <-->|"WebSocket: audio, transcripts, status"| BRIDGE
    BRIDGE <-->|"WebSocket: audio, function calls"| API
    BRIDGE -->|"MCP over SSE"| MCP
    MCP --> SERVICE
    SERVICE -->|"origin and destination"| PLAN
    CLI -->|"origin and destination"| PLAN
    PLAN -->|"waypoints"| NAV
    NAV -->|"wheel speeds over BLE"| ROBOT
    ROBOT -->|"odometry, 7 IR readings, bumpers"| NAV
```

The MCP server exposes four tools: `list_available_locations`, `navigate_robot(destination_id, origin_id)`, `get_robot_status` and `emergency_stop`. `RobotController` holds the Bluetooth connection, runs each mission in a separate thread with its own event loop, and stores the last node and heading in `last_state.json` for the next mission.

## Method

The reference implementation is [`potential_fields.py`](laboratorio_5_campos_de_potencial/src/potential_fields.py), with its parameters in [`config.py`](laboratorio_5_campos_de_potencial/src/config.py). In each control cycle the controller reads the pose, the seven IR values and the bumpers, and computes the wheel speeds as follows.

1. **IR calibration.** Raw readings at 5 cm range from 270 (sensor 2) to 1382 (sensor 0), a ratio of 5.12 ([measurements](calibracion/CALIBRACION_create3.md)). Each reading is divided by a per-sensor factor so that 1000 corresponds to 5 cm. A power law then converts it to a distance, limited to 4 to 60 cm and corrected for the sensor angle.
2. **Attractive potential.** The distance to the goal $d$ (cm) sets the base speed; the direction to the goal sets the attractive heading.

   | Potential | Base speed (cm/s) |
   |---|---|
   | Linear | $0.25 d$ |
   | Quadratic | $0.005 d^2$ |
   | Conic | $0.30 \min(d, 100)$ |
   | Exponential | $50 (1 - e^{-d/50})$ |

3. **Repulsive potential.** For each sensor with a detection, the clearance is $c = d_i - 17.095$ cm, where $d_i$ is the estimated distance and 17.095 cm is the robot radius. With $k = 300$ and $d_s = 20$ cm, the force magnitude is

   ```math
   F_i =
   \begin{cases}
   10\,k & c < 1 \\
   k\left(\dfrac{1}{c} - \dfrac{1}{d_s}\right)^2 & 1 \le c < d_s \\
   k\left(\dfrac{d_s}{c}\right)^3\left(1 - \dfrac{d_i}{100}\right) & c \ge d_s
   \end{cases}
   ```

   Each force points away from its sensor, and the seven contributions are added as vectors.
4. **Heading.** The desired heading blends the attractive and repulsive unit vectors with a repulsive weight $w = \min(|F| / 3.5, 0.85)$.
5. **Speed limit.** The frontal clearance, reduced by the estimated braking distance, selects one of five levels with maximum speeds of 8, 15, 25, 35 and 38 cm/s.
6. **Special cases.** Gaps of at least 65 cm between two obstacles attenuate the repulsion of their edges. When five or more sensors are blocked and no gap is found, the controller switches to a trap-escape mode.
7. **Wheel speeds.** Angular speed is proportional to the heading error and is limited so that both wheels keep turning forward until the robot is close to the goal.

A waypoint counts as reached within a tolerance of 5 cm plus 0.2 cm per metre of distance from the start, up to 8 cm. The final version adds two rules for goals next to walls: the repulsion of obstacles farther away than the goal (with a 5 cm margin) is reduced to 5%, and the repulsive gain and range decrease within 25 cm of a waypoint.

The complete derivation is in the [technical paper](docs/paper_en.pdf) and in the [Spanish README](README.es.md#2-algoritmo-de-esquive-por-campos-de-potencial).

## Development stages

Each folder is self-contained and reuses earlier code by copy.

| Stage | Folder | Contribution |
|---|---|---|
| Lab 1 | `laboratorio_1_navegacion_basica` | SDK basics: undocking, motion, lights, sound and frontal detection |
| Lab 2 | `laboratorio_2_deteccion_de_obstaculos` | Stop at an obstacle and choice of turning side from the lateral IR sensors |
| Lab 3 | `laboratorio_3_exploracion_y_mapeo` | Exploration with a persistent record of places and edges in JSON Lines |
| Node navigation | `navegacion_por_nodos` | Teleoperated mapping and Bug2 navigation between nodes |
| Lab 4 | `laboratorio_4_potencial_punto_a_punto` | First potential-field controller, from one start to one goal |
| Lab 5 | `laboratorio_5_campos_de_potencial` | Reference controller, waypoint navigation and first Dijkstra graph |
| Final system | `navegacion_topologica_por_voz` | Building map, Dijkstra routes, MCP server and voice interface |

## Repository structure

```text
.
├── calibracion/                            IR sensor calibration measurements
├── docs/
│   ├── figures/                            Figures and the script that generates them
│   ├── paper_en.pdf                        Technical paper, English
│   └── paper_es.pdf                        Technical paper, Spanish
├── ejemplos_sdk/                           SDK examples and command reference
├── laboratorio_1_navegacion_basica/
├── laboratorio_2_deteccion_de_obstaculos/
├── laboratorio_3_exploracion_y_mapeo/
├── laboratorio_4_potencial_punto_a_punto/  First potential-field controller and logs
├── laboratorio_5_campos_de_potencial/      Reference controller, logs and analysis tools
├── navegacion_por_nodos/                   Bug2 baseline, node map and telemetry
├── navegacion_topologica_por_voz/          Final system
│   ├── grafos/                             Map, Dijkstra planner and graph editor
│   ├── src/                                Controller, safety functions and loggers
│   ├── static/                             Web interface
│   ├── terceros/realtime-to-mcp/           Third-party library, not used by the Python code
│   ├── mcp_server.py
│   ├── robot_bridge.py
│   └── robot_service.py
├── README.es.md
└── requirements.txt
```

Every code folder has its own README, in Spanish.

## Getting started

### Installation

Python 3.10 or later is required. The controller, the planner and the log analysis need four packages:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install irobot-edu-sdk numpy pandas matplotlib
```

`pip install -r requirements.txt` installs the dependencies of all folders. It includes PyAudio, which needs PortAudio, and pydub, which needs FFmpeg. Install both first: `brew install portaudio ffmpeg` on macOS, or `sudo apt-get install portaudio19-dev ffmpeg` on Debian and Ubuntu.

### Without a robot

```bash
# Results table and figures of this document
python docs/figures/plot_logged_runs.py

# Statistics of one run
cd laboratorio_5_campos_de_potencial
python utils/analyze_logs.py logs/velocities_conic_combined_20251113_171126.csv

# Shortest path on the building map
cd ../navegacion_topologica_por_voz
python -c "from grafos.prueba import cargar_grafo_desde_json as load; load().Camino_Minimo_Dijkstra(0, 15)"

# MCP server without a Bluetooth connection (requires requirements.txt)
CONNECT_ROBOT=false python mcp_server.py
```

### With a robot

The scripts connect over Bluetooth to the robot name in `BLUETOOTH_NAME` (`C3_UIEC_Grupo1`); `--robot` selects another one. They use relative paths and must be run from their own folder.

```bash
# Waypoint navigation; the route is read from data/points.json, which holds a
# five-goal corridor route and not the circuit of the results table
cd laboratorio_5_campos_de_potencial
python PRM02_P02_EQUIPO1.py --potential conic --robot "ROBOT_NAME"

# Navigation between two nodes of the building map; overwrites data/points.json
cd ../navegacion_topologica_por_voz
python PRM02_P02_EQUIPO1_grafos.py --origin-node 0 --dest-node 15 --potential conic --robot "ROBOT_NAME"
```

### Voice control

The voice layer runs as two processes, `python mcp_server.py` and `python robot_bridge.py`, with the interface at `http://localhost:8000` and `OPENAI_API_KEY` in `navegacion_topologica_por_voz/.env`. It does not work with the current OpenAI service until `robot_bridge.py` is migrated; see [Limitations](#limitations).

## Safety notes

- **Network exposure.** The MCP server (port 8001) and the audio bridge (port 8000) listen on all network interfaces (`0.0.0.0`) without authentication. Any host that reaches port 8001 can move the robot, and any host that reaches port 8000 can open a session with the configured API key. Run them only on a trusted network, or block both ports in the firewall.
- **Emergency stop.** `emergency_stop` sends a zero-speed command but does not cancel a running mission. The stop signal is read only before a mission starts, so the control loop sends new wheel speeds in the next cycle while the reported state is `IDLE`. It must not be the only means of stopping the robot: keep the robot within reach to switch it off by hand.
- **Collisions.** After a bumper contact the robot stops, reverses at 10 cm/s for one second and continues. The mission is aborted at the fifth contact.
- **Reaction distance.** At 2.0 to 2.5 Hz, a robot moving at 25 cm/s travels 10 to 12.5 cm between control cycles.

## Limitations

- Localisation relies on wheel odometry alone, and its drift is not corrected.
- The number of runs is small and obstacle positions were not recorded, so the logs support a description of behaviour and not a statistical comparison.
- The rules for goals next to walls were added after the logged runs. The repository contains no logs of the final version, and missions started through MCP do not write CSV logs. Those missions use the linear attractive potential, which none of the logged runs covers.
- The repulsive force is discontinuous: it falls to 0 as the clearance approaches 20 cm from below and is 188.7 at 20 cm.
- The robot radius is subtracted from a distance already calibrated from the robot edge. Obstacles within about 18 cm of the edge therefore produce the maximum per-sensor force.
- `robot_bridge.py` uses the model `gpt-4o-realtime-preview-2024-12-17` and the interface `OpenAI-Beta: realtime=v1`, which [OpenAI shut down](https://developers.openai.com/api/docs/deprecations) on 7 and 12 May 2026. It also reads a connection attribute (`closed`) that `websockets` 14 and later do not provide and passes an argument (`additional_headers`) that version 13.1 rejects, so pinning an earlier version is not sufficient.
- The position reported by `get_robot_status` is always zero, because it is not updated during navigation.
- Nodes 24 to 30 of the building map have no edges and cannot be reached.

## Context and authorship

Two-person university project for the course Robots Autónomos (Autonomous Robots), taught by Eladio Dapena, in the degree in Intelligent Systems Engineering at Universidad Intercontinental de la Empresa (UIE), A Coruña, Spain. It was developed between October and December 2025.

- **Project authors**, as named in the code headers: Alan Ariel Salazar and Yago Ramos Sánchez.
- **Technical paper**, 8 December 2025, by Alan Ariel Salazar: *Hybrid Autonomous Navigation on iRobot Create 3: Calibrated Potential Fields, Dijkstra Topological Planning, and Voice Control via MCP* ([English](docs/paper_en.pdf), [Spanish](docs/paper_es.pdf)). Its run durations are 0.2 to 0.3 s longer than those above because it reports the last logged time instead of the interval between the first and last samples.
- **Third-party material.** Communication with the robot uses the official [iRobot Education Python SDK](https://github.com/iRobotEducation/irobot-edu-python-sdk). Several scripts in `ejemplos_sdk/` are adapted from its examples, and `navegacion_topologica_por_voz/terceros/realtime-to-mcp/` is a copy of the Realtime MCP Proxy library.

## Licence

The repository does not include a licence for the project code. Third-party material keeps its own terms: the SDK examples that carry the iRobot Corporation header are under the 3-Clause BSD licence, and `realtime-to-mcp` is under the [MIT licence](navegacion_topologica_por_voz/terceros/realtime-to-mcp/LICENSE).
