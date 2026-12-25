# iRobot Create 3 — Navegación por campos de potencial

[English](README.md) | **Español**

**Un robot pequeño que llega a la sala que le pides y esquiva los obstáculos del camino.**

[Presentación del proyecto](https://alansalazar.com/es/projects/robot-create-3/1)

El proyecto surge de la necesidad de dar navegación autónoma a un robot de bajo coste que no tiene escáner láser ni un mapa detallado del edificio. Su principal propuesta de valor es conseguirlo con los sensores que el robot ya incorpora: el usuario indica el destino y el robot planifica la ruta y reacciona a lo que encuentra.

Este repositorio reúne el sistema de navegación autónoma sobre un robot **iRobot Create 3** programado en Python mediante el módulo oficial [`irobot-edu-python-sdk`](https://github.com/iRobotEducation/irobot-edu-python-sdk) de **iRobot Education**. El núcleo del trabajo es un algoritmo de navegación reactiva por campos de potencial: un potencial atractivo conduce al robot hacia su objetivo y un potencial repulsivo, calculado a partir de los siete sensores infrarrojos de proximidad, lo aparta de los obstáculos. El controlador se acopla en la arquitectura unificada final con planificación de rutas mediante Dijkstra sobre un grafo topológico y control por voz a través de MCP.

> **Artículo técnico / Technical Paper (8 de diciembre de 2025):**
> - **Español:** [`docs/paper_es.pdf`](docs/paper_es.pdf) — *Navegación autónoma híbrida sobre iRobot Create 3: campos de potencial calibrados, planificación topológica con Dijkstra y control por voz mediante MCP*
> - **English:** [`docs/paper_en.pdf`](docs/paper_en.pdf) — *Hybrid Autonomous Navigation on iRobot Create 3: Calibrated Potential Fields, Dijkstra Topological Planning, and Voice Control via MCP*

La implementación de referencia del algoritmo está en [`laboratorio_5_campos_de_potencial/src/potential_fields.py`](laboratorio_5_campos_de_potencial/src/potential_fields.py) y sus parámetros en [`laboratorio_5_campos_de_potencial/src/config.py`](laboratorio_5_campos_de_potencial/src/config.py). Todas las cifras de este documento proceden de esos ficheros, del resto del código o de los registros incluidos en el repositorio.

## Contenido

1. [El robot y sus siete sensores IR](#1-el-robot-y-sus-siete-sensores-ir)
2. [Algoritmo de esquive por campos de potencial](#2-algoritmo-de-esquive-por-campos-de-potencial)
3. [Ejecuciones registradas el 13 de noviembre de 2025](#3-ejecuciones-registradas-el-13-de-noviembre-de-2025)
4. [Progresión de los laboratorios hacia la entrega final](#4-progresión-de-los-laboratorios-hacia-la-entrega-final)
5. [Prototipo previo: navegación Bug2 sobre un mapa de nodos](#5-prototipo-previo-navegación-bug2-sobre-un-mapa-de-nodos)
6. [Planificación de rutas con Dijkstra sobre un grafo topológico](#6-planificación-de-rutas-con-dijkstra-sobre-un-grafo-topológico)
7. [Control por voz con OpenAI Realtime y FastMCP](#7-control-por-voz-con-openai-realtime-y-fastmcp)
8. [Estructura del repositorio](#8-estructura-del-repositorio)
9. [Requisitos e instalación](#9-requisitos-e-instalación)
10. [Ejecución](#10-ejecución)
11. [Plataforma de hardware, créditos y contexto académico](#11-plataforma-de-hardware-créditos-y-contexto-académico)

## 1. El robot y sus siete sensores IR

El iRobot Create 3 es un robot de tracción diferencial. Los parámetros geométricos y cinemáticos que usa el algoritmo son los siguientes (`config.py`):

| Parámetro | Valor |
|---|---|
| Distancia entre ruedas `WHEEL_BASE_CM` (L) | 23,5 cm |
| Radio del robot `ROBOT_RADIUS_CM` | 17,095 cm |
| Diámetro del robot `ROBOT_DIAMETER_CM` | 34,19 cm |
| Diámetro de rueda `WHEEL_DIAMETER_CM` | 7,2 cm |
| Velocidad lineal máxima `V_MAX_CM_S` | 38 cm/s |
| Límite de velocidad diferencial `W_MAX_CM_S` | 10 cm/s |
| Periodo de control `CONTROL_DT` | 0,05 s |
| Nombre Bluetooth `BLUETOOTH_NAME` | `C3_UIEC_Grupo1` |

El robot dispone de siete sensores infrarrojos de proximidad, numerados del 0 al 6, que devuelven valores enteros entre 0 y 4095: cuanto más cerca está el obstáculo, mayor es la lectura. Los sensores se calibraron en el laboratorio con obstáculos situados a 5 cm del borde del robot ([`calibracion/CALIBRACION_create3.md`](calibracion/CALIBRACION_create3.md)). Como cada sensor responde de forma distinta, el algoritmo normaliza cada lectura dividiéndola por un factor de sensibilidad igual a la lectura de referencia a 5 cm dividida por 1000. Los ángulos se miden desde el frente del robot y son positivos hacia la izquierda (sentido antihorario).

| Sensor | Posición | Ángulo `IR_SENSOR_ANGLES` | Lectura a 5 cm | Factor de sensibilidad |
|---|---|---|---|---|
| 0 | Lateral izquierdo extremo | +65,3° | 1382 | 1,382 |
| 1 | Intermedio izquierdo | +38,0° | 1121 | 1,121 |
| 2 | Frontal izquierdo interno | +20,0° | 270 | 0,270 |
| 3 | Central | −3,0° | 1045 | 1,045 |
| 4 | Frontal derecho interno | −14,25° | 896 | 0,896 |
| 5 | Intermedio derecho | −34,0° | 672 | 0,672 |
| 6 | Lateral derecho extremo | −65,3° | 901 | 0,901 |

## 2. Algoritmo de esquive por campos de potencial

La función principal es `combined_potential_speeds(q, q_goal, ir_sensors, ...)`, que en cada ciclo de control recibe la pose del robot $q = (x, y, \theta)$, el objetivo activo y las siete lecturas IR, y devuelve las velocidades de las ruedas izquierda y derecha. El cálculo sigue estas etapas:

1. Normalización de las lecturas IR, detección de huecos navegables y de trampas.
2. Velocidad máxima permitida según el espacio libre frontal.
3. Velocidad base a partir del potencial atractivo.
4. Fuerza repulsiva como suma de las contribuciones de los siete sensores.
5. Dirección deseada como promedio ponderado de la dirección al objetivo y la dirección de la fuerza repulsiva, con reducción de velocidad.
6. Velocidad angular proporcional al error de orientación y conversión a velocidades de rueda.

Sin lecturas IR, la función delega en `attractive_wheel_speeds`, que solo aplica el potencial atractivo (Parte 01 de los laboratorios 4 y 5).

### 2.1 Potencial atractivo

Sea $d$ la distancia en centímetros entre el robot y el objetivo activo. El código implementa cuatro funciones de potencial atractivo, seleccionables con `--potential`. Cada una devuelve la magnitud de la velocidad lineal base en cm/s:

| Tipo | Expresión | Ganancia (`config.py`) |
|---|---|---|
| Lineal | $v = k_{lin}\, d$ | `K_LINEAR` = 0,25 |
| Cuadrática | $v = k_{quad}\, d^{2} / 10$ | `K_QUADRATIC` = 0,05 |
| Cónica | $v = 2\, k_{conic} \min(d,\ 100)$ | `K_CONIC` = 0,15 |
| Exponencial | $v = 20\, k_{exp} \left(1 - e^{-d/50}\right)$ | `K_EXPONENTIAL` = 2,5 |

La velocidad base se satura primero a la velocidad máxima permitida por el nivel de seguridad (apartado 2.5) y después a `V_MAX_CM_S` = 38 cm/s. A continuación se aplica una rampa de aceleración: el incremento por ciclo está limitado a `ACCEL_RAMP_CM_S2` · `CONTROL_DT` = 10 · 0,05 = 0,5 cm/s, mientras que la desaceleración no se limita. Por debajo de `TOL_DIST_CM` = 3 cm la velocidad base es nula.

En el cálculo de la dirección (apartado 2.4) solo interviene la dirección hacia el objetivo, $\theta_{att} = \operatorname{atan2}(y_g - y,\ x_g - x)$; la función de potencial determina la velocidad, no el rumbo.

### 2.2 Distancia estimada a partir de la lectura IR

`ir_value_to_distance` convierte una lectura en una distancia al obstáculo, medida desde el sensor. Con $I_n$ la lectura normalizada por el factor de sensibilidad del sensor:

- si $I_n < 25$, se considera que no hay obstáculo y la distancia es `IR_MAX_DISTANCE_CM` = 60 cm;
- si $I_n \ge 1000$, la distancia es 5 cm;
- si $60 \le I_n < 1000$, $d = 5\,(1000 / I_n)^{0{,}65}$;
- si $25 \le I_n < 60$, $d = 5\,(1000 / I_n)^{0{,}70}$.

El resultado se limita al intervalo [4, 60] cm y se corrige según el ángulo del sensor: se multiplica por 1,15 si $|\alpha| > 50°$ (sensores 0 y 6), por 1,08 si $|\alpha| > 30°$ (sensores 1 y 5) y por 1,03 si $|\alpha| > 15°$ (sensor 2). La distancia estimada máxima es, por tanto, 69 cm.

### 2.3 Fuerza repulsiva por sensor

`repulsive_force` recorre los siete sensores. Solo contribuyen los que superan `IR_THRESHOLD_DETECT` = 30 (lectura sin normalizar) y cuya distancia estimada $d_i$ es menor que la distancia de influencia `D_INFLUENCE` = 100 cm; como $d_i \le 69$ cm, con los valores por defecto esta segunda condición siempre se cumple. Para cada sensor se calcula el espacio libre (*clearance*), es decir, la distancia que queda una vez descontado el radio del robot:

$$c_i = d_i - 17{,}095\ \text{cm}$$

La magnitud de la fuerza sigue tres regímenes, con $k_{rep}$ = `K_REPULSIVE` = 300 y $d_{safe}$ = `D_SAFE` = 20 cm:

$$
F_i =
\begin{cases}
10\, k_{rep} & \text{si } c_i < 1\ \text{cm (contacto inminente)} \\
k_{rep} \left( \dfrac{1}{c_i} - \dfrac{1}{d_{safe}} \right)^{2} & \text{si } 1 \le c_i < d_{safe} \\
k_{rep} \left( \dfrac{d_{safe}}{c_i} \right)^{3} \left( 1 - \dfrac{d_i}{d_{influencia}} \right) & \text{si } c_i \ge d_{safe}
\end{cases}
$$

Si el sensor es uno de los dos bordes de un hueco navegable (apartado 2.6), su fuerza se multiplica por `GAP_REPULSION_REDUCTION_FACTOR` = 0,3. La fuerza apunta en sentido opuesto al sensor, con ángulo $\theta + \alpha_i + \pi$, y las siete contribuciones se suman vectorialmente para obtener $\vec F_{rep} = (F_x, F_y)$.

La ganancia $k_{rep}$ que se pasa a esta función se refuerza según los sensores frontales normalizados (2, 3 y 4): se multiplica por 2 si alguno alcanza `IR_THRESHOLD_CRITICAL` = 350 y por 1,5 si alguno alcanza `IR_THRESHOLD_WARNING` = 180. En modo de escape de trampa se multiplica además por `TRAP_REPULSIVE_BOOST` = 1,5.

### 2.4 Combinación de las direcciones atractiva y repulsiva

Si $|\vec F_{rep}| \le 0{,}5$, el robot se orienta directamente hacia el objetivo. En caso contrario, con $\theta_{rep} = \operatorname{atan2}(F_y, F_x)$, se calcula un peso repulsivo y la dirección deseada como promedio ponderado de los vectores unitarios:

$$w_{rep} = \min\!\left(\frac{|\vec F_{rep}|}{3{,}5},\ 0{,}85\right), \qquad w_{att} = 1 - w_{rep}$$

$$\theta_{des} = \operatorname{atan2}\!\big(w_{att} \sin\theta_{att} + w_{rep} \sin\theta_{rep},\ \ w_{att} \cos\theta_{att} + w_{rep} \cos\theta_{rep}\big)$$

La influencia repulsiva nunca supera el 85 %, de modo que el objetivo conserva al menos un 15 % de peso. La velocidad base se reduce según ese peso:

| Condición | Factor aplicado a la velocidad |
|---|---|
| $w_{rep} > 0{,}7$ | $\max(0{,}4;\ 1 - 0{,}6\, w_{rep})$ |
| $0{,}4 < w_{rep} \le 0{,}7$ | $\max(0{,}65;\ 1 - 0{,}4\, w_{rep})$ |
| $w_{rep} \le 0{,}4$ | $\max(0{,}85;\ 1 - 0{,}25\, w_{rep})$ |

### 2.5 Control de velocidad por niveles de seguridad

Antes de calcular la velocidad base se estima el espacio libre frontal mínimo $c_{min}$ con los sensores 1 a 5. A partir de la última velocidad lineal $v$ (8 cm/s si aún es nula) se calcula una distancia de frenado con una desaceleración de 20 cm/s² y un espacio libre efectivo:

$$d_{freno} = \frac{v^{2}}{2 \cdot 20}, \qquad c_{ef} = c_{min} - d_{freno}$$

| Nivel | Condición | Velocidad máxima |
|---|---|---|
| EMERGENCY | $c_{ef} < 5$ o $c_{min} < 3$ cm | 8 cm/s |
| CRITICAL | $c_{ef} < 12$ o $c_{min} < 8$ cm | 15 cm/s |
| WARNING | $c_{ef} < 20$ o $c_{min} < 15$ cm | 25 cm/s |
| CAUTION | $c_{ef} < 30$ o $c_{min} < 25$ cm | 35 cm/s |
| CLEAR | resto de casos | 38 cm/s |

Si se detecta un hueco navegable, la velocidad máxima aumenta un 30 % cuando el hueco más ancho supera el diámetro del robot en más de 30 cm y un 15 % cuando lo supera en más de 15 cm, sin exceder 38 cm/s.

### 2.6 Huecos navegables

`detect_navigable_gaps` busca pares de sensores $i < j$, con $j \le i + 3$, cuyas lecturas normalizadas alcanzan `GAP_BLOCKED_THRESHOLD` = 100 y entre los que todos los sensores intermedios están por debajo de `GAP_CLEAR_THRESHOLD` = 60. Los dos obstáculos se sitúan en el plano del robot a partir de su distancia estimada y su ángulo, y el ancho del hueco es la distancia entre ambos puntos. El hueco es navegable si mide al menos `GAP_MIN_WIDTH_CM` = 65 cm. Un hueco navegable reduce la fuerza repulsiva de sus bordes (apartado 2.3), aumenta la velocidad permitida (apartado 2.5) e impide que la situación se clasifique como trampa.

### 2.7 Escape de trampas

Con `ENABLE_TRAP_ESCAPE` activo, el robot se considera atrapado (por ejemplo, dentro de un obstáculo en forma de C) cuando al menos `TRAP_DETECTION_SENSOR_COUNT` = 5 sensores tienen una lectura normalizada mayor o igual que `TRAP_DETECTION_IR_THRESHOLD` = 100 y no hay ningún hueco navegable. En ese estado la ganancia atractiva se multiplica por `TRAP_ATTRACTIVE_REDUCTION` = 0,3, la repulsiva por `TRAP_REPULSIVE_BOOST` = 1,5, la velocidad base no baja de `TRAP_MIN_FORWARD_SPEED` = 4 cm/s y la ganancia angular se multiplica por `TRAP_ANGULAR_BOOST` = 1,5.

### 2.8 Velocidad angular y velocidades de rueda

El error de orientación es $e = \operatorname{wrap}_{(-\pi,\pi]}(\theta_{des} - \theta)$. Antes de usarlo se limitan los giros hacia obstáculos laterales: si el máximo de los sensores 0 y 1 alcanza 350 y $e > 0{,}3$ rad, el error se limita a 0,1 rad (simétricamente con los sensores 5 y 6 hacia la derecha); si solo alcanza 180 y $|e| > 0{,}5$ rad, el error se reduce a la mitad.

La velocidad lineal se multiplica por $\cos e$, con un mínimo de 0,4 a más de 50 cm del objetivo, 0,3 entre 20 y 50 cm y 0,2 a menos de 20 cm. Se reduce además al 40 %, 65 % u 80 % cuando el espacio libre lateral mínimo (sensores 0, 1, 5 y 6) es inferior a 5, 10 o 15 cm, respectivamente. En nivel CLEAR y a más de 30 cm del objetivo, la velocidad lineal no baja de 8 cm/s.

La velocidad angular es proporcional al error, $\omega = k_{ang}\, e$, con `K_ANGULAR` = 3,0. Esta ganancia se multiplica por 0,33 cuando ninguna lectura normalizada alcanza 100, por 1,5 en escape de trampa, por 1,5 o 1,25 cuando los sensores laterales extremos alcanzan 350 o 180, y se reduce progresivamente hasta el 30 % a menos de 15 cm del objetivo si no hay obstáculos laterales. Después se satura a $|\omega| \le$ `W_MAX_CM_S` / (L/2) ≈ 0,851 rad/s.

Para que el robot avance siempre describiendo arcos y no gire sobre sí mismo, $|\omega|$ se limita a $(v - v_{min}) / (L/2)$, con $v_{min}$ igual a 4 cm/s a más de 30 cm del objetivo, 2 cm/s entre 10 y 30 cm y 0 a menos de 10 cm. La conversión a velocidades de rueda usa la cinemática diferencial con L = 23,5 cm:

$$v_{izq} = v - \frac{L}{2}\,\omega, \qquad v_{der} = v + \frac{L}{2}\,\omega$$

A más de 6 cm del objetivo, si alguna rueda resultara negativa, $\omega$ se reduce a 0,95 · v / (L/2). Cada rueda se satura finalmente a ±38 cm/s.

### 2.9 Navegación por waypoints

En el Laboratorio 5 el robot recorre una secuencia de objetivos $q_i \rightarrow wp_1 \rightarrow \dots \rightarrow wp_n \rightarrow q_f$ definida en `data/points.json`. El objetivo activo se da por alcanzado cuando la distancia es menor que una tolerancia que crece con la distancia recorrida desde el inicio para compensar la deriva de la odometría:

$$tol = \min\!\left(5 + 0{,}2 \cdot \frac{d_{inicio}}{100},\ 8\right)\ \text{cm}$$

## 3. Ejecuciones registradas el 13 de noviembre de 2025

La carpeta [`laboratorio_5_campos_de_potencial/logs/`](laboratorio_5_campos_de_potencial/logs/) contiene los registros CSV que `VelocityLogger` escribió durante las pruebas del Laboratorio 5 con el potencial combinado. Cada fila guarda la marca de tiempo, el tiempo transcurrido, la pose (`x_cm`, `y_cm`, `theta_deg`), la distancia al objetivo activo, las velocidades de rueda, lineal y angular, el error angular, las componentes de la fuerza repulsiva y el número de obstáculos detectados. Las ejecuciones del 13 de noviembre de 2025 son siete, cinco con potencial cónico y dos con potencial cuadrático. La tabla siguiente se ha calculado directamente a partir de esos ficheros; la duración es la diferencia entre el primer y el último valor de `elapsed_s`, como en `utils/analyze_logs.py`:

| Fichero | Potencial | Muestras | Duración (s) | Velocidad lineal máxima (cm/s) | Muestras con obstáculos | Distancia final al objetivo activo (cm) |
|---|---|---|---|---|---|---|
| `velocities_conic_combined_20251113_155954.csv` | Cónico | 397 | 168,3 | 14,92 | 22 | 5,48 |
| `velocities_conic_combined_20251113_163008.csv` | Cónico | 483 | 191,7 | 14,43 | 47 | 6,07 |
| `velocities_conic_combined_20251113_164607.csv` | Cónico | 556 | 238,7 | 8,81 | 289 | 36,49 |
| `velocities_conic_combined_20251113_165346.csv` | Cónico | 408 | 166,4 | 15,50 | 3 | 5,74 |
| `velocities_conic_combined_20251113_171126.csv` | Cónico | 535 | 222,1 | 19,96 | 166 | 6,54 |
| `velocities_quadratic_combined_20251113_172239.csv` | Cuadrático | 470 | 227,5 | 23,00 | 109 | 7,44 |
| `velocities_quadratic_combined_20251113_173725.csv` | Cuadrático | 417 | 202,6 | 24,50 | 71 | 6,01 |

En seis de las siete ejecuciones la distancia al objetivo presenta cinco saltos ascendentes de más de 20 cm entre muestras consecutivas, cada uno precedido de una distancia registrada de entre 5,6 y 7,1 cm, salvo los dos primeros de la ejecución `155954` (9,6 y 17,6 cm); corresponden a cambios de objetivo al alcanzar un waypoint. En esas seis ejecuciones el registro termina con el robot a menos de 8 cm del objetivo activo. La ejecución `164607` no presenta ningún cambio de objetivo: el robot rodeó el primer waypoint sin acercarse a menos de 13,4 cm y el registro termina a 36,49 cm de él. El informe técnico del laboratorio ([`docs/informe_tecnico.md`](laboratorio_5_campos_de_potencial/docs/informe_tecnico.md)) analiza en detalle la ejecución `173725` con los paneles de `images/Figure_1.png` y `images/Figure_2.png`. Los registros pueden analizarse con `utils/analyze_logs.py` (apartado 10).

![Cuatro trayectorias registradas el 13 de noviembre de 2025 sobre el circuito de seis objetivos: cónica casi sin detecciones IR, cónica con obstáculos, cuadrática con obstáculos y cónica que no alcanza el primer waypoint](docs/figures/trajectories_20251113.png)

*Trayectorias de cuatro de las ejecuciones. La línea azul es la odometría registrada; los puntos naranjas, las muestras con alguna detección IR; la línea discontinua, los segmentos rectos entre objetivos (11,73 m). La figura se genera a partir de los CSV con [`docs/figures/plot_logged_runs.py`](docs/figures/plot_logged_runs.py).*

## 4. Progresión de los laboratorios hacia la entrega final

Los laboratorios son etapas sucesivas del mismo trabajo. Cada uno aporta una capacidad que se reutiliza en las etapas posteriores:

| Etapa | Carpeta | Aportación |
|---|---|---|
| Laboratorio 1 | `laboratorio_1_navegacion_basica` | Uso del SDK: salida del dock, desplazamientos, giros, señalización con luces y sonido y detección frontal con el sensor IR central. |
| Laboratorio 2 | `laboratorio_2_deteccion_de_obstaculos` | Parada a 15 cm de un obstáculo (umbral IR 120) y decisión de giro según los sensores laterales (umbral 200). Estos valores se reutilizan en la configuración de `navegacion_por_nodos`. |
| Calibración | `calibracion` | Lecturas de los siete sensores IR con obstáculos a 5 cm en distintos ángulos. De ellas salen los factores de sensibilidad de `config.py`. |
| Laboratorio 3 | `laboratorio_3_exploracion_y_mapeo` | Exploración con registro persistente de lugares y aristas en JSON Lines; es el antecedente del mapa de nodos y aristas de `navegacion_por_nodos`. |
| Navegación por nodos | `navegacion_por_nodos` | Mapeo por teleoperación y navegación entre nodos con Bug2; incorpora además una copia adaptada del navegador por campos de potencial del Laboratorio 4. |
| Laboratorio 4 | `laboratorio_4_potencial_punto_a_punto` | Primera implementación de los campos de potencial atractivo y repulsivo, de un punto inicial a uno final. |
| Laboratorio 5 | `laboratorio_5_campos_de_potencial` | Versión de referencia del algoritmo (apartado 2), navegación por waypoints y primer grafo con Dijkstra. |
| Entrega final | `navegacion_topologica_por_voz` | Sistema integrado: copia del Laboratorio 5 con prioridad del objetivo cerca de los waypoints, rutas calculadas con Dijkstra sobre el mapa del edificio y control por voz. |

Las carpetas no se importan entre sí: cada etapa es autocontenida y, cuando reutiliza código de una etapa anterior, lo hace mediante una copia. Las dependencias por copia son las siguientes:

- `navegacion_por_nodos/core/potential_*.py` adaptan `laboratorio_4_potencial_punto_a_punto/src/` (configuración, campos de potencial, seguridad y registradores), como documenta [`navegacion_por_nodos/docs/MIGRATION_SUMMARY.md`](navegacion_por_nodos/docs/MIGRATION_SUMMARY.md).
- `navegacion_topologica_por_voz/` parte de una copia de `laboratorio_5_campos_de_potencial/`. Salvo los finales de línea, son idénticos `src/safety.py`, `src/sensor_logger.py`, `src/velocity_logger.py`, `PRM02_P01.py`, `utils/visual_point_config.py`, `utils/point_manager.py` y `analysis/`; `PRM02_P02_EQUIPO1.py` y `utils/analyze_logs.py` solo difieren en el enlace al repositorio y en las rutas de búsqueda. Difieren `src/config.py` y `src/potential_fields.py`, que añaden la prioridad del objetivo sobre el obstáculo y la atenuación de la repulsión al aproximarse a un waypoint (parámetros `GOAL_PRIORITY_*` y `APPROACH_*`), y `grafos/`, que contiene el mapa del edificio y un editor ampliado. Se añaden `PRM02_P02_EQUIPO1_grafos.py`, `robot_service.py`, `mcp_server.py`, `robot_bridge.py` y `static/`.

## 5. Prototipo previo: navegación Bug2 sobre un mapa de nodos

Antes del enfoque por campos de potencial se desarrolló un sistema de navegación entre nodos con evasión reactiva basada en el algoritmo Bug2 ([`navegacion_por_nodos/core/ir_avoid.py`](navegacion_por_nodos/core/ir_avoid.py)). El navegador alterna entre los estados `SEEK` (avance hacia el objetivo con control proporcional del rumbo) y `WALL_FOLLOW` (bordeo del obstáculo por el lado más libre), y vuelve a `SEEK` cuando se cumplen a la vez las condiciones de abandono:

- distancia a la recta inicio-objetivo (*M-line*) menor que 5 cm;
- distancia al objetivo al menos 3 cm menor que en el punto de impacto;
- proyección sobre la M-line al menos 2 cm más allá del punto de impacto;
- error de orientación no mayor que `reacquire_deg` = 12°;
- más de 0,5 s desde el último abandono (ventana refractaria).

Las lecturas IR se filtran con un filtro IIR de coeficiente `iir_alpha` = 0,20 y la detección frontal usa histéresis, con activación en `ir_obs_threshold` = 120 y desactivación en el 70 % de ese valor. Los parámetros están en [`navegacion_por_nodos/config.yaml`](navegacion_por_nodos/config.yaml). El mapa se construye por teleoperación (`teleop_mark_nodes.py`): los nodos se guardan en `nodes/nodes.jsonl`, las aristas con sus segmentos cinemáticos en `nodes/edges.jsonl` y la telemetría a 10 Hz en `nodes/logs/`.

## 6. Planificación de rutas con Dijkstra sobre un grafo topológico

En la entrega final el entorno se describe como un grafo ponderado y no dirigido ([`navegacion_topologica_por_voz/grafos/grafo.json`](navegacion_topologica_por_voz/grafos/grafo.json)) con 31 nodos con nombre (por ejemplo `inicio`, `impresora_3d`, `mesa_profesor`, `ascensor` o `puerta_cambio_ala`), sus coordenadas $(x, y, \theta)$ y 32 aristas con peso (33 entradas en el fichero, con la arista 19-21 repetida). Las aristas conectan 24 nodos; los nodos 24 a 30 todavía no tienen aristas y no existe ruta hasta ellos. `grafos/prueba.py` carga el grafo y calcula el camino mínimo con el algoritmo de Dijkstra (`Camino_Minimo_Dijkstra`, con cola de prioridad). `PRM02_P02_EQUIPO1_grafos.py --origin-node A --dest-node B` convierte el camino en un fichero `data/points.json` (nodo de origen como $q_i$, nodos intermedios como waypoints y nodo de destino como $q_f$) y lo recorre con el navegador por campos de potencial. `grafos/visualize.py` es un editor gráfico del grafo. El Laboratorio 5 contiene una versión anterior de estas herramientas con un grafo de ejemplo de 14 nodos.

## 7. Control por voz con OpenAI Realtime y FastMCP

La entrega final permite ordenar destinos al robot por voz. La documentación completa está en [`navegacion_topologica_por_voz/docs/integracion_mcp.md`](navegacion_topologica_por_voz/docs/integracion_mcp.md). Los componentes son:

- `static/index.html`: interfaz web que captura el audio del micrófono y muestra transcripciones, estado y telemetría.
- `robot_bridge.py`: servidor FastAPI en el puerto 8000 que conecta por WebSocket el navegador con la API Realtime de OpenAI (modelo `gpt-4o-realtime-preview-2024-12-17`) y traslada las llamadas a herramientas al servidor MCP.
- `mcp_server.py`: servidor FastMCP con transporte SSE en el puerto 8001 que expone cuatro herramientas: `list_available_locations`, `navigate_robot(destination_id, origin_id)`, `emergency_stop` y `get_robot_status`.
- `robot_service.py`: controlador que mantiene la conexión Bluetooth, calcula la ruta con Dijkstra, ejecuta la navegación en un hilo con su propio bucle de eventos y guarda el último estado en `last_state.json`.

Limitaciones y seguridad del control por voz:

- `mcp_server.py` y `robot_bridge.py` escuchan en todas las interfaces de red (`0.0.0.0`) y no exigen autenticación. Solo deben ejecutarse en una red de confianza o con los puertos 8000 y 8001 cerrados en el cortafuegos.
- `emergency_stop` envía velocidad cero, pero no cancela la misión en curso: la señal de parada solo se comprueba antes de iniciar la misión y el bucle de control vuelve a enviar velocidades en el ciclo siguiente. El robot debe permanecer al alcance para apagarlo manualmente.
- El modelo y la interfaz beta que usa `robot_bridge.py` fueron [retirados por OpenAI](https://developers.openai.com/api/docs/deprecations) el 7 y el 12 de mayo de 2026, y el puente consulta un atributo (`closed`) que no existe en `websockets` 14 o posterior. El control por voz requiere adaptar ese fichero; la navegación entre nodos sin voz no depende de él.

La carpeta `prototipo_realtime/` conserva un prototipo anterior que conecta directamente con la API Realtime y simula las acciones del robot por consola. `terceros/realtime-to-mcp/` contiene una copia de la biblioteca TypeScript de terceros Realtime MCP Proxy, con su propia licencia MIT; no la usa el código Python.

## 8. Estructura del repositorio

| Carpeta | Contenido |
|---|---|
| [`laboratorio_1_navegacion_basica/`](laboratorio_1_navegacion_basica/) | Scripts de la primera práctica: salida del dock, recorridos, inspección y regreso. |
| [`laboratorio_2_deteccion_de_obstaculos/`](laboratorio_2_deteccion_de_obstaculos/) | Etapas 1 a 4 de detección de obstáculos y decisión de giro. |
| [`laboratorio_3_exploracion_y_mapeo/`](laboratorio_3_exploracion_y_mapeo/) | Exploración del entorno con persistencia en JSON Lines (`datos/`). |
| [`laboratorio_4_potencial_punto_a_punto/`](laboratorio_4_potencial_punto_a_punto/) | Primera implementación de campos de potencial, registros y gráficas de seguridad. |
| [`laboratorio_5_campos_de_potencial/`](laboratorio_5_campos_de_potencial/) | Implementación de referencia del algoritmo, waypoints, registros del 13 de noviembre de 2025 y herramientas de análisis. |
| [`navegacion_por_nodos/`](navegacion_por_nodos/) | Mapeo por teleoperación, navegación Bug2 entre nodos, interfaz Tkinter y telemetría. |
| [`navegacion_topologica_por_voz/`](navegacion_topologica_por_voz/) | Entrega final: campos de potencial, grafo con Dijkstra, servidor MCP, puente de voz e interfaz web. |
| [`docs/`](docs/) | Artículo técnico formal en español ([`paper_es.pdf`](docs/paper_es.pdf)) e inglés ([`paper_en.pdf`](docs/paper_en.pdf)), y figuras de los registros con el script que las genera (`figures/`). |
| [`calibracion/`](calibracion/) | Datos de calibración de los siete sensores IR. |
| [`ejemplos_sdk/`](ejemplos_sdk/) | Ejemplos básicos del SDK y referencia de comandos del Create 3. |
| `requirements.txt` | Dependencias de Python del repositorio completo. |

## 9. Requisitos e instalación

El código requiere Python 3.10 o posterior y se comunica con el robot por Bluetooth mediante `irobot-edu-sdk`. Para instalar todas las dependencias:

```bash
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

[`requirements.txt`](requirements.txt) agrupa las dependencias por uso:

| Uso | Paquetes |
|---|---|
| Robot | `irobot-edu-sdk>=0.3.0` |
| Análisis y gráficas | `matplotlib>=3.5.0`, `numpy>=1.21.0`, `pandas>=1.3.0` |
| Configuración y utilidades | `pyyaml>=6.0`, `python-dotenv>=1.0.0` |
| Teleoperación | `pynput>=1.7.6` |
| Interfaz gráfica | `customtkinter>=5.2.0` |
| Control por voz | `openai>=1.0.0`, `openai-agents[voice]>=0.1.0`, `mcp>=1.2.0,<2.0`, `fastmcp>=0.1.0`, `fastapi>=0.104.0`, `uvicorn[standard]>=0.24.0`, `websockets>=12.0`, `websocket-client>=1.6.0` |
| Audio | `sounddevice>=0.4.6`, `pyaudio>=0.2.14`, `pydub>=0.25.1` |

`pyaudio` necesita PortAudio y `pydub` necesita FFmpeg instalados en el sistema (en macOS, `brew install portaudio ffmpeg`; en Debian o Ubuntu, `sudo apt-get install portaudio19-dev ffmpeg`). Solo son necesarios para el control por voz. `navegacion_por_nodos/requirements.txt` y `navegacion_topologica_por_voz/prototipo_realtime/requirements.txt` recogen los subconjuntos de esas dos carpetas. El control por voz requiere además un fichero `.env` en `navegacion_topologica_por_voz/` con la variable `OPENAI_API_KEY`.

## 10. Ejecución

Los scripts usan rutas relativas a su carpeta (`src/`, `data/`, `logs/`, `nodes/`), por lo que deben ejecutarse desde la carpeta correspondiente. Los que controlan el robot se conectan por Bluetooth al nombre `C3_UIEC_Grupo1`; en los laboratorios 4 y 5 puede cambiarse con `--robot`.

Laboratorio 5 (algoritmo de referencia):

```bash
cd laboratorio_5_campos_de_potencial
python utils/visual_point_config.py                     # definir q_i, waypoints y q_f en data/points.json
python PRM02_P01.py --potential conic                   # Parte 01: solo potencial atractivo
python PRM02_P02_EQUIPO1.py --potential conic           # Parte 02: potencial combinado con waypoints
python PRM02_P02_EQUIPO1.py --potential quadratic --k-rep 300 --d-influence 100 --debug
python utils/analyze_logs.py logs/velocities_conic_combined_20251113_171126.csv --plot
python utils/analyze_logs.py logs/ --compare
```

Laboratorio 4:

```bash
cd laboratorio_4_potencial_punto_a_punto
python utils/point_manager.py
python PRM01_P01.py --potential linear
python PRM01_P02_EQUIPO01.py --potential conic
python analysis/analyze_results.py
```

Laboratorios 1 a 3: cada script es independiente y se ejecuta desde su carpeta, por ejemplo:

```bash
cd laboratorio_2_deteccion_de_obstaculos
python T02_Etapa01.py
```

El Laboratorio 3 se ejecuta en orden (`ejercicio1.py`, `ejercicio2.py`, `ejercicio3.py`) y guarda sus datos en `laboratorio_3_exploracion_y_mapeo/datos/`.

Navegación por nodos con Bug2:

```bash
cd navegacion_por_nodos
python teleop_mark_nodes.py      # mapeo por teleoperación (flechas, G para guardar nodo)
python nav_menu.py               # interfaz de navegación entre nodos
python visualize_nodes.py        # visualización del grafo de nodos
```

`reset_nodes.py` borra `nodes/nodes.jsonl`, `nodes/edges.jsonl`, `nodes/VERSION` y `nodes/logs/`, incluidos los registros versionados en el repositorio.

Entrega final (dos terminales y un navegador):

```bash
cd navegacion_topologica_por_voz
python mcp_server.py             # terminal 1: servidor MCP en http://localhost:8001/sse
python robot_bridge.py           # terminal 2: puente de voz e interfaz en http://localhost:8000
```

Con `CONNECT_ROBOT=false`, `mcp_server.py` arranca sin conectarse al robot. La navegación entre dos nodos del grafo también puede lanzarse sin voz:

```bash
python PRM02_P02_EQUIPO1_grafos.py --origin-node 5 --dest-node 4 --potential conic
```

## 11. Plataforma de hardware, créditos y contexto académico

- **SDK oficial utilizado:** toda la comunicación Bluetooth Low Energy, lectura de odometría, sensores infrarrojos y control diferencial del robot se apoya en el módulo oficial de **iRobot Education**, [`iRobotEducation/irobot-edu-python-sdk`](https://github.com/iRobotEducation/irobot-edu-python-sdk) para **iRobot Create 3**.
- **Documentación académica:** [`docs/paper_es.pdf`](docs/paper_es.pdf) (ES) · [`docs/paper_en.pdf`](docs/paper_en.pdf) (EN).
- **Autores del proyecto:** Alan Ariel Salazar y Yago Ramos Sánchez, según las cabeceras del código. Proyecto de dos personas de la asignatura Robots Autónomos, impartida por el profesor Eladio Dapena.
- **Autor del artículo técnico:** Alan Ariel Salazar (Grado en Ingeniería en Sistemas Inteligentes, Universidad Intercontinental de la Empresa — UIE).
- **Periodo experimental:** octubre a diciembre de 2025.
