# Laboratorio 3 — Exploración y mapeo del entorno

Tercera práctica, finalizada el 14 de octubre de 2025 («Conocer el entorno y aprender»). El robot explora el entorno, registra los lugares en los que se detiene ante un obstáculo y reutiliza esa información en ejecuciones posteriores.

## Contenido

| Fichero o carpeta | Descripción |
|---|---|
| `ejercicio1.py` | Exploración autónoma: avanza hasta un obstáculo, registra la posición y las lecturas IR, decide el giro con los sensores laterales y termina cuando ambos lados están bloqueados. |
| `ejercicio2.py` | Exploración con información previa: carga el mapa y prioriza las zonas no visitadas. |
| `ejercicio3.py` | Entorno dinámico: compara las lecturas actuales con las almacenadas (umbral `DELTA_IR` = 30) y actualiza el mapa. |
| `datos/T03_Entorno.jsonl` | Lugares registrados (identificador, pose, lecturas IR y marca de tiempo). |
| `datos/T03_Entorno_edges*.jsonl` | Aristas entre lugares consecutivos (giro y distancia). |

Los scripts leen y escriben los ficheros de `datos/` con rutas relativas a su propia ubicación.

## Ejecución

Los ejercicios se ejecutan en orden:

```bash
cd laboratorio_3_exploracion_y_mapeo
python ejercicio1.py
python ejercicio2.py
python ejercicio3.py
```

## Relación con el resto del trabajo

El registro persistente de lugares y aristas en JSON Lines es el antecedente del mapa de nodos (`nodes.jsonl`) y aristas (`edges.jsonl`) de `navegacion_por_nodos` y, más tarde, del grafo topológico de la entrega final.
