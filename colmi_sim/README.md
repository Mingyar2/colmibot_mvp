# colmi_sim — la simulación

Todo lo que solo existe en Gazebo; no se instala en la Raspberry Pi. Dueño: **Mingyar**.

| Carpeta | Qué hay |
|---|---|
| `launch/sim_2robots.launch.py` | 2 robots en el **laboratorio**. Pone Gazebo, el modelo, el puente y los TOF simulados, e incluye `colmi_robot` (robot y central, con `sim:=true`): patrulla, visión y tablero (ver `ros2 launch ... --show-args`) |
| `worlds/` | `laboratorio.sdf` + `_rutas.yaml` + `_plano.json` (el escenario del MVP) |
| `models/` | marcadores ArUco (`aruco_<id>`) y la figura estática del robot |
| `colmi_sim/tof_sim.py` | convierte el lidar simulado en los 3 TOF (`tof/{frente,izq,der}`) |

## Nodos de simulación
- **`tof_sim`.** Gazebo da un solo `gpu_lidar` en abanico (`tof/scan`): un render en vez de tres. El nodo
  lo reparte en los 3 conos de los VL53L0X (frente, izquierda +30°, derecha −30°; ~25°, 2 m) y publica en cada
  `tof/*` la distancia mínima válida del cono (el sensor real reporta lo más cercano), o +inf. El `LaserScan` del
  puente trae los rayos fila por fila con el mismo ángulo horizontal.

## Laboratorio (escenario del MVP)
Los dos robots arrancan en la **pista de seguimiento de línea** (suroeste del taller), mirando al este.
Principal = pasillo transversal del taller; S1 = pasillo central hacia el edificio; S3 = pasillo central al sur.
La escala es **real** (guía de medidas del 2026-11-24): tornos, celda ABB, mesas electroneumáticas y cubículos
van con su medida.

```bash
ros2 launch colmi_sim sim_2robots.launch.py patrulla:=true vision:=true python_yolo:=$PWD/colmi_vision/venv/bin/python
ros2 launch colmi_sim sim_2robots.launch.py demo:=true   # presentación
```
Argumentos útiles: `gui:=false`, `puerto_web:=8080`, `tablero:=false` (sin coordinador ni web),
`robots:=robot1` (un solo robot).

## M9: guion integrado

`colmi_sim/demo_guion.py` pone una persona y un barril durante la ejecución, opera el tablero y comprueba
que ambos robots continúen y regresen a base. El comando `bash tools/demo/demo.sh` lanza todo y guarda
`launch.log`, `guion.txt` y `resultado.json` en `runs/m9/`. La aceptación exige dos `PASS` seguidos desde `main`;
consulta [tools/demo/README.md](../tools/demo/README.md).
