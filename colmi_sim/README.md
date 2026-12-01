# colmi_sim — la simulación

Todo lo que solo existe en Gazebo; no se instala en la Raspberry Pi. Dueño: **Mingyar**.

| Carpeta | Qué hay |
|---|---|
| `launch/sim_2robots.launch.py` | 2 robots en el **laboratorio** (por defecto) o en otro mundo. Pone Gazebo, el modelo, el puente, los TOF simulados y RViz, e incluye `colmi_robot` (robot y central, con `sim:=true`): patrulla, visión, tablero, mando (ver `ros2 launch ... --show-args`) |
| `worlds/` | `laboratorio.sdf` + `_rutas.yaml` (**escenario principal**: el lugar real), `planta_industrial.sdf` + `_rutas.yaml` (la usan la 9f y las pruebas de corte y señal; la demo es del laboratorio), `escolar.sdf`, `escolar_n2.sdf`. **Generados**: se editan los generadores de `tools/generadores/`, no el `.sdf` |
| `models/` | marcadores ArUco (`aruco_<id>`) y la figura estática del robot |
| `colmi_sim/tof_sim.py` | convierte el lidar simulado en los 3 TOF (`tof/{frente,izq,der}`) |
| `colmi_sim/mundo_rviz.py` | dibuja en RViz el mismo mundo que simula Gazebo |

## Nodos de simulación
- **`tof_sim`.** Gazebo da un solo `gpu_lidar` en abanico (`tof/scan`, 85 × 25°): un render en vez de tres. El nodo
  lo reparte en los 3 conos de los VL53L0X (frente, izquierda +30°, derecha −30°; ~25°, 2 m) y publica en cada
  `tof/*` la distancia mínima válida del cono (el sensor real reporta lo más cercano), o +inf. El `LaserScan` del
  puente trae los rayos fila por fila con el mismo ángulo horizontal.
- **`mundo_rviz`.** Lee el mismo `.sdf` que Gazebo (parámetro `mundo`), recorre modelos → links → visuals sumando
  poses y convierte cada geometría en un `Marker` (box → CUBE, cylinder → CYLINDER, sphere/ellipsoid → SPHERE, plane
  → placa, polyline → TRIANGLE_LIST extruido, mesh → MESH_RESOURCE; los `<include>` se buscan en
  `GZ_SIM_RESOURCE_PATH`). Como sale del mismo archivo que la física, un mundo nuevo aparece en RViz sin dibujar nada.

## Laboratorio (escenario principal)
`tools/generadores/generar_laboratorio.py` lo arma desde el croquis del edificio (`laboratorio_croquis.py`: muros, puertas
y muebles en px). Los dos robots arrancan en la **pista de seguimiento de línea** (suroeste del taller), mirando al este.
Principal = pasillo transversal del taller (1.1 m); S1 = pasillo central hacia el edificio; S3 = pasillo central al sur.
Cada robot arranca en su **base con nombre** si tiene una asignada en el tablero (`config.yaml` del lugar); si no, en la
del mapa. Con visión, el laboratorio usa su propio YOLO (`entorno` laboratorio, 10 clases; `entrenamiento/MODELOS.md`).
Sin S2: entre tornos y cubículos quedan 0.66 m. La escala es **real** (guía de medidas del 2026-11-24, `MEDIDAS` en
`generar_laboratorio.py`): el croquis no tiene una sola escala, así que px → m se interpola por tramos. Tornos, celda
ABB, mesas electroneumáticas y cubículos van con su medida (`TAMANO_REAL`).

```bash
ros2 launch colmi_sim sim_2robots.launch.py patrulla:=true vision:=true python_yolo:=$PWD/entrenamiento/venv/bin/python
ros2 launch colmi_sim sim_2robots.launch.py demo:=true ...   # lo que usa tools/demo/demo.sh
```
Argumentos útiles: `detector:=yolo|formas`, `wifi_sim:="ap=0,0;muerta=x0,y0,x1,y1"`, `mando_id:=N`, `gui:=false`, `puerto_web:=8080`,
`dir_recorridos:=<carpeta>` (recorridos, bases y papeles del tablero; vacío = `~/.ros/colmi_recorridos`. La demo usa una
vacía para salir igual siempre y no tocar la del usuario).
