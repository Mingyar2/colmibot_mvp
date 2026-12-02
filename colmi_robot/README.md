# colmi_robot — cómo arrancar el COLMIBOT

Dueño: **Mingyar**. Solo tiene launch: los nodos viven en `colmi_patrulla` (odometría, localizador,
navegador, coordinador), `colmi_vision` (detector YOLO, guardián) y `colmi_tablero` (tablero web).
La simulación (`colmi_sim/launch/sim_2robots.launch.py`) incluye estos mismos dos con `sim:=true`,
así que en Gazebo y en el robot real corre lo mismo.

| Launch | Dónde | Qué lanza |
|---|---|---|
| `robot.launch.py` | en cada robot (Raspberry Pi) | `robot_state_publisher` (solo en el real), `odometria`; con `patrulla`: `localizador_aruco` y `navegador`; con `vision`: `detector_yolo` y `guardian` |
| `central.launch.py` | una vez, en la PC del operador | con `tablero`: `coordinador` y `tablero_web` |

```bash
# en la Pi de robot1
ros2 launch colmi_robot robot.launch.py robot:=robot1 rutas:=$HOME/laboratorio_rutas.yaml
# en la PC del operador
ros2 launch colmi_robot central.launch.py rutas:=$PWD/colmi_sim/worlds/laboratorio_rutas.yaml   # http://<ip>:8080
```
La pose de arranque la pasa la simulación (`x`, `y`, `yaw`); sin ellas arranca en (0, 0, 0).

**Falta para el robot real:** el driver del ESP32 (motores, ruedas, IMU y TOF) y el de la cámara. Cuando existan, se
agregan a `robot.launch.py`. Los tópicos que esperan los nodos están en [docs/TOPICOS.md](../docs/TOPICOS.md).
