# colmi_robot — cómo arrancar el COLMIBOT

Dueño: **Mingyar**. Solo tiene launch: los nodos viven en `colmi_driver` (enlace serial al ESP32),
`colmi_patrulla` (odometría, localizador, navegador, coordinador), `colmi_vision` (detector YOLO, guardián)
y `colmi_tablero` (tablero web). La simulación (`colmi_sim/launch/sim_2robots.launch.py`) incluye los mismos
nodos superiores con `sim:=true`, pero deja el enlace serial fuera porque Gazebo proporciona el hardware simulado.

| Launch | Dónde | Qué lanza |
|---|---|---|
| `robot.launch.py` | en cada robot (Raspberry Pi) | `robot_state_publisher` y `esp32_bridge` (solo en el real), `odometria`; con `patrulla`: `localizador_aruco` y `navegador`; con `vision`: `detector_yolo` y `guardian` |
| `central.launch.py` | una vez, en la PC del operador | con `tablero`: `coordinador` y `tablero_web` |

```bash
# En la Pi de robot1: solo modelo y enlace con el ESP32, con las ruedas elevadas.
ros2 launch colmi_robot robot.launch.py robot:=robot1 patrulla:=false vision:=false \
  puerto_serial:=/dev/ttyUSB0

# Cuando existan odometría y sensores físicos: activar explícitamente patrulla y visión.
ros2 launch colmi_robot robot.launch.py robot:=robot1 rutas:=$HOME/laboratorio_rutas.yaml \
  patrulla:=true vision:=true

# En la PC del operador
ros2 launch colmi_robot central.launch.py rutas:=$PWD/colmi_sim/worlds/laboratorio_rutas.yaml   # http://<ip>:8080
```
La pose de arranque la pasa la simulación (`x`, `y`, `yaw`); sin ellas arranca en (0, 0, 0).

`colmi_driver` actualmente solo lleva `cmd_vel` a los motores y frena por watchdog. **Todavía no publica
encoders/odometría e IMU**, así que la patrulla autónoma física sigue pendiente. El TOF frontal opcional se
añadió para la minidemo D3, pero falta configurar sus pines y probarlo en hardware. También falta integrar
la cámara. Las precauciones y el firmware están en [colmi_driver/README.md](../colmi_driver/README.md); los
tópicos que esperan los nodos están en [docs/TOPICOS.md](../docs/TOPICOS.md).
