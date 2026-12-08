# colmi_driver — enlace con el ESP32

Convierte `/<robot>/cmd_vel` (`geometry_msgs/Twist`) en líneas seriales `v,w` a 115200 baudios.
Es una integración del firmware y del puente proporcionados por Sergio, ampliada con reenvío periódico,
paro al cerrar y watchdog de 0.5 s en el ESP32. **La Pi y el ESP32 deben usar los mismos baudios**; si se
cambia el parámetro `baudios` en ROS, también hay que cambiar `Serial.begin` y volver a cargar el firmware.

**Alcance actual: movimiento y TOF frontal opcional para la minidemo.** El firmware no entrega encoders ni IMU;
por tanto este paquete no publica `odom` ni `imu` y no habilita todavía la patrulla autónoma física. Cuando se
configura el VL53L0X, el firmware envía `TOF,<milímetros>` y el puente publica `tof/frente` (`sensor_msgs/Range`).
El TOF está desactivado por omisión hasta confirmar sus pines; `TOF,-1` y lecturas fuera de 0.03–2.0 m se publican
como NaN para que el consumidor bloquee el avance.

## Pines del firmware

| Señal | GPIO ESP32 |
|---|---:|
| Motor izquierdo, dirección | 14 |
| Motor izquierdo, PWM | 27 |
| Motor derecho, dirección | 26 |
| Motor derecho, PWM | 25 |

Estos valores fueron corregidos tras la prueba de Vic con ruedas en el aire del 7 de diciembre: **DIR = LOW en
ambos motores para avanzar**. Los GPIO 32 y 33 corresponden al encoder derecho, no al motor izquierdo. El resto
del mapa de conexiones sigue pendiente. El ancho de vía se ajustó a 0.22 m para coincidir con el URDF. La constante de 0.5 m/s
conserva la **escala de PWM en lazo abierto** del programa original: no es una velocidad física medida ni una
garantía de que el robot alcance ese valor. La Pi y el ESP32 acotan `v` y `w`, y el firmware limita ambas
ruedas proporcionalmente para que el PWM quede dentro de su intervalo permitido.

## Instalación

El firmware está en `firmware/comibot_twist/comibot_twist.ino`. Abrirlo con Arduino IDE, seleccionar el modelo
exacto de ESP32 y cargarlo por USB. La compilación todavía no se ha verificado porque falta confirmar esa placa.
Para la minidemo hace falta además la biblioteca `Adafruit_VL53L0X`, confirmar `TOF_SDA`, `TOF_SCL` y `TOF_XSHUT`,
y poner `TOF_HABILITADO=true`; si no, el firmware conserva el movimiento pero no envía telemetría TOF.

En la Raspberry Pi hace falta `python3-serial`, ROS 2 Jazzy y el workspace compilado:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select colmi_driver colmi_robot
source install/setup.bash
```

Para probar solamente el enlace, con las ruedas elevadas y un paro físico accesible:

```bash
ros2 launch colmi_robot robot.launch.py robot:=robot1 patrulla:=false vision:=false \
  puerto_serial:=/dev/ttyUSB0
```

En otra terminal, un avance breve y de baja velocidad:

```bash
ros2 topic pub --once /robot1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"
```

El puente deja de reenviar esa velocidad después de 0.5 s y manda cero; el ESP32 también frena por su propio
watchdog si deja de recibir tramas válidas, incluso si sigue llegando tráfico inválido. Un comando no finito
provoca un paro inmediato en ambos extremos. Al cerrar el nodo con `Ctrl+C` envía otra orden de paro.
Patrulla y visión están desactivadas por defecto en el launch físico y deben activarse explícitamente solo
cuando existan sus sensores.

Antes de la primera prueba hay que confirmar pines, alimentación, tierra común, sentido de giro de cada motor
y el nombre real del puerto (`/dev/ttyUSB0`, `/dev/ttyACM0`, etc.). No probar en el suelo hasta verificar el
paro por desconexión y el sentido de ambas ruedas con el robot elevado.
