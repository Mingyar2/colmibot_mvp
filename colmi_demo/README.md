# Minidemo de un COLMIBOT en un salón

Demo independiente de la patrulla: **un solo robot** avanza despacio un máximo de 3–4 m,
registra los objetos confirmados por YOLO y se detiene al llegar a la distancia elegida o
cuando el TOF frontal encuentra algo a 0.50 m. No arranca navegador, guardián, coordinador,
tablero ni un segundo robot.

## Qué guarda

Cada ejecución crea una carpeta con:

- `eventos.jsonl`: configuración, inicio, objetos y fin, con hora, pose y distancia.
- `objeto_XX_clase.jpg`: imagen con el recuadro de YOLO.
- `resultado.json`: motivo de término, distancia y número de objetos registrados.

Se registra una vez cada clase detectada y confirmada en el camino. La simulación filtra `cono`, la clase con
la que el modelo del laboratorio reconoce el barril de prueba; el robot real filtra `chair,bench` para el banco.
El argumento `clases:=` deja pasar todas las clases del modelo. La cámara no es el freno: si falta el TOF, su
lectura es inválida o caduca, el robot se detiene. El resultado solo es `PASS` si el recorrido termina de forma
segura y al menos un objeto queda registrado.

## Simulación

```bash
cd ~/Colmi_Git/colmibot_mvp
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to colmi_demo
source install/setup.bash
ros2 launch colmi_demo demo_salon_sim.launch.py \
  python_yolo:=$PWD/colmi_vision/venv/bin/python \
  directorio_salida:=$PWD/runs/demo_salon
```

Por omisión recorre 3.5 m a 0.12 m/s. Para otra distancia dentro del alcance de la demo:

```bash
ros2 launch colmi_demo demo_salon_sim.launch.py distancia_meta_m:=3.0 \
  python_yolo:=$PWD/colmi_vision/venv/bin/python directorio_salida:=$PWD/runs/demo_salon
```

`gui:=false` oculta Gazebo; `mostrar_video:=true` abre la imagen con detecciones. La distancia
se calcula con la odometría de Gazebo. El salón contiene el mismo barril de prueba usado en la demo M9, a 4.2 m
del arranque; Gazebo lo obtiene de Fuel y puede necesitar internet la primera vez.

## Robot físico: preparación pendiente

La parte física **todavía no está probada**. Antes de poner el robot en el piso:

1. Probar ROS → motores con las ruedas elevadas y comprobar el paro por watchdog.
2. Instalar la biblioteca Arduino `Adafruit_VL53L0X`. En `colmi_driver/firmware/comibot_twist/comibot_twist.ino`,
   confirmar `TOF_SDA`, `TOF_SCL` y `TOF_XSHUT`, y cambiar `TOF_HABILITADO` a `true`. Está desactivado
   a propósito: sin esos datos reales el firmware no anuncia un TOF inexistente.
3. Probar el TOF a 0.2, 0.5 y 1 m. El ESP32 envía `TOF,<milímetros>`; el puente publica
   `/robot1/tof/frente`. Una lectura inválida llega como NaN y bloquea el avance.
4. Instalar en la Pi el paquete ROS `usb_cam`, conectar la C920 y comprobar `/dev/video0` y el puerto serial.
5. Como todavía no hay encoders, medir con cinta la distancia real al ejecutar un tramo corto y ajustar
   `velocidad_estimada_m_s`. Sin encoders, la distancia del reporte es **estimada por tiempo**, no medida.

Arranque, inicialmente con las ruedas elevadas y el paro físico accesible:

```bash
ros2 launch colmi_demo demo_salon_real.launch.py \
  puerto_serial:=/dev/ttyUSB0 video_device:=/dev/video0 \
  velocidad_m_s:=0.08 velocidad_estimada_m_s:=0.08 \
  python_yolo:=$PWD/colmi_vision/venv/bin/python \
  directorio_salida:=$PWD/runs/demo_salon mostrar_video:=true
```

Para la prueba en piso, alinear el robot con el banco, despejar el paso y usar 0.05–0.08 m/s.
Debe detenerse ante el TOF aunque YOLO no reconozca el objeto. La aceptación física exige dos corridas
seguidas, revisar la distancia real con cinta y comprobar los archivos y las fotos; hasta entonces no se
debe presentar esta versión como validada en hardware.
