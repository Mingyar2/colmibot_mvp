# colmi_description — el robot

Modelo del COLMIBOT: sirve igual en simulación y en el robot real. Dueño: **Mingyar**.

| Carpeta | Qué hay |
|---|---|
| `urdf/colmibot.urdf` | cinemática, inercias, ruedas locas, cámara C920, 3 TOF y la IMU BMI270 (con sus plugins de Gazebo) |
| `meshes/` | piezas exportadas de SolidWorks (`.stl`); Body, Llanta y C920 en mm (`scale 0.001`), Plato y Holder en m |
| `rviz/colmibot_view.rviz` | vista de RViz de un robot |
| `launch/display.launch.py` | solo el modelo en RViz, con sliders de las ruedas |

```bash
ros2 launch colmi_description display.launch.py
```
Las colisiones son cajas simples (no las mallas) y no se modela la electrónica interna: reducen el cálculo sin cambiar
el comportamiento. Si cambia el URDF, regenerar la figura de adorno: `python3 tools/generadores/generar_figura_robot.py`.
