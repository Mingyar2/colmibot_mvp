# colmi_patrulla — navegación (y el coordinador)

Dueño: **Fernando**, salvo `coordinador.py`, que es de **Mingyar** (M6–M8). Contrato de tópicos:
[docs/TOPICOS.md](../docs/TOPICOS.md).

## Estado: F1–F4 (rutas, odometría y localizador ArUco) y M6–M8 (coordinador completo del MVP)

Este paquete trae el empaquetado `ament_python`, `geometria.py`, `rutas.py` (clase `Grafo`, que lee
`<lugar>_rutas.yaml` y devuelve listas de puntos), `odometria.py` y el `coordinador`. Además de recibir el estado de
navegación, guardián y visión y publicar `/tablero/estado`, el coordinador ya atiende `iniciar`, `detener`, `base` y
`descartar`, recorre el principal, alterna los secundarios y pide verificar un camino desconocido o vencido. Las
obstrucciones pausan al robot, crean una alerta con ubicación y foto, y solo se reanudan al despejarse o descartarse.
Los demás nodos llegan en sus propios commits del plan del MVP:

| Ejecutable (`setup.py`) | Módulo | Llega en | Dueño |
|---|---|---|---|
| `odometria` | `colmi_patrulla/odometria.py` | F3 | Fernando |
| `localizador_aruco` | `colmi_patrulla/localizador_aruco.py` (+ `lineas.py`) | F4 | Fernando |
| `navegador` | `colmi_patrulla/navegador.py` (+ `rutas.py` de F2) | F5 | Fernando |
| `coordinador` | `colmi_patrulla/coordinador.py` | M6–M8 ✅ | Mingyar |

Los cuatro ejecutables ya están declarados en `setup.py`, así que `colcon build` instala sus lanzadores. **Hasta que
llegue su módulo, `ros2 run colmi_patrulla <ejecutable>` falla con `ModuleNotFoundError`.** No hay módulos de relleno.
Para añadir un nodo basta crear su archivo con una función `main(args=None)`: no hace falta tocar `setup.py`.
Desde F3, `odometria` ya tiene su módulo.
Desde F4, `localizador_aruco` también lo tiene (con `lineas.py`). `robot.launch.py` lo arranca solo con `patrulla:=true`
y cuando ya existe `navegador`. Hasta F5 sigue la TF fija `world -> <r>/odom`.

## Procedencia

Todo sale del proyecto completo `colmibot_by_team`, etiqueta `v2.0` (`11aabc5`). Los archivos de origen son iguales
en `v2.0` y en `f246bf3`, la punta de la copia recibida.

Los cambios de estilo cumplen el `.flake8` del repo con los plugins de docstrings e imports activos. No cambian el
código ejecutable ni las pruebas.

| Archivo | Estado | Origen en v2.0 |
|---|---|---|
| `colmi_patrulla/geometria.py` | código tal cual; el docstring de `yaw_de` se partió para caber en 100 columnas | `colmi_patrulla/colmi_patrulla/`, introducido en `7e7e92e` |
| `colmi_patrulla/odometria.py` | tal cual, byte a byte (blob `52aa43a`, 124 líneas), sin cambios de estilo (pasa el `.flake8` del repo, que ignora D, I y Q). Usa `rclpy`, `tf2_ros`, `geometry_msgs`, `nav_msgs`, `sensor_msgs` y `std_msgs`, ya declarados en `package.xml`. Su docstring remite a la sección "Por qué así" del README de v2.0, que este README no trae | `colmi_patrulla/colmi_patrulla/`; introducido en `f0cb01b`, docstring abreviado y una línea partida en `3ceb327` |
| `test/test_geometria.py` | pruebas tal cual; con docstring de módulo y de cada prueba | `colmi_patrulla/test/`, introducido en `7e7e92e` |
| `colmi_patrulla/__init__.py` | con docstring de paquete (en v2.0 estaba vacío) | `colmi_patrulla/`, introducido en `f0cb01b` |
| `setup.cfg`, `resource/colmi_patrulla` | tal cual | `colmi_patrulla/`, introducidos en `f0cb01b` |
| `setup.py` | sin el ejecutable `enlace`; con `tests_require=['pytest']`, que es lo que hace a `colcon test` usar pytest; con docstring y una línea entre grupos de imports | `colmi_patrulla/setup.py` |
| `package.xml` | con `<test_depend>python3-pytest</test_depend>`, que declara la dependencia de prueba para rosdep | `colmi_patrulla/package.xml` |
| `colmi_patrulla/rutas.py` | sin los desvíos a salones: `Grafo` ya no lee la clave `desvios` del YAML (queda `desvios = {}`) y `recorrido_secundario(sid)` pierde `saltar_hasta`; las demás rutas, firmas y constantes, tal cual, sin cambios de estilo (pasa el `.flake8` del repo, que ignora D, I y Q). Diferencia visible: en `laboratorio_rutas.yaml`, S1 va al fondo y regresa sin entrar a cubículos ni salones | `colmi_patrulla/colmi_patrulla/` (blob `9116c1e`); introducido en `f0cb01b`, desvíos en `a4e9a33`, salida de la base en `91fb916` |
| `test/test_salida_base.py` | tal cual (blob `55048e1`) | `colmi_patrulla/test/`, introducido en `91fb916` |
| `colmi_patrulla/localizador_aruco.py` | tal cual, byte a byte (blob `47d2a22`, 268 líneas), sin cambios de estilo (pasa el `.flake8` del repo). Corrige x, y con ArUco y yaw solo con la línea guía. Usa `rutas.Grafo` (F2), `lineas.py`, OpenCV, `cv_bridge` y numpy, ya declarados en `package.xml`. Su docstring remite a la sección "Por qué así" del README de v2.0, que este README no trae | `colmi_patrulla/colmi_patrulla/`; introducido en `f0cb01b`, `__init__` partido en funciones en `a880a77`, docstring abreviado en `3ceb327` |
| `colmi_patrulla/lineas.py` | código tal cual (blob `dfa5e9e`). Dos líneas del docstring del módulo se partieron para caber en 120 columnas | `colmi_patrulla/colmi_patrulla/`, introducido en `f0cb01b` |
| `test/test_lineas.py` | tal cual (blob `9f925a4`) | `colmi_patrulla/test/`, introducido en `d572b72` |
| `colmi_patrulla/coordinador.py` | M6–M8 simplificado: conserva conexión, estado del tablero, órdenes, poses, eventos, plan de patrulla, verificación del camino, alertas de obstrucción, fotos y reanudación; sin recorridos enseñados, bases con nombre, salones, WiFi, control manual ni cambio de papeles. Las funciones puras del plan y ubicación se adaptaron dentro de este archivo para no adelantar módulos de navegación de F5 | `coordinador.py`, `plan.py` y `lugares.py` de `colmi_patrulla/colmi_patrulla/` en v2.0 |

Las dependencias del `package.xml` son las de v2.0. F1 solo usa `math`, F2 añade `yaml`, F3 usa los mensajes de
odometría e IMU, y M8 usa OpenCV, NumPy y `sensor_msgs/Image` para las fotos; todas estaban ya declaradas.
`test_desvios.py` de v2.0 no se incorpora. `test_coordinador_base.py`, `test_plan_patrulla.py` y `test_alertas.py`
son nuevas: usan robots falsos por ROS para comprobar el tablero, el plan, las alertas, el descarte, la reanudación,
el caso al fondo de un secundario y el guardado real de un JPEG.

## Pruebas

```bash
colcon build --packages-select colmi_patrulla
colcon test --packages-select colmi_patrulla && colcon test-result --verbose
cd colmi_patrulla && python3 -m pytest -q test/
```
