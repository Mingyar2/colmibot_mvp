# colmi_patrulla — navegación (y el coordinador)

Dueño: **Fernando**, salvo `coordinador.py`, que es de **Mingyar** (M6–M8). Contrato de tópicos:
[docs/TOPICOS.md](../docs/TOPICOS.md).

## Estado: F1–F5 (rutas, odometría, localizador ArUco y navegador) y M6–M8 (coordinador completo del MVP)

Este paquete trae el empaquetado `ament_python`, `geometria.py`, `rutas.py` (clase `Grafo`, que lee
`<lugar>_rutas.yaml` y devuelve listas de puntos), `odometria.py`, `localizador_aruco.py` (con `lineas.py`),
`navegador.py` y el `coordinador`. Además de recibir el estado de navegación, guardián y visión y publicar
`/tablero/estado`, el coordinador ya atiende `iniciar`, `detener`, `base` y
`descartar`, recorre el principal, alterna los secundarios y pide verificar un camino desconocido o vencido. Las
obstrucciones pausan al robot, crean una alerta con ubicación y foto, y solo se reanudan al despejarse o descartarse.
Cada nodo llegó en su propio commit del plan del MVP:

| Ejecutable (`setup.py`) | Módulo | Llega en | Dueño |
|---|---|---|---|
| `odometria` | `colmi_patrulla/odometria.py` | F3 | Fernando |
| `localizador_aruco` | `colmi_patrulla/localizador_aruco.py` (+ `lineas.py`) | F4 | Fernando |
| `navegador` | `colmi_patrulla/navegador.py` (+ `rutas.py` de F2) | F5 ✅ | Fernando |
| `coordinador` | `colmi_patrulla/coordinador.py` | M6–M8 ✅ | Mingyar |

Los cuatro ejecutables están declarados en `setup.py` desde F1 y, desde F5, los cuatro tienen su módulo: `odometria`
(F3), `localizador_aruco` con `lineas.py` (F4), `navegador` (F5) y `coordinador` (M6–M8). No hubo módulos de relleno
ni hizo falta tocar `setup.py`. Con `patrulla:=true`, `robot.launch.py` ya arranca el localizador y el navegador, y la
TF `world -> <r>/odom` la publica el localizador; con `patrulla:=false` sigue la TF fija.

## Navegador (`nav/orden`, JSON)

| `tipo` | Qué hace |
|---|---|
| `principal` (`hasta`: x) | recorre el principal (o solo hasta x) y vuelve por el otro carril a la puerta de la base |
| `secundario` (`id`) | entra, llega al fondo y vuelve al carril |
| `base` · `cruce` (`id`) | va a su base y queda con el yaw de la base · va al carril frente a un cruce |
| `puntos` (`puntos`, `yaw`) | ruta explícita en el marco `world` |
| `detener` · `pausa` · `reanudar` | cancela la ruta · se queda quieto conservándola · sigue |
| `mirar` (`yaw`) · `fin_mirar` | voltea en su lugar y se queda viendo · sigue donde iba |
| `manual` · `automatico` | deja de seguir su ruta y reenvía lo que llega por `cmd_vel_manual` (el tablero) · vuelve a su ruta |

`nav/estado` (2 Hz y en cada cambio): `libre`, `navegando`, `pausa`, `sin_avance`, `llego`, `mirando`, `observando`,
`manual`, con `robot`, `orden`, `pausa`, `manual`, `punto`, `n_puntos`, `sin_avance_s` y, si hay pose, `x`, `y`, `yaw` y `tramo`. La salida
va a `cmd_vel_entrada` (el guardián frena) o directo a `cmd_vel` cuando no hay visión: lo decide `robot.launch.py`.

**La vuelta completa son dos órdenes**, igual que en v2.0: `principal` termina en la puerta de la base
(`base: puerta_x` sobre el carril oeste). Para meter al robot a su lugar se usa una segunda orden, `base`; el
coordinador la envía cuando el operador pide regresar a base. Durante la patrulla continua, al terminar `principal`
comienza otra vuelta.

**Girar en su lugar.** Si el rumbo difiere más de `giro_entrar_rad` (0.25) el robot gira quieto hasta bajar de
`giro_salir_rad` (0.05); al avanzar, el giro se limita a `w_avance` (0.25 rad/s). Medido en Gazebo en el proyecto
completo (2026-11-17): girar mientras avanza hacía patinar las llantas.

**Vigilancia de avance (`sin_avance`).** Si manda avanzar y en `sin_avance_s` (3 s) el robot no se movió 5 cm,
publica `sin_avance` y sigue mandando; el coordinador lo trata como posible obstrucción. La cuenta usa el reloj ROS
del nodo (`ahora()`, como el coordinador y el guardián): en Gazebo, con `use_sim_time`, es el tiempo simulado, así que
una simulación lenta o pausada no da avisos falsos. `pausa` no cuenta; `reanudar`, `fin_mirar` y una ruta nueva
empiezan la cuenta de nuevo. En el robot real el reloj ROS es la hora del sistema: un ajuste brusco de hora puede dar
un aviso falso momentáneo o retrasar uno real.

**Control manual.** Con `manual`, el navegador reenvía a su salida (al guardián, que sigue frenando ante
obstáculos) cada `Twist` de `cmd_vel_manual`. Hombre muerto: si pasan `manual_timeout_s` (0.5 s del reloj ROS) sin
comandos, manda un alto una vez. El coordinador lo activa con las órdenes del tablero `tomar_control` y
`devolver_control`; "Detener todo" y "A la base" también lo devuelven a automático. Al
devolverlo, la ruta se calcula otra vez desde donde quedó el robot (robot1 empieza otra vuelta); si está fuera de los
pasillos, sigue en manual hasta que se le lleve a uno.

**Cierre.** Con SIGINT (Ctrl+C o el cierre del launch) o SIGTERM (`kill`), el navegador publica un `Twist` nulo con
ROS todavía activo y termina con código 0. `main` no usa el manejador de señales de rclpy (la idea es del guardián):
las dos señales solo piden salir del ciclo, que gira con `spin_once` con límite de tiempo para atenderlas aunque no
llegue `/clock`. Al cerrar un launch llegan dos señales seguidas (Ctrl+C va a todo el grupo y `ros2 launch` la
reenvía); la segunda no corta el cierre. Tras publicar espera hasta 1 s el acuse de los suscriptores: si el nodo se
destruye de inmediato, con la máquina cargada el mensaje a veces no llega. No cubre SIGKILL, una caída del proceso ni
la pérdida de comunicación: ahí el robot depende de quien reciba la velocidad (el guardián frena si deja de recibir
comandos).

**Desviación respecto de `PLAN_MVP.md` (pendiente de acordar con Mingyar).** *Actualización: el control manual
volvió (ver "Control manual"); lo que sigue describe cómo estaba antes.* El plan pedía quitar
`manual`/`automatico`, `mirar`/`fin_mirar`, `puntos` y `on_manual`. F5 quita solo lo del mando: las órdenes
`manual` y `automatico`, `on_manual`, la suscripción a `cmd_vel_manual`, el hombre muerto (`manual_timeout_s`), el
estado `manual` y el campo `manual` de `nav/estado`.
**Conserva `mirar`, `fin_mirar` y `puntos`** porque el coordinador integrado (M7–M8) las usa: `mirar`/`fin_mirar` y
el estado `observando` para verificar un camino desconocido o vencido, y `puntos` para regresar del fondo de un
secundario con aviso. Sin ellas esas dos funciones del coordinador se quedarían esperando. Una orden `manual` o
`automatico` ya no hace nada: el navegador la rechaza con un aviso. La excepción debe quedar acordada con Mingyar
antes de integrar F5.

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
| `colmi_patrulla/navegador.py` | sin el mando manual (25 líneas borradas de las 242 de v2.0, blob `23bc55a`) y con dos correcciones que sí cambian código de v2.0 (+28/−11 líneas; quedan 234). Fuera: órdenes `manual` y `automatico`, `on_manual`, suscripción a `cmd_vel_manual`, parámetro `manual_timeout_s` y su hombre muerto, estado `manual` y campo `manual` de `nav/estado`. Se conservan `mirar`, `fin_mirar` y `puntos` (ver "Desviación respecto de `PLAN_MVP.md`"). Correcciones: (1) la vigilancia de avance lee el reloj ROS del nodo con el método nuevo `ahora()` en lugar de `time.monotonic()`: en v2.0 contaba en reloj de pared y, con el simulador por debajo de ~12 % de tiempo real, publicaba `sin_avance` con el robot avanzando; (2) `main` atiende SIGINT y SIGTERM sin el manejador de señales de rclpy: en v2.0 el manejador de señales de rclpy invalidaba el contexto antes del `finally` y el `Twist` nulo de cierre nunca salía (`RCLError`, código 1). Umbrales, firmas, órdenes, estados y JSON, sin cambio. Sin cambios de estilo (pasa el `.flake8` del repo). Usa `rutas.Grafo` (F2), `geometria.py` (F1), `rclpy`, `tf2_ros`, `geometry_msgs` y `std_msgs`, ya declarados en `package.xml` | `colmi_patrulla/colmi_patrulla/`; introducido en `f0cb01b`, uso de `geometria.py` en `b67b66c`, docstring abreviado en `3ceb327` |
| `colmi_patrulla/coordinador.py` | M6–M8 simplificado: conserva conexión, estado del tablero, órdenes, poses, eventos, plan de patrulla, verificación del camino, alertas de obstrucción, fotos y reanudación; sin recorridos enseñados, bases con nombre, salones, WiFi, control manual ni cambio de papeles. Las funciones puras del plan y ubicación se adaptaron dentro de este archivo para no adelantar módulos de navegación de F5 | `coordinador.py`, `plan.py` y `lugares.py` de `colmi_patrulla/colmi_patrulla/` en v2.0 |

Las dependencias del `package.xml` son las de v2.0. F1 solo usa `math`, F2 añade `yaml`, F3 usa los mensajes de
odometría e IMU, F4 y M8 usan OpenCV y NumPy (F4 además `cv_bridge`; M8, `sensor_msgs/Image` para las fotos) y F5
no añade ninguna; todas estaban ya declaradas.
`test_desvios.py` de v2.0 no se incorpora. `test_navegador.py` es nueva (v2.0 no tenía pruebas del navegador):
comprueba en proceso, con el reloj ROS puesto a mano, que la falta de avance se detecta a los 3 s de ese reloj, que el
reloj de pared no cuenta, que `pausa`, `reanudar` y una ruta nueva reinician la cuenta, y que SIGINT y SIGTERM
publican el `Twist` nulo con ROS activo y esperan su acuse, aunque llegue una segunda señal a medio cierre.
`test_coordinador_base.py`, `test_plan_patrulla.py` y `test_alertas.py` son nuevas: usan robots falsos por ROS para
comprobar el tablero, el plan, las alertas, el descarte, la reanudación, el caso al fondo de un secundario y el
guardado real de un JPEG.

## Pruebas

```bash
colcon build --packages-select colmi_patrulla
colcon test --packages-select colmi_patrulla && colcon test-result --verbose
cd colmi_patrulla && python3 -m pytest -q test/
```
