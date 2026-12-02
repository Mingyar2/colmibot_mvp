# colmi_patrulla — navegación (y el coordinador)

Dueño: **Fernando**, salvo `coordinador.py`, que es de **Mingyar** (M6–M8). Contrato de tópicos:
[docs/TOPICOS.md](../docs/TOPICOS.md).

## Estado: F1, esqueleto del paquete

Este paquete solo trae, por ahora, el empaquetado `ament_python` y `geometria.py` con su prueba. Los nodos llegan
en sus propios commits del plan del MVP:

| Ejecutable (`setup.py`) | Módulo | Llega en | Dueño |
|---|---|---|---|
| `odometria` | `colmi_patrulla/odometria.py` | F3 | Fernando |
| `localizador_aruco` | `colmi_patrulla/localizador_aruco.py` (+ `lineas.py`) | F4 | Fernando |
| `navegador` | `colmi_patrulla/navegador.py` (+ `rutas.py` de F2) | F5 | Fernando |
| `coordinador` | `colmi_patrulla/coordinador.py` | M6 | Mingyar |

Los cuatro ejecutables ya están declarados en `setup.py`, así que `colcon build` instala sus lanzadores. **Hasta que
llegue su módulo, `ros2 run colmi_patrulla <ejecutable>` falla con `ModuleNotFoundError`.** No hay módulos de relleno.
Para añadir un nodo basta crear su archivo con una función `main(args=None)`: no hace falta tocar `setup.py`.

## Procedencia

Todo sale del proyecto completo `colmibot_by_team`, etiqueta `v2.0` (`11aabc5`). Los archivos de origen son iguales
en `v2.0` y en `f246bf3`, la punta de la copia recibida.

Los cambios de estilo cumplen el `.flake8` del repo con los plugins de docstrings e imports activos. No cambian el
código ejecutable ni las pruebas.

| Archivo | Estado | Origen en v2.0 |
|---|---|---|
| `colmi_patrulla/geometria.py` | código tal cual; el docstring de `yaw_de` se partió para caber en 100 columnas | `colmi_patrulla/colmi_patrulla/`, introducido en `7e7e92e` |
| `test/test_geometria.py` | pruebas tal cual; con docstring de módulo y de cada prueba | `colmi_patrulla/test/`, introducido en `7e7e92e` |
| `colmi_patrulla/__init__.py` | con docstring de paquete (en v2.0 estaba vacío) | `colmi_patrulla/`, introducido en `f0cb01b` |
| `setup.cfg`, `resource/colmi_patrulla` | tal cual | `colmi_patrulla/`, introducidos en `f0cb01b` |
| `setup.py` | sin el ejecutable `enlace`; con `tests_require=['pytest']`, que es lo que hace a `colcon test` usar pytest; con docstring y una línea entre grupos de imports | `colmi_patrulla/setup.py` |
| `package.xml` | con `<test_depend>python3-pytest</test_depend>`, que declara la dependencia de prueba para rosdep | `colmi_patrulla/package.xml` |

Las dependencias del `package.xml` son las de v2.0. F1 solo usa `math`. Las demás las usan los nodos de F2–F5 y M6.

## Pruebas

```bash
colcon build --packages-select colmi_patrulla
colcon test --packages-select colmi_patrulla && colcon test-result --verbose
cd colmi_patrulla && python3 -m pytest -q test/
```
