"""Lo que corre UNA vez, en la PC del operador: coordinador y tablero web.

  ros2 launch colmi_robot central.launch.py rutas:=<ruta>/laboratorio_rutas.yaml    # tablero en http://<ip>:8080
La simulación lo incluye con sim:=true.
"""
import importlib.util

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def modulo_existe(modulo):
    """True si el módulo ya está instalado: durante la integración puede faltar cualquiera de los dos nodos."""
    try:
        return importlib.util.find_spec(modulo) is not None
    except ModuleNotFoundError:
        return False


def leer_config(context):
    """Argumentos ya resueltos, con su tipo. Los que van vacíos quedan en None (manda el valor del nodo)."""
    arg = lambda n: LaunchConfiguration(n).perform(context)          # noqa: E731
    si = lambda n: arg(n).lower() == 'true'                         # noqa: E731
    o = lambda n, tipo: tipo(arg(n)) if arg(n) else None            # noqa: E731
    robots = [r.strip() for r in arg('robots').split(',') if r.strip()] or None
    mods = {m: modulo_existe(m) for m in ('colmi_patrulla.coordinador', 'colmi_tablero.tablero_web')}
    faltan = [m for m, ok in mods.items() if not ok]
    if si('tablero') and faltan:
        print(f'[colmi_robot] AVISO: aun no existe {", ".join(faltan)}: se omite solo ese nodo')
    return dict(sim=si('sim'), rutas=arg('rutas'), robots=robots,
                coordinador=si('tablero') and mods['colmi_patrulla.coordinador'],
                tablero=si('tablero') and mods['colmi_tablero.tablero_web'],
                secundarios=o('secundarios', str), principal_hasta=o('principal_hasta', float),
                puerto=o('puerto_web', int))


def opcionales(**valores):
    """Solo los parámetros que se dieron: si el argumento va vacío, manda el valor por defecto del nodo."""
    return {k: v for k, v in valores.items() if v is not None}


def nodos_tablero(c):
    """Coordinador (reglas de la patrulla, /tablero/estado) y servidor web (http://<ip>:puerto)."""
    nodos = []
    if c['coordinador']:
        nodos.append(Node(package='colmi_patrulla', executable='coordinador', name='coordinador', output='screen',
                          parameters=[{'use_sim_time': c['sim'], 'rutas': c['rutas'],
                                       **opcionales(robots=c['robots'], secundarios=c['secundarios'],
                                                    principal_hasta=c['principal_hasta'])}]))
    if c['tablero']:
        nodos.append(Node(package='colmi_tablero', executable='tablero_web', name='tablero_web', output='screen',
                          parameters=[{'rutas': c['rutas'], **opcionales(robots=c['robots'], puerto=c['puerto'])}]))
    return nodos


def lanzar(context):
    c = leer_config(context)
    return nodos_tablero(c)


ARGUMENTOS = [
    DeclareLaunchArgument('sim', default_value='false', description='true = en Gazebo (use_sim_time)'),
    DeclareLaunchArgument('rutas', default_value='', description='ruta completa al <lugar>_rutas.yaml'),
    DeclareLaunchArgument('robots', default_value='', description='p. ej. robot1,robot2 (vacío = esos dos)'),
    DeclareLaunchArgument('tablero', default_value='true', description='coordinador + tablero web'),
    DeclareLaunchArgument('secundarios', default_value='', description="p. ej. 'S1,S3' (vacío = todos)"),
    DeclareLaunchArgument('principal_hasta', default_value='', description='x máxima del principal (vacío = todo)'),
    DeclareLaunchArgument('puerto_web', default_value='', description='vacío = 8080'),
]


def generate_launch_description():
    return LaunchDescription([*ARGUMENTOS, OpaqueFunction(function=lanzar)])
