"""Lo que corre UNA vez, en la PC del operador: coordinador y tablero web.

  ros2 launch colmi_robot central.launch.py rutas:=<ruta>/laboratorio_rutas.yaml    # tablero en http://<ip>:8080
La simulación lo incluye con sim:=true.
"""
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def paquete_existe(nombre):
    """True si el paquete está instalado en el workspace (colcon build + source)."""
    try:
        get_package_share_directory(nombre)
        return True
    except PackageNotFoundError:
        return False


def leer_config(context):
    """Argumentos ya resueltos, con su tipo. Los que van vacíos quedan en None (manda el valor del nodo)."""
    arg = lambda n: LaunchConfiguration(n).perform(context)          # noqa: E731
    si = lambda n: arg(n).lower() == 'true'                         # noqa: E731
    o = lambda n, tipo: tipo(arg(n)) if arg(n) else None            # noqa: E731
    robots = [r.strip() for r in arg('robots').split(',') if r.strip()] or None
    if si('tablero') and not (paquete_existe('colmi_patrulla') and paquete_existe('colmi_tablero')):
        print('[colmi_robot] AVISO: falta colmi_patrulla o colmi_tablero: sin coordinador ni tablero web')
    return dict(sim=si('sim'), rutas=arg('rutas'), robots=robots,
                tablero=si('tablero') and paquete_existe('colmi_patrulla') and paquete_existe('colmi_tablero'),
                secundarios=o('secundarios', str), principal_hasta=o('principal_hasta', float),
                puerto=o('puerto_web', int))


def opcionales(**valores):
    """Solo los parámetros que se dieron: si el argumento va vacío, manda el valor por defecto del nodo."""
    return {k: v for k, v in valores.items() if v is not None}


def nodos_tablero(c):
    """Coordinador (reglas de la patrulla, /tablero/estado) y servidor web (http://<ip>:puerto)."""
    if not c['tablero']:
        return []
    return [
        Node(package='colmi_patrulla', executable='coordinador', name='coordinador', output='screen',
             parameters=[{'use_sim_time': c['sim'], 'rutas': c['rutas'],
                          **opcionales(robots=c['robots'], secundarios=c['secundarios'],
                                       principal_hasta=c['principal_hasta'])}]),
        Node(package='colmi_tablero', executable='tablero_web', name='tablero_web', output='screen',
             parameters=[{'rutas': c['rutas'], **opcionales(robots=c['robots'], puerto=c['puerto'])}]),
    ]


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
