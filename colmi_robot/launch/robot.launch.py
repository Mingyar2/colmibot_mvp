"""Lo que corre en UN robot: odometría, patrulla (localizador, navegador) y visión (detector YOLO, guardián).

  ros2 launch colmi_robot robot.launch.py robot:=robot1 x:=0.0 y:=0.0 yaw:=0.0      # en la Pi
La simulación lo incluye por robot con sim:=true (y pone ella el modelo, los sensores simulados y su TF).
En el real, colmi_driver añade movimiento por cmd_vel y TOF frontal opcional; encoders e IMU siguen pendientes.
"""
import importlib.util
import os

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


def modulo_existe(modulo):
    """True si el módulo ya está en el paquete instalado: setup.py declara los ejecutables desde F1,
    pero el código de cada nodo llega después (F3–F5)."""
    try:
        return importlib.util.find_spec(modulo) is not None
    except ModuleNotFoundError:
        return False


def leer_config(context):
    """Argumentos ya resueltos, con su tipo. Los que van vacíos quedan en None (manda el valor del nodo)."""
    arg = lambda n: LaunchConfiguration(n).perform(context)          # noqa: E731
    si = lambda n: arg(n).lower() == 'true'                         # noqa: E731
    o = lambda n, tipo: (tipo(arg(n)) if tipo is not bool else si(n)) if arg(n) else None   # noqa: E731
    hay_patrulla = paquete_existe('colmi_patrulla')
    hay_vision = paquete_existe('colmi_vision')
    hay_driver = paquete_existe('colmi_driver') and modulo_existe('colmi_driver.serial_bridge')
    if si('patrulla') and not hay_patrulla:
        print('[colmi_robot] AVISO: colmi_patrulla no esta instalado: sin odometria, localizador ni navegador')
    if si('vision') and not hay_vision:
        print('[colmi_robot] AVISO: colmi_vision no esta instalado: sin detector ni guardian')
    if not si('sim') and si('driver') and not hay_driver:
        print('[colmi_robot] AVISO: colmi_driver no esta instalado: el robot real no recibira cmd_vel')
    mods = {m: hay_patrulla and modulo_existe(f'colmi_patrulla.{m}')
            for m in ('odometria', 'localizador_aruco', 'navegador')}
    mods.update({m: hay_vision and modulo_existe(f'colmi_vision.{m}')
                 for m in ('detector_yolo', 'guardian')})
    faltan = [m for m in ('odometria', 'localizador_aruco', 'navegador') if hay_patrulla and not mods[m]]
    faltan_v = [m for m in ('detector_yolo', 'guardian') if hay_vision and not mods[m]]
    if faltan:
        print(f'[colmi_robot] AVISO: colmi_patrulla aun no tiene {", ".join(faltan)}: esos nodos no arrancan')
    if faltan_v:
        print(f'[colmi_robot] AVISO: colmi_vision aun no tiene {", ".join(faltan_v)}: esos nodos no arrancan')
    c = dict(r=arg('robot'), sim=si('sim'), rutas=arg('rutas'), patrulla=si('patrulla') and hay_patrulla,
             vision=si('vision') and hay_vision, mods=mods,
             driver=not si('sim') and si('driver') and hay_driver,
             puerto_serial=arg('puerto_serial'), baudios=o('baudios', int),
             imgsz=o('imgsz', int), entorno=o('entorno', str), python_yolo=arg('python_yolo'),
             lineas=o('lineas', bool), imu=o('imu', bool), v_max=o('v_max', float))
    if arg('x'):
        c['pose'] = (float(arg('x')), float(arg('y')), float(arg('yaw')))
    else:
        print(f"[colmi_robot] AVISO ({c['r']}): sin x/y/yaw se usa (0, 0, 0); la simulación siempre los pasa")
        c['pose'] = (0.0, 0.0, 0.0)
    return c


def opcionales(**valores):
    """Solo los parámetros que se dieron: si el argumento va vacío, manda el valor por defecto del nodo."""
    return {k: v for k, v in valores.items() if v is not None}


def nodos_base(c):
    """Modelo y enlace serial en el real; odometría de ruedas + giroscopio cuando existan sus datos."""
    r = c['r']
    nodos = []
    if not c['sim']:
        urdf = os.path.join(get_package_share_directory('colmi_description'), 'urdf', 'colmibot.urdf')
        nodos.append(Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=r,
                          parameters=[{'robot_description': open(urdf).read(), 'frame_prefix': f'{r}/'}]))
    if c['driver']:
        nodos.append(Node(package='colmi_driver', executable='esp32_bridge', name='esp32_bridge', namespace=r,
                          output='screen', parameters=[{'puerto': c['puerto_serial'],
                                                       **opcionales(baudios=c['baudios'])}]))
    if c['mods']['odometria']:
        nodos.append(Node(package='colmi_patrulla', executable='odometria', name='odometria', namespace=r,
                          parameters=[{'use_sim_time': c['sim'], **opcionales(usar_imu=c['imu'])}]))
    return nodos


def nodos_patrulla(c):
    """Con patrulla: localizador ArUco (publica world -> <r>/odom) y navegador. Sin ella, una TF fija."""
    r, (x, y, yaw), sim = c['r'], c['pose'], c['sim']
    if not (c['patrulla'] and c['mods']['localizador_aruco'] and c['mods']['navegador']):
        return [Node(package='tf2_ros', executable='static_transform_publisher', name=f'world_a_{r}_odom',
                     arguments=['--x', str(x), '--y', str(y), '--yaw', str(yaw),
                                '--frame-id', 'world', '--child-frame-id', f'{r}/odom'])]
    salida = 'cmd_vel_entrada' if c['vision'] and c['mods']['guardian'] else 'cmd_vel'
    return [
        Node(package='colmi_patrulla', executable='localizador_aruco', name='localizador_aruco', namespace=r,
             output='screen', parameters=[{'use_sim_time': sim, 'rutas': c['rutas'], 'x': x, 'y': y, 'yaw': yaw,
                                           **opcionales(usar_lineas=c['lineas'])}]),
        Node(package='colmi_patrulla', executable='navegador', name='navegador', namespace=r, output='screen',
             parameters=[{'use_sim_time': sim, 'rutas': c['rutas'], **opcionales(v_max=c['v_max']),
                          'salida': salida}]),
    ]


def nodos_vision(c):
    """Detector YOLO y guardián que frena con visión + TOF. Solo los módulos que ya existen."""
    if not c['vision']:
        return []
    r, sim = c['r'], c['sim']
    nodos = []
    if c['mods']['detector_yolo']:
        nodos.append(Node(package='colmi_vision', executable='detector_yolo', name='detector_yolo', namespace=r,
                          output='screen', prefix=c['python_yolo'] or None,
                          parameters=[{'use_sim_time': sim, 'hz_max': 5.0,
                                       **opcionales(imgsz=c['imgsz'], entorno=c['entorno'])}]))
    if c['mods']['guardian']:
        nodos.append(Node(package='colmi_vision', executable='guardian', name='guardian', namespace=r,
                          output='screen', parameters=[{'use_sim_time': sim, 'topico_vision': 'vision/objetos'}]))
    return nodos


def lanzar(context):
    c = leer_config(context)
    return nodos_base(c) + nodos_patrulla(c) + nodos_vision(c)


ARGUMENTOS = [
    DeclareLaunchArgument('robot', default_value='robot1', description='namespace del robot'),
    DeclareLaunchArgument('sim', default_value='false', description='true = en Gazebo (use_sim_time)'),
    DeclareLaunchArgument('driver', default_value='true', description='en el real: puente serial cmd_vel -> ESP32'),
    DeclareLaunchArgument('puerto_serial', default_value='/dev/ttyUSB0', description='puerto USB del ESP32'),
    DeclareLaunchArgument('baudios', default_value='115200', description='velocidad del enlace serial'),
    DeclareLaunchArgument('rutas', default_value='', description='ruta completa al <lugar>_rutas.yaml'),
    DeclareLaunchArgument('x', default_value='', description='pose de arranque'),
    DeclareLaunchArgument('y', default_value='0.0'),
    DeclareLaunchArgument('yaw', default_value='0.0'),
    DeclareLaunchArgument('patrulla', default_value='false', description='localizador ArUco + navegador'),
    DeclareLaunchArgument('vision', default_value='false', description='detector YOLO + guardián'),
    DeclareLaunchArgument('imgsz', default_value='', description='entrada del modelo YOLO (vacío = 320)'),
    DeclareLaunchArgument('entorno', default_value='', description='modelo YOLO por entorno (vacío = default '
                          'del nodo; coco = respaldo para el robot real)'),
    DeclareLaunchArgument('python_yolo', default_value='', description='python con onnxruntime (vacío = el del '
                          'sistema)'),
    DeclareLaunchArgument('lineas', default_value='', description='corregir con las líneas guía (vacío = sí)'),
    DeclareLaunchArgument('imu', default_value='', description='giro desde el giroscopio (vacío = sí; false = ruedas)'),
    DeclareLaunchArgument('v_max', default_value='', description='velocidad máxima en m/s (vacío = 0.25)'),
]


def generate_launch_description():
    return LaunchDescription([*ARGUMENTOS, OpaqueFunction(function=lanzar)])
