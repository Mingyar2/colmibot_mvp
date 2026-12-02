"""
Dos COLMIBOT en el laboratorio de Gazebo, cada uno en su namespace (/robot1, /robot2).
Aqui solo va lo de Gazebo (mundo, modelo, puente y TOF simulados); los nodos del robot y de la PC
son los mismos que en el robot real: colmi_robot/launch/robot.launch.py (uno por robot) y
central.launch.py, con sim:=true.

  ros2 launch colmi_sim sim_2robots.launch.py                                # laboratorio, 2 robots
  ros2 launch colmi_sim sim_2robots.launch.py vision:=true                   # + detector YOLO y guardian
  ros2 launch colmi_sim sim_2robots.launch.py patrulla:=true vision:=true    # + localizador ArUco y navegador
  ros2 launch colmi_sim sim_2robots.launch.py demo:=true                     # presentacion

Por robot <r>:
  Gazebo:  /<r>/cmd_vel  /<r>/odom (ruedas)  /<r>/imu  /<r>/tof/scan  /<r>/joint_states  /<r>/camera/image_raw ...
  ROS:     mismos nombres; /<r>/odometria publica en el /tf GLOBAL <r>/odom -> <r>/base_footprint (ruedas + IMU)
           robot_state_publisher en /<r> con frame_prefix "<r>/"; TF fija world -> <r>/odom = pose de arranque.
  Con vision:=true: /<r>/detector_yolo y /<r>/guardian (el control entra por /<r>/cmd_vel_entrada).
YOLO necesita onnxruntime: python_yolo:=<venv>/bin/python.
Las poses de arranque salen de `base:` en laboratorio_rutas.yaml.
"""
import os
import re
from types import SimpleNamespace

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def namespacear_urdf(urdf, ns, con_sensores):
    """Prefija topicos y frames de los plugins de Gazebo del URDF con el namespace del robot."""
    rep = {
        '<topic>cmd_vel</topic>': f'<topic>{ns}/cmd_vel</topic>',
        '<odom_topic>odom</odom_topic>': f'<odom_topic>{ns}/odom</odom_topic>',
        '<tf_topic>tf_ruedas</tf_topic>': f'<tf_topic>{ns}/tf_ruedas</tf_topic>',
        '<topic>imu</topic>': f'<topic>{ns}/imu</topic>',
        '<gz_frame_id>imu_link</gz_frame_id>': f'<gz_frame_id>{ns}/imu_link</gz_frame_id>',
        '<frame_id>odom</frame_id>': f'<frame_id>{ns}/odom</frame_id>',
        '<child_frame_id>base_footprint</child_frame_id>': f'<child_frame_id>{ns}/base_footprint</child_frame_id>',
        '<topic>joint_states</topic>': f'<topic>{ns}/joint_states</topic>',
        '<topic>camera/image_raw</topic>': f'<topic>{ns}/camera/image_raw</topic>',
        '<gz_frame_id>camera_lens_link</gz_frame_id>': f'<gz_frame_id>{ns}/camera_lens_link</gz_frame_id>',
    }
    rep['<topic>tof/scan</topic>'] = f'<topic>{ns}/tof/scan</topic>'
    rep['<gz_frame_id>tof_frente_link</gz_frame_id>'] = f'<gz_frame_id>{ns}/tof_frente_link</gz_frame_id>'
    for a, b in rep.items():
        if a not in urdf:
            raise RuntimeError(f'colmibot.urdf ya no contiene {a!r}: actualizar namespacear_urdf()')
        urdf = urdf.replace(a, b)
    if not con_sensores:
        # El sistema Sensors (render de camaras) va UNA sola vez en el mundo; dos copias renderizan doble.
        urdf = re.sub(r'<plugin filename="gz-sim-sensors-system".*?</plugin>', '', urdf, flags=re.S)
        urdf = urdf.replace('<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>', '')
    return urdf


def poses_de_arranque(rutas, robots):
    """Pose (x, y, yaw) de arranque de cada robot, segun `base:` del YAML de rutas."""
    with open(rutas) as f:
        base = yaml.safe_load(f)['base']
    return {r: (float(base[r]['x']), float(base[r]['y']), float(base[r]['yaw'])) for r in robots}


def leer_config(context):
    """Argumentos del launch ya resueltos (el modo demo fuerza algunos)."""
    arg = lambda n: LaunchConfiguration(n).perform(context)          # noqa: E731
    si = lambda n: arg(n).lower() == 'true'                         # noqa: E731
    c = SimpleNamespace(pkg=get_package_share_directory('colmi_sim'),          # mundos y rutas
                        desc=get_package_share_directory('colmi_description'),  # el robot (URDF)
                        robots=[r.strip() for r in arg('robots').split(',') if r.strip()],
                        vision=si('vision'), patrulla=si('patrulla'), lineas=arg('lineas'), imu=arg('imu'),
                        imgsz=arg('imgsz'), entorno=arg('entorno'), python_yolo=arg('python_yolo'), demo=si('demo'),
                        puerto=arg('puerto_web'), v_max=arg('v_max'))
    # DEMO (presentacion): un pedazo del principal, 2 secundarios (uno al sur, donde R2 cruza el carril de R1) y
    # Gazebo SIN ventana (la pantalla es el tablero web). La velocidad la pasa quien lanza la demo (v_max:=0.40).
    c.secundarios = 'S1,S3' if c.demo else arg('secundarios')
    c.principal_hasta = '48.0' if c.demo else arg('principal_hasta')
    c.gui = (not c.demo) and si('gui')
    if c.demo:
        print('(DEMO) presentacion: principal hasta x=48.0, secundarios S1 y S3, Gazebo sin ventana')
        c.patrulla = c.vision = True
    c.tablero = c.patrulla and si('tablero')
    c.rutas = arg('rutas')
    if not os.path.isabs(c.rutas):
        c.rutas = os.path.join(c.pkg, 'worlds', c.rutas)
    c.poses = poses_de_arranque(c.rutas, c.robots)
    c.urdf = open(os.path.join(c.desc, 'urdf', 'colmibot.urdf')).read()
    return c


def nodos_gazebo(c):
    """Gazebo con el mundo y el reloj."""
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch',
                                                       'gz_sim.launch.py')),
            launch_arguments={'gz_args': ['-r ' + ('' if c.gui else '-s '), 'laboratorio.sdf']}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='puente_reloj',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
    ]


def nodos_robot(c, i, r):
    """El robot r en Gazebo: modelo, aparición, puente de tópicos y TOF simulados."""
    x, y, yaw = c.poses[r]
    urdf_r = namespacear_urdf(c.urdf, r, con_sensores=(i == 0))
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=r,
             parameters=[{'robot_description': urdf_r, 'use_sim_time': True, 'frame_prefix': f'{r}/'}]),
        Node(package='ros_gz_sim', executable='create', name=f'crear_{r}', output='screen',
             arguments=['-topic', f'/{r}/robot_description', '-name', r,
                        '-x', str(x), '-y', str(y), '-z', '0.0', '-Y', str(yaw)]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name=f'puente_{r}',
             arguments=[f'/{r}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                        f'/{r}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                        f'/{r}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                        f'/{r}/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                        f'/{r}/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'] +
                       [f'/{r}/tof/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                        f'/{r}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU']),
        Node(package='colmi_sim', executable='tof_sim', name='tof_sim', namespace=r,
             parameters=[{'use_sim_time': True}]),
    ]


def incluir(launch, **args):
    """Un launch de colmi_robot con sim:=true; los argumentos se pasan como texto. El grupo con alcance propio evita
    que los argumentos de un robot se queden puestos para el siguiente."""
    ruta = os.path.join(get_package_share_directory('colmi_robot'), 'launch', launch)
    texto = {k: (str(v).lower() if isinstance(v, bool) else ','.join(v) if isinstance(v, list) else str(v))
             for k, v in args.items()}
    return GroupAction([IncludeLaunchDescription(PythonLaunchDescriptionSource(ruta),
                                                 launch_arguments={'sim': 'true', **texto}.items())], scoped=True)


def nodos_de_robot(c, r):
    """Lo que corre en el robot r (colmi_robot/robot.launch.py), con la pose de arranque ya calculada."""
    x, y, yaw = c.poses[r]
    return incluir('robot.launch.py', robot=r, rutas=c.rutas, x=x, y=y, yaw=yaw, patrulla=c.patrulla,
                   vision=c.vision, imgsz=c.imgsz, entorno=c.entorno, python_yolo=c.python_yolo,
                   lineas=c.lineas, imu=c.imu, v_max=c.v_max)


def nodos_central(c):
    """Lo que corre en la PC (colmi_robot/central.launch.py)."""
    return [incluir('central.launch.py', rutas=c.rutas, robots=c.robots, tablero=c.tablero,
                    secundarios=c.secundarios, principal_hasta=c.principal_hasta, puerto_web=c.puerto)]


def lanzar(context):
    c = leer_config(context)
    acciones = nodos_gazebo(c)
    for i, r in enumerate(c.robots):
        acciones += nodos_robot(c, i, r) + [nodos_de_robot(c, r)]
    return acciones + nodos_central(c)


ARGUMENTOS = [
    DeclareLaunchArgument('rutas', default_value='laboratorio_rutas.yaml',
                          description='YAML con base: {robot1: {x,y,yaw}, ...} (relativo a worlds/ o ruta completa)'),
    DeclareLaunchArgument('robots', default_value='robot1,robot2'),
    DeclareLaunchArgument('vision', default_value='false'),
    DeclareLaunchArgument('patrulla', default_value='false', description='localizador ArUco + navegador por robot'),
    DeclareLaunchArgument('lineas', default_value='', description='corregir con las lineas guia (vacio = si)'),
    DeclareLaunchArgument('imu', default_value='', description='giro desde el giroscopio (vacio = si; false = ruedas)'),
    DeclareLaunchArgument('imgsz', default_value='', description='entrada del modelo YOLO (vacio = 320)'),
    DeclareLaunchArgument('entorno', default_value='', description='modelo YOLO (vacio = default del nodo; '
                          'coco = respaldo para el robot real)'),
    DeclareLaunchArgument('demo', default_value='false',
                          description='presentacion: principal hasta x=48, S1 y S3, sin ventana de Gazebo '
                                      '(fuerza patrulla y vision)'),
    DeclareLaunchArgument('v_max', default_value='', description='velocidad maxima en m/s (vacio = 0.25)'),
    DeclareLaunchArgument('secundarios', default_value='', description="p. ej. 'S1,S3' (vacio = todos)"),
    DeclareLaunchArgument('principal_hasta', default_value='', description='x maxima del principal (vacio = todo)'),
    DeclareLaunchArgument('gui', default_value='true', description='ventana de Gazebo'),
    DeclareLaunchArgument('python_yolo', default_value='',
                          description='python con onnxruntime (p. ej. <venv>/bin/python)'),
    DeclareLaunchArgument('tablero', default_value='true',
                          description='con patrulla: coordinador + tablero web'),
    DeclareLaunchArgument('puerto_web', default_value='', description='vacio = 8080'),
]


def generate_launch_description():
    pkg = get_package_share_directory('colmi_sim')
    desc = get_package_share_directory('colmi_description')
    return LaunchDescription([
        # share/.. de cada paquete: model://colmi_description/meshes/...; worlds y models de la simulación
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.pathsep.join(
            [os.path.join(desc, '..'), os.path.join(pkg, '..'),
             os.path.join(pkg, 'worlds'), os.path.join(pkg, 'models')])),
        *ARGUMENTOS,
        OpaqueFunction(function=lanzar),
    ])
