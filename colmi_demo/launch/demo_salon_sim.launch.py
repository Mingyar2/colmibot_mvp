"""Un solo COLMIBOT en un salon simple: 3.5 m, YOLO, TOF y registro local."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def namespacear_urdf(urdf, robot):
    reemplazos = {
        '<topic>cmd_vel</topic>': f'<topic>{robot}/cmd_vel</topic>',
        '<odom_topic>odom</odom_topic>': f'<odom_topic>{robot}/odom</odom_topic>',
        '<tf_topic>tf_ruedas</tf_topic>': f'<tf_topic>{robot}/tf_ruedas</tf_topic>',
        '<topic>imu</topic>': f'<topic>{robot}/imu</topic>',
        '<gz_frame_id>imu_link</gz_frame_id>': f'<gz_frame_id>{robot}/imu_link</gz_frame_id>',
        '<frame_id>odom</frame_id>': f'<frame_id>{robot}/odom</frame_id>',
        '<child_frame_id>base_footprint</child_frame_id>': f'<child_frame_id>{robot}/base_footprint</child_frame_id>',
        '<topic>joint_states</topic>': f'<topic>{robot}/joint_states</topic>',
        '<topic>camera/image_raw</topic>': f'<topic>{robot}/camera/image_raw</topic>',
        '<gz_frame_id>camera_lens_link</gz_frame_id>': f'<gz_frame_id>{robot}/camera_lens_link</gz_frame_id>',
        '<topic>tof/scan</topic>': f'<topic>{robot}/tof/scan</topic>',
        '<gz_frame_id>tof_frente_link</gz_frame_id>': f'<gz_frame_id>{robot}/tof_frente_link</gz_frame_id>',
    }
    for original, nuevo in reemplazos.items():
        if original not in urdf:
            raise RuntimeError(f'Falta {original!r} en el URDF; actualizar la demo del salon')
        urdf = urdf.replace(original, nuevo)
    return urdf


def lanzar(context):
    valor = lambda nombre: LaunchConfiguration(nombre).perform(context)  # noqa: E731
    robot = valor('robot')
    paquete = get_package_share_directory('colmi_demo')
    descripcion = get_package_share_directory('colmi_description')
    with open(os.path.join(descripcion, 'urdf', 'colmibot.urdf'), encoding='utf-8') as archivo:
        urdf = namespacear_urdf(archivo.read(), robot)
    mundo = os.path.join(paquete, 'worlds', 'salon.sdf')
    gz = ExecuteProcess(cmd=['gz', 'sim', '-r'] + ([] if valor('gui') == 'true' else ['-s']) + [mundo],
                        output='screen')
    nodos = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=robot,
             parameters=[{'robot_description': urdf, 'use_sim_time': True, 'frame_prefix': f'{robot}/'}]),
        Node(package='ros_gz_sim', executable='create', name=f'crear_{robot}', output='screen',
             arguments=['-topic', f'/{robot}/robot_description', '-name', robot, '-x', '0', '-y', '0', '-z', '0']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name=f'puente_{robot}',
             arguments=[f'/{robot}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                        f'/{robot}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                        f'/{robot}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                        f'/{robot}/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                        f'/{robot}/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                        f'/{robot}/tof/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='puente_reloj',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        Node(package='colmi_sim', executable='tof_sim', name='tof_sim', namespace=robot,
             parameters=[{'use_sim_time': True}]),
        Node(package='colmi_vision', executable='detector_yolo', name='detector_yolo', namespace=robot,
             output='screen', prefix=valor('python_yolo') or None,
             parameters=[{'use_sim_time': True, 'entorno': 'laboratorio', 'hz_max': 5.0,
                          'clases': valor('clases')}]),
    ]
    demo = Node(package='colmi_demo', executable='demo_salon', name='demo_salon', namespace=robot, output='screen',
                parameters=[{'use_sim_time': True, 'usar_odometria': True, 'cerrar_al_terminar': True,
                             'distancia_meta_m': float(valor('distancia_meta_m')),
                             'velocidad_m_s': float(valor('velocidad_m_s')),
                             'directorio_salida': valor('directorio_salida')}])
    nodos += [
        demo,
        Node(package='rqt_image_view', executable='rqt_image_view', name='video_demo',
             arguments=[f'/{robot}/vision/yolo_debug'], condition=IfCondition(valor('mostrar_video'))),
    ]
    cierre = RegisterEventHandler(OnProcessExit(target_action=demo, on_exit=[EmitEvent(event=Shutdown())]))
    limpieza_gz = RegisterEventHandler(OnProcessExit(target_action=gz, on_exit=[
        ExecuteProcess(cmd=['pkill', '-TERM', '-f', f'^gz sim .*{mundo}$'])
    ]))
    return [gz] + nodos + [cierre, limpieza_gz]


def generate_launch_description():
    paquete = get_package_share_directory('colmi_demo')
    descripcion = get_package_share_directory('colmi_description')
    return LaunchDescription([
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.pathsep.join([
            os.path.join(descripcion, '..'), os.path.join(paquete, 'worlds')])),
        DeclareLaunchArgument('robot', default_value='robot1'),
        DeclareLaunchArgument('distancia_meta_m', default_value='3.5'),
        DeclareLaunchArgument('velocidad_m_s', default_value='0.12'),
        DeclareLaunchArgument('directorio_salida', default_value=''),
        DeclareLaunchArgument('python_yolo', default_value=''),
        DeclareLaunchArgument('clases', default_value='cono', description='Clases YOLO a registrar; vacio = todas'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('mostrar_video', default_value='false'),
        OpaqueFunction(function=lanzar),
    ])
