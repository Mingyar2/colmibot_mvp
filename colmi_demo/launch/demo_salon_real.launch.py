"""Minidemo en el robot fisico: ESP32, TOF frontal, C920, YOLO COCO y registro."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def lanzar(context):
    valor = lambda nombre: LaunchConfiguration(nombre).perform(context)  # noqa: E731
    robot = valor('robot')
    robot_launch = os.path.join(get_package_share_directory('colmi_robot'), 'launch', 'robot.launch.py')
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(robot_launch), launch_arguments={
            'robot': robot, 'sim': 'false', 'patrulla': 'false', 'vision': 'false', 'driver': 'true',
            'puerto_serial': valor('puerto_serial'), 'baudios': valor('baudios'),
        }.items()),
        Node(package='usb_cam', executable='usb_cam_node_exe', name='camara_c920', namespace=robot,
             output='screen', parameters=[{
                 'video_device': valor('video_device'), 'image_width': 640, 'image_height': 480,
                 'framerate': 15.0, 'pixel_format': 'yuyv', 'camera_frame_id': f'{robot}/camera_lens_link',
             }]),
        Node(package='colmi_vision', executable='detector_yolo', name='detector_yolo', namespace=robot,
             output='screen', prefix=valor('python_yolo') or None,
             parameters=[{'use_sim_time': False, 'entorno': 'coco', 'hz_max': 5.0,
                          'clases': valor('clases')}]),
        Node(package='colmi_demo', executable='demo_salon', name='demo_salon', namespace=robot, output='screen',
             parameters=[{'use_sim_time': False, 'usar_odometria': False,
                          'distancia_meta_m': float(valor('distancia_meta_m')),
                          'velocidad_m_s': float(valor('velocidad_m_s')),
                          'velocidad_estimada_m_s': float(valor('velocidad_estimada_m_s')),
                          'directorio_salida': valor('directorio_salida')}]),
        Node(package='rqt_image_view', executable='rqt_image_view', name='video_demo',
             arguments=[f'/{robot}/vision/yolo_debug'], condition=IfCondition(valor('mostrar_video'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='robot1'),
        DeclareLaunchArgument('puerto_serial', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baudios', default_value='115200'),
        DeclareLaunchArgument('video_device', default_value='/dev/video0'),
        DeclareLaunchArgument('distancia_meta_m', default_value='3.5'),
        DeclareLaunchArgument('velocidad_m_s', default_value='0.08'),
        DeclareLaunchArgument('velocidad_estimada_m_s', default_value='0.08'),
        DeclareLaunchArgument('directorio_salida', default_value=''),
        DeclareLaunchArgument('python_yolo', default_value=''),
        DeclareLaunchArgument('clases', default_value='chair,bench',
                              description='Clases COCO a registrar; vacio = todas'),
        DeclareLaunchArgument('mostrar_video', default_value='false'),
        OpaqueFunction(function=lanzar),
    ])
