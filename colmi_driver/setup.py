"""Empaquetado ament_python de colmi_driver."""
from glob import glob

from setuptools import find_packages, setup

package_name = 'colmi_driver'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/firmware/comibot_twist', glob('firmware/comibot_twist/*.ino')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Mingyar',
    maintainer_email='mingyar@colmibot.local',
    description='Puente serial entre ROS 2 y el ESP32 del COLMIBOT',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'esp32_bridge = colmi_driver.serial_bridge:main',
        ],
    },
)
