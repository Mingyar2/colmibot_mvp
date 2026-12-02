import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'colmi_robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mingyar',
    maintainer_email='mingyar@colmibot.local',
    description='Cómo arrancar el COLMIBOT: lo que corre en cada robot y lo que corre en la PC del operador',
    license='Apache-2.0',
    entry_points={'console_scripts': []},
)
