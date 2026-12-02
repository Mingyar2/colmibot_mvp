"""Empaquetado ament_python de colmi_patrulla."""
from glob import glob

from setuptools import find_packages, setup

package_name = 'colmi_patrulla'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='mingyar-rm',
    maintainer_email='mingyar-rm@todo.todo',
    description='Patrulla con 2 COLMIBOT: rutas, localizacion ArUco, navegacion',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'navegador = colmi_patrulla.navegador:main',
            'localizador_aruco = colmi_patrulla.localizador_aruco:main',
            'odometria = colmi_patrulla.odometria:main',
            'coordinador = colmi_patrulla.coordinador:main',
        ],
    },
)
