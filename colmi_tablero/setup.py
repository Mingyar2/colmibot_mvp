from glob import glob

from setuptools import find_packages, setup

package_name = 'colmi_tablero'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/web', glob('web/*')),     # la pagina del operador
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Victor',
    maintainer_email='victor@colmibot.local',
    description='Pagina web del operador de la patrulla COLMIBOT',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'tablero_web = colmi_tablero.tablero_web:main',
        ],
    },
)
