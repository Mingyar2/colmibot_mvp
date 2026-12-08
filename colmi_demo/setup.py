import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'colmi_demo'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Mingyar',
    maintainer_email='mingyar@colmibot.local',
    description='Minidemo independiente de un COLMIBOT en un salon',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'demo_salon = colmi_demo.demo_salon:main',
        ],
    },
)
