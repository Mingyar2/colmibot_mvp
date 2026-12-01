import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'colmi_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'worlds'),
         glob('worlds/*.sdf') + glob('worlds/*.yaml') + glob('worlds/*.json')),
    ] + [
        # modelos de Gazebo (ArUco, figura del robot): se copia el árbol completo de models/
        (os.path.join('share', package_name, d), [os.path.join(d, f) for f in fs])
        for d, _, fs in os.walk('models') if fs
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mingyar',
    maintainer_email='mingyar@colmibot.local',
    description='Simulacion del COLMIBOT: mundos, modelos y launches de Gazebo',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mundo_rviz = colmi_sim.mundo_rviz:main',
            'tof_sim = colmi_sim.tof_sim:main',
        ],
    },
)
