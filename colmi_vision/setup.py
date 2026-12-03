from glob import glob
from setuptools import find_packages, setup

package_name = 'colmi_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/modelos', glob('modelos/*.onnx')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mingyar-rm',
    maintainer_email='mingyarmedellin1998@gmail.com',
    description='Vision del COLMIBOT: detector YOLO (ONNX) y guardian',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'detector_yolo = colmi_vision.detector_yolo:main',   # V3
            'guardian = colmi_vision.guardian:main',             # V4
        ],
    },
)
