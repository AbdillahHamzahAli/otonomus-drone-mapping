from glob import glob

from setuptools import find_packages, setup

setup(
    name='drone_mapping',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/drone_mapping']),
        ('share/drone_mapping', ['package.xml']),
        ('share/drone_mapping/launch', glob('launch/*.launch.py')),
        ('share/drone_mapping/config', glob('config/*.yaml')),
        ('share/drone_mapping/config/openvins', glob('config/openvins/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='anno',
    maintainer_email='user@example.com',
    description='Pemetaan 3D dengan drone, hanya kamera dan IMU',
    license='MIT',
    entry_points={'console_scripts': [
        'pilot = drone_mapping.pilot:main',
        'explorer = drone_mapping.explorer:main',
        'vio_bridge = drone_mapping.vio_bridge:main',
    ]},
)
