import os

from glob import glob

from setuptools import find_packages, setup

package_name = 'hospital_robot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        # Launch files
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        # Config files
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
        # World SDF files
        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.sdf')),
        # Maps
        (os.path.join('share', package_name, 'maps'),
            glob('maps/*')),
        # Models (turtlebot3_waffle_pi)
        (os.path.join('share', package_name, 'models', 'turtlebot3_waffle_pi'),
            glob('models/turtlebot3_waffle_pi/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'graph_to_path = hospital_robot.graph_to_path:main',
            'save_path = hospital_robot.save_path:main',
            'nav_path_recorder = hospital_robot.nav_path_recorder:main',
            'lidar_tracker = hospital_robot.lidar_tracker:main',
            'supply_delivery = hospital_robot.supply_delivery:main',
        ],
    },
)
