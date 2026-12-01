from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'turtlebot3_reactive_sim'


def share(*parts):
    return os.path.join('share', package_name, *parts)


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (share(), ['package.xml', 'README.md']),
        (share('launch'), glob('launch/*.launch.py')),
        (share('worlds'), glob('worlds/*.sdf')),
        (share('maps'), glob('maps/*')),
        (share('rviz'), glob('rviz/*.rviz')),
        (share('models', 'turtlebot3_burger'), glob('models/turtlebot3_burger/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='IsaacDisnaut',
    maintainer_email='tawan.por96@gmail.com',
    description='Gazebo corridor simulation with moving obstacles for turtlebot3_reactive_nav',
    license='Apache 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'obstacle_spawner = turtlebot3_reactive_sim.obstacle_spawner:main',
            'make_corridor_map = turtlebot3_reactive_sim.corridor_map:main',
            'map_to_world = turtlebot3_reactive_sim.map_to_world:main',
        ],
    },
)
